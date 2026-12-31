/**
 * Extracts a thumbnail from the middle of an MP4 file, as a PPM image at half
 * the size of the video. It shows how to decode a single key frame at the lowest
 * cost, and convert it to RGB.
 *
 * To test it:
 *   curl -o video.mp4 https://media.w3.org/2010/05/sintel/trailer_hd.mp4
 *   ./thumbnail video.mp4 > thumbnail.ppm
 *
 * See play_mp4.c for more explanations on the format of MP4 files.
 */
#include "common.h"



static int clip(int x) {
	return x < 0 ? 0 : x > 255 ? 255 : x;
}

// write a frame with one RGB pixel for each 2x2 block, sharing its chroma sample (BT.709)
static void write_ppm(const Edge264Frame *frm) {
	int width = frm->fmt.width / 2, height = frm->fmt.height / 2;
	#ifdef _WIN32
		_setmode(_fileno(stdout), _O_BINARY);
	#endif
	printf("P6 %d %d 255\n", width, height);
	for (int y = 0; y < height; y++) {
		const uint8_t *Y0 = frm->samples[0] + y * 2 * frm->fmt.stride_luma;
		const uint8_t *Y1 = Y0 + frm->fmt.stride_luma;
		const uint8_t *Cb = frm->samples[1] + y * frm->fmt.stride_chroma;
		const uint8_t *Cr = frm->samples[2] + y * frm->fmt.stride_chroma;
		for (int x = 0; x < width; x++) {
			int l = (Y0[x * 2] + Y0[x * 2 + 1] + Y1[x * 2] + Y1[x * 2 + 1] - 16 * 4) * 298 / 4 + 128;
			int b = Cb[x] - 128, r = Cr[x] - 128;
			putchar(clip((l + 459 * r) >> 8));
			putchar(clip((l - 55 * b - 136 * r) >> 8));
			putchar(clip((l + 541 * b) >> 8));
		}
	}
}



int main(int argc, char *argv[]) {
	FILE *f = argc == 2 ? fopen(argv[1], "rb") : NULL;
	if (f == NULL)
		die("Usage: thumbnail video.mp4 > thumbnail.ppm");
	
	// find the first H.264 track
	Box moov = read_moov(f);
	Box stbl, avcC = {NULL, 0};
	for (size_t offset = 0; avcC.size < 7; ) {
		Box trak = find(moov, offset, "trak");
		if (trak.data == NULL)
			die("No H.264 track found");
		offset = trak.data + trak.size - moov.data;
		stbl = find(find(find(trak, 0, "mdia"), 0, "minf"), 0, "stbl");
		avcC = find(find(find(stbl, 0, "stsd"), 8, "avc1"), 78, "avcC");
	}
	Box stsz = find(stbl, 0, "stsz"); // sizes
	Box stsc = find(stbl, 0, "stsc"); // samples per chunk
	Box stco = find(stbl, 0, "stco"); // chunk offsets
	Box co64 = find(stbl, 0, "co64"); // same in 64 bits
	Box stss = find(stbl, 0, "stss"); // key frames (all if missing)
	
	// choose the last key frame of the first half
	uint32_t middle = word(stsz, 2) / 2;
	uint32_t sample = stss.size ? 0 : middle;
	for (int i = 0; i < word(stss, 1) && word(stss, 2 + i) <= middle; i++)
		sample = word(stss, 2 + i) - 1;
	
	// find its chunk, then its offset inside
	uint32_t first = 0, chunk = 0, run = 0; // first is the first sample of chunk
	while (1) {
		uint32_t samples_per_chunk = word(stsc, 3 + run * 3);
		if (samples_per_chunk == 0)
			die("Truncated sample tables");
		if (sample - first < samples_per_chunk)
			break;
		first += samples_per_chunk;
		if (word(stsc, 5 + run * 3) == ++chunk + 1)
			run++;
	}
	uint64_t offset = stco.size ? word(stco, 2 + chunk) :
		(uint64_t)word(co64, 2 + chunk * 2) << 32 | word(co64, 3 + chunk * 2);
	for (; first < sample; first++)
		offset += word(stsz, 1) ?: word(stsz, 3 + first);
	uint32_t size = word(stsz, 1) ?: word(stsz, 3 + sample);
	uint8_t *buf = malloc(size);
	fseeko(f, offset, SEEK_SET);
	if (buf == NULL || fread(buf, size, 1, f) != 1)
		die("Cannot read key frame");
	
	// threads would only add latency for a single frame
	Edge264Settings s = {.n_threads = 1, .log_cb = parse_log, .flags = EDGE264_SET_LOGRESULTS, .format_cb = check_format};
	Edge264Decoder *dec;
	if (edge264_open(&dec, &s))
		die("Cannot open decoder");
	
	// send the SPSs and PPSs, then the key frame
	const uint8_t *p = avcC.data + 5, *end = avcC.data + avcC.size;
	for (int sets = 0; sets < 2 && p < end; sets++) {
		for (int i = *p++ & 31; i > 0 && end - p > 2; i--) {
			int nal_size = p[0] << 8 | p[1];
			if (nal_size <= end - p - 2)
				edge264_decode_nal(dec, p + 2, nal_size, NULL, 0);
			p += 2 + nal_size;
		}
	}
	int length_size = (avcC.data[4] & 3) + 1;
	for (uint32_t pos = 0; pos + length_size < size; ) {
		uint32_t nal_size = 0;
		for (int i = 0; i < length_size; i++)
			nal_size = nal_size << 8 | buf[pos++];
		if (nal_size > size - pos)
			break;
		edge264_decode_nal(dec, buf + pos, nal_size, NULL, 0);
		pos += nal_size;
	}
	
	// output the frame without waiting for the next ones
	Edge264Frame frm;
	edge264_end_sequence(dec);
	if (edge264_get_frame(dec, &frm))
		die("Cannot decode key frame");
	write_ppm(&frm);
	edge264_close(&dec);
	free(buf);
	free((void *)moov.data);
	fclose(f);
	return 0;
}
