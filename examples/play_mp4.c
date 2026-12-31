/**
 * Plays the first H.264 track of an MP4 file, seeking by 5 seconds with the
 * left and right arrows. It shows how to find NAL units in MP4 files, attach
 * timestamps to frames, and seek.
 *
 * To test it:
 *   curl -o video.mp4 https://media.w3.org/2010/05/sintel/trailer_hd.mp4
 *   ./play_mp4 -d video.mp4  # display in a window (needs SDL2)
 *   ./play_mp4 video.mp4 | ffplay -  # write Y4M to standard output
 *
 * Fragmented files and edit lists are not supported.
 */
#include "common.h"

typedef struct Sample { // access unit
	uint64_t offset;
	uint32_t size;
	int64_t ms; // presentation time
	int sync; // decoding may start here
} Sample;

static Edge264Decoder *dec;
static Output out;
static int64_t seek_ms; // frames before this time are decoded but not shown



// convert the tables of a track to an array of samples
static Sample *read_samples(Box mdia, Box stbl, int *count) {
	Box mdhd = find(mdia, 0, "mdhd");
	Box stsz = find(stbl, 0, "stsz"); // sizes
	Box stsc = find(stbl, 0, "stsc"); // samples per chunk
	Box stco = find(stbl, 0, "stco"); // chunk offsets
	Box co64 = find(stbl, 0, "co64"); // same in 64 bits
	Box stts = find(stbl, 0, "stts"); // durations
	Box ctts = find(stbl, 0, "ctts"); // presentation time minus decoding time
	Box stss = find(stbl, 0, "stss"); // sync samples (all if missing)
	uint32_t timescale = mdhd.size && mdhd.data[0] ? word(mdhd, 5) : word(mdhd, 3);
	uint32_t n = word(stsz, 2);
	Sample *samples = calloc(n, sizeof(*samples));
	if (n == 0 || samples == NULL || timescale == 0)
		die("Missing sample tables");
	out.fps[0] = timescale;
	out.fps[1] = word(stts, 3);
	
	// each run of stsc is {first_chunk, samples_per_chunk, description}
	for (uint32_t i = 0, chunk = 0, run = 0; i < n; chunk++) {
		if (word(stsc, 5 + run * 3) == chunk + 1)
			run++;
		uint32_t samples_per_chunk = word(stsc, 3 + run * 3);
		uint64_t offset = stco.size ? word(stco, 2 + chunk) :
			(uint64_t)word(co64, 2 + chunk * 2) << 32 | word(co64, 3 + chunk * 2);
		if (offset == 0 || samples_per_chunk == 0)
			die("Truncated sample tables");
		for (uint32_t end = i + samples_per_chunk; i < end && i < n; i++) {
			samples[i].offset = offset;
			samples[i].size = word(stsz, 1) ?: word(stsz, 3 + i);
			offset += samples[i].size;
		}
	}
	
	// each run of stts and ctts is {count, value}
	int64_t dts = 0;
	for (uint32_t i = 0, t = 0, c = 0, s = 0, end_t = word(stts, 2), end_c = word(ctts, 2); i < n; i++) {
		while (i >= end_t && t * 8 < stts.size)
			end_t += word(stts, 2 + ++t * 2);
		while (i >= end_c && c * 8 < ctts.size)
			end_c += word(ctts, 2 + ++c * 2);
		int64_t pts = dts + (int32_t)word(ctts, 3 + c * 2);
		samples[i].ms = pts > 0 ? pts * 1000 / timescale : 0;
		samples[i].sync = stss.size == 0 || word(stss, 2 + s) == i + 1;
		s += samples[i].sync;
		dts += word(stts, 3 + t * 2);
	}
	*count = n;
	return samples;
}



// send a NAL unit and output the frames ready, returning 1 to seek to seek_ms
static int decode_nal(const uint8_t *nal, size_t size, int64_t ms) {
	int res, seek = 0;
	do {
		res = edge264_decode_nal(dec, nal, size, NULL, ms);
		Edge264Frame frm;
		if ((res == EDGE264_AVAILFRAME || res == EDGE264_FULL) && edge264_get_frame(dec, &frm) == 0) {
			int64_t frame_ms = frm.frame_ref;
			int arrow = frame_ms >= seek_ms ? output_frame(&out, frm.samples, &frm.fmt, frame_ms) : 0;
			if (arrow) {
				seek_ms = frame_ms + arrow * 5000;
				seek = 1;
			}
		}
	} while (res == EDGE264_FULL); // the NAL was not consumed
	return seek;
}



int main(int argc, char *argv[]) {
	out.display = argc > 1 && strcmp(argv[1], "-d") == 0;
	FILE *f = argc == 2 + out.display ? fopen(argv[1 + out.display], "rb") : NULL;
	if (f == NULL)
		die("Usage: play_mp4 [-d] video.mp4");
	
	// find the first H.264 track
	Box moov = read_moov(f);
	Box mdia, stbl, avcC = {NULL, 0};
	for (size_t offset = 0; avcC.size < 7; ) {
		Box trak = find(moov, offset, "trak");
		if (trak.data == NULL)
			die("No H.264 track found");
		offset = trak.data + trak.size - moov.data;
		mdia = find(trak, 0, "mdia");
		stbl = find(find(mdia, 0, "minf"), 0, "stbl");
		Box avc1 = find(find(stbl, 0, "stsd"), 8, "avc1");
		avcC = find(avc1, 78, "avcC");
	}
	int count;
	Sample *samples = read_samples(mdia, stbl, &count);
	Edge264Settings s = {.log_cb = parse_log, .flags = EDGE264_SET_LOGRESULTS, .format_cb = check_format};
	if (edge264_open(&dec, &s))
		die("Cannot open decoder");
	
	// avcC holds the size of NAL lengths, then the SPSs and PPSs (ISO/IEC 14496-15)
	int length_size = (avcC.data[4] & 3) + 1;
	const uint8_t *p = avcC.data + 5, *end = avcC.data + avcC.size;
	for (int sets = 0; sets < 2 && p < end; sets++) {
		for (int i = *p++ & 31; i > 0 && end - p > 2; i--) {
			int size = p[0] << 8 | p[1];
			if (size <= end - p - 2)
				decode_nal(p + 2, size, 0);
			p += 2 + size;
		}
	}
	
	uint8_t *buf = NULL;
	for (int i = 0; i < count; i++) {
		buf = realloc(buf, samples[i].size);
		fseeko(f, samples[i].offset, SEEK_SET);
		if (fread(buf, samples[i].size, 1, f) != 1)
			break;
		
		// each NAL is preceded by its length
		int seek = 0;
		for (uint32_t pos = 0; pos + length_size < samples[i].size; ) {
			uint32_t size = 0;
			for (int j = 0; j < length_size; j++)
				size = size << 8 | buf[pos++];
			if (size > samples[i].size - pos)
				break;
			seek |= decode_nal(buf + pos, size, samples[i].ms);
			pos += size;
		}
		
		// seek to the last sync sample before the target
		if (seek) {
			int sync = 0;
			for (int j = 0; j < count; j++) {
				if (samples[j].sync && samples[j].ms <= seek_ms)
					sync = j;
			}
			edge264_discard_frames(dec);
			i = sync - 1;
		}
	}
	
	// output the last frames
	Edge264Frame frm;
	while (edge264_end_stream(dec) == EDGE264_AVAILFRAME && edge264_get_frame(dec, &frm) == 0)
		output_frame(&out, frm.samples, &frm.fmt, frm.frame_ref);
	edge264_close(&dec);
	free(buf);
	free(samples);
	free((void *)moov.data);
	fclose(f);
	return 0;
}
