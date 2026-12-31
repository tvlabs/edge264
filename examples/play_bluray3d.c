/**
 * Plays the video of a Blu-ray 3D, showing both views side by side. It shows how
 * to send the two views of a MVC stream and get their frames in pairs.
 *
 * A disc stores each video in two forms, either can be used here:
 * _ BDMV/STREAM/SSIF/xxxxx.ssif, with both views interleaved
 * _ BDMV/STREAM/xxxxx.m2ts, one for the base view (that 2D players use) and
 *   another for the dependent view, usually with the next number
 *
 * To test it with a single file, then with two:
 *   curl -O https://samples.ffmpeg.org/3D/small-00000.ssif
 *   ./play_bluray3d -d small-00000.ssif  # display in a window (needs SDL2)
 *   ./play_bluray3d small-00000.ssif | ffplay -  # write Y4M to standard output
 *   curl -o left.m2ts https://samples.ffmpeg.org/3D/AVC_codec_in_m2ts_not_recognized/AVC_codec_recognized_left_video_sample.m2ts
 *   curl -o right.m2ts https://samples.ffmpeg.org/3D/AVC_codec_in_m2ts_not_recognized/AVC_codec_not_recognized_right_video_sample.m2ts
 *   ./play_bluray3d -d left.m2ts right.m2ts
 *
 * Other options are -t to show the views top and bottom, -m to mix (blend) them
 * together, and -b to decode the base view only. Encrypted discs are not
 * supported.
 */
#include "common.h"

typedef struct View {
	FILE *file;
	int pid;
	struct {
		uint8_t timestamp[4]; // added to TS packets by Blu-ray
		TsPacket ts;
	} pkt; // last packet read
	uint8_t *buf; // access unit, one per PES packet
	size_t size;
	size_t capacity;
	int64_t pts; // at 90kHz
	int64_t dts;
} View;

static Edge264Decoder *dec;
static Output out;
static char layout = 's';



// parse a timestamp of 33 bits
static int64_t read_timestamp(const uint8_t *p) {
	return (int64_t)(p[0] & 0xe) << 29 | p[1] << 22 | (p[2] & 0xfe) << 14 | p[3] << 7 | p[4] >> 1;
}

/**
 * Reads the next access unit of a view, by gathering packets with its PID until
 * the start of the next one, which is kept in pkt. Returns 0 at the end.
 */
static int read_access_unit(View *v) {
	v->size = 0;
	int started = 0;
	do {
		TsPacket *ts = &v->pkt.ts;
		if (((ts->pid_high & 0x1f) << 8 | ts->pid_low) != v->pid || (ts->flags & 0x10) == 0)
			continue;
		const uint8_t *p = ts->data, *end = p + sizeof(ts->data);
		if (ts->flags & 0x20) // skip the adaptation field
			p += 1 + p[0];
		if (ts->pid_high & 0x40) { // start of PES
			if (started)
				return 1;
			started = 1;
			if (end - p < 19) // too short for a PES header
				continue;
			v->pts = read_timestamp(p + 9);
			v->dts = p[7] & 0x40 ? read_timestamp(p + 14) : v->pts;
			p += 9 + p[8];
		}
		if (!started || p >= end)
			continue;
		if (v->size + (end - p) > v->capacity)
			v->buf = realloc(v->buf, v->capacity = v->capacity * 2 + sizeof(*ts));
		memcpy(v->buf + v->size, p, end - p);
		v->size += end - p;
	} while (fread(&v->pkt, sizeof(v->pkt), 1, v->file) == 1);
	memset(&v->pkt, 0, sizeof(v->pkt));
	return v->size > 0;
}



// gather both views in a single picture and output it
static void output_views(const Edge264Frame *frm) {
	static uint8_t *buf;
	Edge264Format fmt = frm->fmt;
	int64_t ms = frm->frame_ref / 90;
	if (layout == 'b') {
		output_frame(&out, frm->samples, &fmt, ms);
		return;
	}
	fmt.width <<= layout == 's';
	fmt.height <<= layout == 't';
	fmt.stride_luma = fmt.width;
	fmt.stride_chroma = fmt.width / 2;
	size_t size = fmt.width * fmt.height;
	buf = realloc(buf, size * 3 / 2);
	uint8_t *planes[3] = {buf, buf + size, buf + size * 5 / 4};
	
	for (int i = 0; i < 3; i++) {
		int w = i ? frm->fmt.width / 2 : frm->fmt.width;
		int h = i ? frm->fmt.height / 2 : frm->fmt.height;
		int src_stride = i ? frm->fmt.stride_chroma : frm->fmt.stride_luma;
		int dst_stride = i ? fmt.stride_chroma : fmt.stride_luma;
		for (int y = 0; y < h; y++) {
			const uint8_t *left = frm->samples[i] + y * src_stride;
			const uint8_t *right = frm->samples_mvc[0] ? frm->samples_mvc[i] + y * src_stride : left; // 2D frame
			uint8_t *dst = planes[i] + y * dst_stride;
			if (layout == 'm') {
				for (int x = 0; x < w; x++)
					dst[x] = (left[x] + right[x] + 1) >> 1;
			} else {
				memcpy(dst, left, w);
				memcpy(layout == 's' ? dst + w : dst + h * dst_stride, right, w);
			}
		}
	}
	output_frame(&out, (const uint8_t *const *)planes, &fmt, ms);
}

static void take_frame(void) {
	Edge264Frame frm;
	if (edge264_get_frame(dec, &frm) == 0)
		output_views(&frm);
}

// decode all NAL units of an access unit, separated by start codes
static void decode_access_unit(const View *v) {
	const uint8_t *end = v->buf + v->size;
	const uint8_t *nal = v->buf + edge264_find_start_code(v->buf, v->size, 0) + 3;
	while (nal < end) {
		size_t size = edge264_find_start_code(nal, end - nal, 0);
		int res;
		do {
			res = edge264_decode_nal(dec, nal, size, NULL, v->pts);
			if (res == EDGE264_AVAILFRAME || res == EDGE264_FULL)
				take_frame();
		} while (res == EDGE264_FULL); // the NAL was not consumed
		nal += size + 3;
	}
}



int main(int argc, char *argv[]) {
	const char *names[2] = {NULL, NULL};
	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-d") == 0)
			out.display = 1;
		else if (strcmp(argv[i], "-t") == 0 || strcmp(argv[i], "-m") == 0 || strcmp(argv[i], "-b") == 0)
			layout = argv[i][1];
		else
			names[names[0] != NULL] = argv[i];
	}
	if (names[0] == NULL)
		die("Usage: play_bluray3d [-d] [-t|-m|-b] video.ssif|(base.m2ts dependent.m2ts)");
	
	// a file with both views is opened twice, to read each view separately
	View base = {.file = fopen(names[0], "rb"), .pid = 0x1011}; // PIDs are fixed by the Blu-ray format
	View dependent = {.file = fopen(names[1] ?: names[0], "rb"), .pid = 0x1012};
	if (base.file == NULL || dependent.file == NULL)
		die("Cannot open input file");
	Edge264Settings s = {.log_cb = parse_log, .log_ctx = out.fps, .flags = EDGE264_SET_LOGRESULTS | EDGE264_SET_LOGSPS, .format_cb = check_format};
	if (edge264_open(&dec, &s))
		die("Cannot open decoder, was it built without logs?");
	
	// send the base view then the dependent view of each access unit
	int has_base = read_access_unit(&base);
	int has_dependent = layout != 'b' && read_access_unit(&dependent);
	while (has_base && (has_dependent || layout == 'b')) {
		int64_t diff = layout == 'b' ? -1 : base.dts - dependent.dts;
		if (diff <= 0) {
			decode_access_unit(&base);
			has_base = read_access_unit(&base);
		}
		if (diff >= 0) {
			decode_access_unit(&dependent);
			has_dependent = read_access_unit(&dependent);
		}
	}
	
	// output the last frames
	while (edge264_end_stream(dec) == EDGE264_AVAILFRAME)
		take_frame();
	edge264_close(&dec);
	fclose(base.file);
	fclose(dependent.file);
	free(base.buf);
	free(dependent.buf);
	return 0;
}
