/**
 * Plays the first program of an MPEG-2 Transport Stream (TS) received on
 * standard input, from a TV receiver, a network stream, or a .ts or .m2ts file.
 * It shows how to extract NAL units from TS packets, start in the middle of a
 * stream, and handle lost packets.
 *
 * To test it:
 *   curl "https://test-streams.mux.dev/x36xhzz/url_0/url_[462-464]/193039199_mp4_h264_aac_hd_7.ts" > video.ts
 *   ./play_m2ts -d < video.ts  # display in a window (needs SDL2)
 *   ./play_m2ts < video.ts | ffplay -  # write Y4M to standard output
 *   tail -c 5000000 video.ts | ./play_m2ts -d  # join midway
 *   curl http://<HDHomeRun IP>:5004/auto/v<channel> | ./play_m2ts -d -l  # live TV
 *
 * The option -l lowers latency, for streams with exactly one frame per PES
 * packet. Interlaced channels are not supported yet.
 */
#include "common.h"

static Edge264Decoder *dec;
static Output out;
static int low_latency;



// drop the first n bytes of a packet and read as many after the others
static int advance(TsPacket *pkt, int n) {
	memmove(pkt, (uint8_t *)pkt + n, sizeof(*pkt) - n);
	return fread((uint8_t *)pkt + sizeof(*pkt) - n, n, 1, stdin) == 1;
}

// read the next packet, skipping the 4 bytes before each one in .m2ts files
static int read_packet(TsPacket *pkt) {
	static int is_m2ts = -1; // unknown
	int res = advance(pkt, sizeof(*pkt));
	if (is_m2ts < 0)
		is_m2ts = pkt->data[0] == 0x47;
	if (is_m2ts)
		res = res && advance(pkt, 4);
	while (res && pkt->sync_byte != 0x47) { // the start of packets was lost
		is_m2ts = 0;
		res = advance(pkt, 1);
	}
	return res;
}



// get a frame and output it, unless it precedes the first key frame
static void take_frame(void) {
	static int joined, hidden;
	Edge264Frame frm;
	if (edge264_get_frame(dec, &frm))
		return;
	int is_key = (frm.frame_flags & (EDGE264_FRM_HASPSLICE | EDGE264_FRM_HASBSLICE)) == 0;
	joined |= is_key || hidden++ == 100; // some streams have no key frames (intra refresh)
	if (joined)
		output_frame(&out, frm.samples, &frm.fmt, frm.frame_ref / 90);
}

// decode all NAL units of a PES packet, separated by start codes
static void decode_pes(const uint8_t *buf, size_t size, int64_t pts) {
	if (size == 0)
		return;
	const uint8_t *end = buf + size;
	const uint8_t *nal = buf + edge264_find_start_code(buf, size, 0) + 3;
	while (nal < end) {
		size_t nal_size = edge264_find_start_code(nal, end - nal, 0);
		int res;
		do {
			res = edge264_decode_nal(dec, nal, nal_size, NULL, pts);
			if (res == EDGE264_AVAILFRAME || res == EDGE264_FULL)
				take_frame();
		} while (res == EDGE264_FULL); // the NAL was not consumed
		nal += nal_size + 3;
	}
	
	// output the frame now rather than when the next one starts
	if (low_latency && edge264_end_access_unit(dec) == EDGE264_AVAILFRAME)
		take_frame();
}



int main(int argc, char *argv[]) {
	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "-d") == 0)
			out.display = 1;
		else if (strcmp(argv[i], "-l") == 0)
			low_latency = 1;
		else
			die("Usage: play_m2ts [-d] [-l] < video.ts");
	}
	#ifdef _WIN32
		_setmode(_fileno(stdin), _O_BINARY);
	#endif
	Edge264Settings s = {.log_cb = parse_log, .log_ctx = out.fps, .flags = EDGE264_SET_LOGRESULTS | EDGE264_SET_LOGSPS, .format_cb = check_format, .min_reorder_depth = low_latency ? -1 : 0};
	if (edge264_open(&dec, &s))
		die("Cannot open decoder, was it built without logs?");
	
	int pmt_pid = -1, video_pid = -1; // not known yet
	int counter = -1; // continuity_counter of the last video packet
	uint8_t *pes = NULL; // PES packet being received
	size_t size = 0, capacity = 0;
	int lost = 1; // ignore packets until the next PES
	int64_t pts = 0; // at 90kHz
	TsPacket pkt;
	while (read_packet(&pkt)) {
		int pid = (pkt.pid_high & 0x1f) << 8 | pkt.pid_low;
		int is_start = pkt.pid_high & 0x40;
		const uint8_t *p = pkt.data, *end = p + sizeof(pkt.data);
		if (pkt.flags & 0x20) // skip the adaptation field
			p += 1 + p[0];
		if ((pkt.flags & 0x10) == 0 || p >= end)
			continue;
		
		// the PAT has PID 0 and lists programs as {program_number, PMT PID}
		if (pid == 0 && is_start && pmt_pid < 0) {
			p += 1 + p[0];
			for (p += 8; p + 8 <= end && pmt_pid < 0; p += 4) {
				if (p[0] | p[1]) // 0 is not a program
					pmt_pid = (p[2] & 0x1f) << 8 | p[3];
			}
		
		// the PMT lists the streams of a program as {type, PID, descriptors}
		} else if (pid == pmt_pid && is_start && video_pid < 0) {
			p += 1 + p[0];
			if (end - p < 12)
				continue;
			for (p += 12 + ((p[10] & 0xf) << 8 | p[11]); p + 9 <= end && video_pid < 0; p += 5 + ((p[3] & 0xf) << 8 | p[4])) {
				if (p[0] == 0x1b) // H.264
					video_pid = (p[1] & 0x1f) << 8 | p[2];
			}
		
		} else if (pid == video_pid) {
			int last = counter;
			counter = pkt.flags & 0xf;
			if (counter == last) // duplicate packet
				continue;
			
			// after a loss drop the end of the PES, the decoder will conceal it
			lost |= last >= 0 && counter != (last + 1 & 0xf);
			if (is_start) {
				decode_pes(pes, size, pts);
				size = lost = 0;
				if (end - p < 14) // too short for a PES header
					continue;
				if (p[7] & 0x80) // timestamp of 33 bits
					pts = (int64_t)(p[9] & 0xe) << 29 | p[10] << 22 | (p[11] & 0xfe) << 14 | p[12] << 7 | p[13] >> 1;
				p += 9 + p[8];
			}
			if (lost || p >= end)
				continue;
			if (size + (end - p) > capacity)
				pes = realloc(pes, capacity = capacity * 2 + sizeof(pkt));
			memcpy(pes + size, p, end - p);
			size += end - p;
		}
	}
	
	// output the last frames
	decode_pes(pes, size, pts);
	while (edge264_end_stream(dec) == EDGE264_AVAILFRAME)
		take_frame();
	edge264_close(&dec);
	free(pes);
	return 0;
}
