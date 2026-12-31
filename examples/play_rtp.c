/**
 * Plays a live stream received as RTP packets on a UDP port (5004 by
 * default), with the lowest latency. It shows how to extract NAL units from RTP
 * packets (RFC 6184), handle lost packets, and output each frame at once. An
 * application using WebRTC would do the same after decrypting packets.
 *
 * To test it, start it then send any MP4 file from another terminal:
 *   ./play_rtp -d 5004  # display in a window (needs SDL2)
 *   ./play_rtp 5004 | ffplay -  # write Y4M to standard output
 *   ffmpeg -re -i video.mp4 -an -c:v copy -bsf:v h264_mp4toannexb -f rtp rtp://127.0.0.1:5004
 *
 * It ends when nothing is received for 5 seconds.
 */
#include "common.h"
#ifndef _WIN32
	#include <arpa/inet.h>
	#include <sys/select.h>
	#include <sys/socket.h>
#endif

static Edge264Decoder *dec;
static Output out;



// get a frame and output it, unless it precedes the first key frame
static void take_frame(void) {
	static int joined, hidden;
	Edge264Frame frm;
	if (edge264_get_frame(dec, &frm))
		return;
	int is_key = (frm.frame_flags & (EDGE264_FRM_HASPSLICE | EDGE264_FRM_HASBSLICE)) == 0;
	joined |= is_key || hidden++ == 100; // some streams have no key frames (intra refresh)
	if (joined)
		output_frame(&out, frm.samples, &frm.fmt, -1);
}

static void decode_nal(const uint8_t *nal, size_t size) {
	int res;
	do {
		res = edge264_decode_nal(dec, nal, size, NULL, 0);
		if (res == EDGE264_AVAILFRAME || res == EDGE264_FULL)
			take_frame();
	} while (res == EDGE264_FULL); // the NAL was not consumed
}



int main(int argc, char *argv[]) {
	out.display = argc > 1 && strcmp(argv[1], "-d") == 0;
	if (argc > 2 + out.display)
		die("Usage: play_rtp [-d] [port]");
	int port = argc > 1 + out.display ? atoi(argv[1 + out.display]) : 5004;
	Edge264Settings s = {.log_cb = parse_log, .log_ctx = out.fps, .flags = EDGE264_SET_LOGRESULTS | EDGE264_SET_LOGSPS, .format_cb = check_format, .min_reorder_depth = -1};
	if (edge264_open(&dec, &s))
		die("Cannot open decoder, was it built without logs?");
	
	#ifdef _WIN32
		WSADATA wsa;
		WSAStartup(MAKEWORD(2, 2), &wsa);
	#endif
	int sock = socket(AF_INET, SOCK_DGRAM, 0);
	int buffer_size = 4 << 20; // holds packets while we wait for a frame
	setsockopt(sock, SOL_SOCKET, SO_RCVBUF, (char *)&buffer_size, sizeof(buffer_size));
	struct sockaddr_in addr = {.sin_family = AF_INET, .sin_port = htons(port)};
	if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)))
		die("Cannot listen to this port");
	
	static uint8_t pkt[65536], nal[8 << 20]; // nal reassembles fragments
	size_t nal_size = 0;
	int expected = -1; // next sequence number
	while (1) {
		fd_set set;
		FD_ZERO(&set);
		FD_SET(sock, &set);
		struct timeval timeout = {.tv_sec = 5};
		if (expected >= 0 && select(sock + 1, &set, NULL, NULL, &timeout) == 0)
			break;
		int size = recv(sock, (char *)pkt, sizeof(pkt), 0);
		if (size < 14 || pkt[0] >> 6 != 2) // not RTP
			continue;
		
		// parse the RTP header (RFC 3550)
		int marker = pkt[1] & 0x80; // last packet of a frame
		int sequence_number = pkt[2] << 8 | pkt[3];
		if (sequence_number != expected)
			nal_size = 0; // drop the incomplete NAL, the decoder will conceal it
		expected = sequence_number + 1 & 0xffff;
		int pos = 12 + (pkt[0] & 0xf) * 4;
		if (pkt[0] & 0x10 && pos + 4 <= size) // header extension
			pos += 4 + (pkt[pos + 2] << 8 | pkt[pos + 3]) * 4;
		if (pkt[0] & 0x20) // padding
			size -= pkt[size - 1];
		const uint8_t *p = pkt + pos, *end = pkt + size;
		if (end - p < 2)
			continue;
		
		int type = p[0] & 0x1f;
		if (type < 24) { // single NAL
			decode_nal(p, end - p);
		} else if (type == 24) { // STAP-A, several NALs preceded by their length
			for (p++; end - p > 2; ) {
				int len = p[0] << 8 | p[1];
				p += 2;
				if (len > end - p)
					break;
				decode_nal(p, len);
				p += len;
			}
		} else if (type == 28) { // FU-A, fragment of a NAL
			if (p[1] & 0x80) { // first
				nal[0] = (p[0] & 0xe0) | (p[1] & 0x1f);
				nal_size = 1;
			}
			if (nal_size > 0 && nal_size + (end - p) <= sizeof(nal)) {
				memcpy(nal + nal_size, p + 2, end - p - 2);
				nal_size += end - p - 2;
				if (p[1] & 0x40) { // last
					decode_nal(nal, nal_size);
					nal_size = 0;
				}
			}
		}
		
		// output the frame now rather than when the next one starts
		if (marker && edge264_end_access_unit(dec) == EDGE264_AVAILFRAME)
			take_frame();
	}
	
	// output the last frames
	while (edge264_end_stream(dec) == EDGE264_AVAILFRAME)
		take_frame();
	edge264_close(&dec);
	return 0;
}
