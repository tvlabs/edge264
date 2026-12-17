/**
 * Decoding benchmark harness for misc-scripts/bench.py, built against the
 * headers and libedge264.a of each benchmarked commit.
 *
 * Usage: bench-harness file.264 [-c] [-t threads]
 * Loads the whole file in memory first, then decodes it (single-threaded by
 * default, -t is 0 for none or -1 for one per CPU, as edge264_alloc took) and prints one line "frames=N
 * cpu_ns=T proc_ns=T wall_ns=T rss_kb=M res=R", where cpu_ns is the CPU time of
 * the calling thread in edge264 calls only, and proc_ns the CPU time of all
 * threads during decoding. With -c it also prints the CRC-32C of all output
 * frames (hash_frame, as in edge264_check), to check that commits agree,
 * outside of the timed calls.
 */
#include <errno.h>
#include <sys/resource.h>
#include "edge264_internal.h"

static int64_t now_ns(clockid_t clock) {
	struct timespec t;
	clock_gettime(clock, &t);
	return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

int main(int argc, char *argv[]) {
	int do_crc = 0, n_threads = 0;
	for (int i = 2; i < argc; i++) {
		if (strcmp(argv[i], "-c") == 0)
			do_crc = 1;
		else if (strcmp(argv[i], "-t") == 0 && i + 1 < argc)
			n_threads = atoi(argv[++i]);
		else
			argc = 0;
	}
	if (argc < 2) {
		fprintf(stderr, "Usage: %s file.264 [-c] [-t threads]\n", argv[0]);
		return 2;
	}

	// load the whole file so that reading and page faults are not timed
	FILE *f = fopen(argv[1], "rb");
	if (f == NULL) {
		perror(argv[1]);
		return 2;
	}
	fseek(f, 0, SEEK_END);
	long size = ftell(f);
	rewind(f);
	uint8_t *buf = malloc(size + 16);
	if (buf == NULL || fread(buf, 1, size, f) != (size_t)size) {
		fprintf(stderr, "cannot read %s\n", argv[1]);
		return 2;
	}
	fclose(f);
	memset(buf + size, 0, 16);
	const uint8_t *end0 = buf + size;

	#ifdef EDGE264_SET_NONALCOPY // edge264_open since 1.0 API step 4
		Edge264Settings s = {.n_threads = n_threads == 0 ? 1 : n_threads < 0 ? 0 : n_threads};
		Edge264Decoder *dec;
		if (edge264_open(&dec, &s)) {
	#else
		Edge264Decoder *dec = edge264_alloc(n_threads, NULL, NULL, 0, NULL, NULL, NULL);
		if (dec == NULL) {
	#endif
		fprintf(stderr, "cannot open decoder\n");
		return 2;
	}
	Edge264Frame out;
	uint32_t crc = 0xffffffff;
	long frames = 0;
	int64_t cpu = 0, proc0 = now_ns(CLOCK_PROCESS_CPUTIME_ID), wall0 = now_ns(CLOCK_MONOTONIC);
	const uint8_t *nal = edge264_find_start_code(buf, end0, 0);
	nal += 3 + (nal + 2 < end0 && nal[2] == 0);
	static const uint8_t end_of_seq[1] = {10}; // drains since 1.0 API step 8, older versions drain on an empty NAL
	int res, ended = 0;
	do {
		int64_t t0 = now_ns(CLOCK_THREAD_CPUTIME_ID);
		const uint8_t *end = end0;
		if (nal < end0) {
			end = edge264_find_start_code(nal, end0, 0);
			res = edge264_decode_NAL(dec, nal, end, NULL, NULL);
		} else if (ended == 0) {
			res = edge264_decode_NAL(dec, end_of_seq, end_of_seq + 1, NULL, NULL);
			ended = res != ENOBUFS;
		} else {
			res = edge264_decode_NAL(dec, end0, end0, NULL, NULL); // ENODATA before step 8, EINVAL since
		}
		while (!edge264_get_frame(dec, &out, 0)) {
			cpu += now_ns(CLOCK_THREAD_CPUTIME_ID) - t0;
			frames++;
			if (do_crc)
				crc = hash_frame(crc, &out);
			t0 = now_ns(CLOCK_THREAD_CPUTIME_ID);
		}
		cpu += now_ns(CLOCK_THREAD_CPUTIME_ID) - t0;
		if (res != ENOBUFS && nal < end0)
			nal = end + 3;
	} while (res == 0 || res == ENOBUFS);
	int64_t wall = now_ns(CLOCK_MONOTONIC) - wall0;
	#ifdef EDGE264_SET_NONALCOPY
		edge264_close(&dec);
	#else
		edge264_free(&dec);
	#endif
	int64_t proc = now_ns(CLOCK_PROCESS_CPUTIME_ID) - proc0;

	struct rusage ru;
	getrusage(RUSAGE_SELF, &ru);
	#ifdef __APPLE__
		long rss_kb = ru.ru_maxrss / 1024; // bytes on macOS
	#else
		long rss_kb = ru.ru_maxrss;
	#endif
	printf("frames=%ld cpu_ns=%lld proc_ns=%lld wall_ns=%lld rss_kb=%ld res=%d", frames, (long long)cpu, (long long)proc, (long long)wall, rss_kb, res);
	if (do_crc)
		printf(" crc=%08x", crc);
	printf("\n");
	free(buf);
	return res == ENODATA || res == EINVAL ? 0 : 1;
}
