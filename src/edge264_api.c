#include "edge264_internal.h"


/* Covered by formal proof */
size_t edge264_find_start_code(
		const uint8_t *buf,
		size_t size,
		int four_byte)
{
	if (size == 0) return 0;
	const uint8_t *end = buf + size;
	int nb_zeros = four_byte ? 3 : 2;
	#if SIMD != NONE
		const uint8_t *base = (const uint8_t *)((uintptr_t)buf & ~(uintptr_t)15);
		const uint8_t *p = base;
		i8x16 v = *(const i8x16 *)p;
		i8x16 zero = {};
		i8x16 lo0 = zero;
		i8x16 hi0 = (v == zero) & shlv128(set8(-1), (uintptr_t)buf & 15);
		i8x16 c1 = set8(1);
		while (1) {
			i8x16 mask = shrd128(lo0, hi0, 14) & shrd128(lo0, hi0, 15) & (v == c1);
			if (four_byte)
				mask &= shrd128(lo0, hi0, 13);
			#if SIMD == SSE
				unsigned m = movemask(mask);
				if (m) {
					ptrdiff_t i = p - base + __builtin_ctz(m) - nb_zeros;
					p = base + maxt(i < end - base - nb_zeros ? i : end - base, buf - base);
					break;
				}
			#else
				uint64_t m = shrlos16(mask, 4);
				if (m) {
					ptrdiff_t i = p - base + (__builtin_ctzll(m) >> 2) - nb_zeros;
					p = base + maxt(i < end - base - nb_zeros ? i : end - base, buf - base);
					break;
				}
			#endif
			p += 16;
			if (p >= end) {
				p = end;
				break;
			}
			v = *(const i8x16 *)p;
			lo0 = hi0;
			hi0 = (v == zero);
		}
	#endif
	
	#if SIMD == CBMC || SIMD == NONE
		const uint8_t *ref_p = end;
		for (ptrdiff_t i = 0; i < end - buf - nb_zeros; i++) {
			int match = four_byte
				? (buf[i]==0 && buf[i+1]==0 && buf[i+2]==0 && buf[i+3]==1)
				: (buf[i]==0 && buf[i+1]==0 && buf[i+2]==1);
			if (match) {
				ref_p = buf + i;
				break;
			}
		}
		#if SIMD == CBMC
			assert(p == ref_p);
		#else
			const uint8_t *p = ref_p;
		#endif
	#endif
	return p - buf;
}
#if defined(__CPROVER__) && !defined(VALIDATE_edge264_find_start_code)
	static size_t stub_edge264_find_start_code(const uint8_t *buf, size_t size, int four_byte) {
		size_t off;
		__CPROVER_assume(off <= size);
		return off;
	}
	#define edge264_find_start_code(...) stub_edge264_find_start_code(__VA_ARGS__)
#endif



void *edge264_internal_alloc(void *alloc_ctx, size_t size, size_t align, void **alloc_ref) {
	void *ptr = aligned_alloc(align, size);
	if (ptr != NULL)
		memset(ptr, 128, size);
	return ptr;
}

void edge264_internal_free(void *alloc_ctx, void *ptr, void *alloc_ref) {
	aligned_free(ptr);
}

static void join_threads(Edge264Decoder *dec, int n_threads) {
	pthread_mutex_lock(&dec->lock);
	dec->shutdown = 1;
	__atomic_store_n(&dec->reset_tasks, 1, __ATOMIC_RELAXED);
	pthread_cond_broadcast(&dec->task_ready);
	for (int i = 0; i < 64; i++)
		pthread_cond_broadcast(&dec->task_progress[i]);
	pthread_mutex_unlock(&dec->lock);
	for (int i = 0; i < n_threads; i++)
		pthread_join(dec->threads[i], NULL);
}

static const char * const nal_unit_type_names[32] = {
	[0 ... 31] = "Unspecified NAL unit type",
	[1] = "Coded slice of a non-IDR picture",
	[2] = "Coded slice data partition A",
	[3] = "Coded slice data partition B",
	[4] = "Coded slice data partition C",
	[5] = "Coded slice of an IDR picture",
	[6] = "Supplemental enhancement information (SEI)",
	[7] = "Sequence parameter set",
	[8] = "Picture parameter set",
	[9] = "Access unit delimiter",
	[10] = "End of sequence",
	[11] = "End of stream",
	[12] = "Filler data",
	[13] = "Sequence parameter set extension",
	[14] = "Prefix NAL unit",
	[15] = "Subset sequence parameter set",
	[16] = "Depth parameter set",
	[17 ... 18] = "Reserved NAL unit type",
	[19] = "Coded slice of an auxiliary coded picture without partitioning",
	[20] = "Coded slice extension",
	[21] = "Coded slice extension for a depth view component or a 3D-AVC texture view component",
	[22 ... 23] = "Reserved NAL unit type",
};

static int ignore_NAL(Edge264Decoder *dec) {
	return print_header(dec, 0);
}

static int unsup_NAL(Edge264Decoder *dec) {
	int ret = EDGE264_NOTSUP;
	dec->nal_text = nal_unit_type_names[dec->nal_unit_type];
	if (dec->gb.oob)
		ret = EDGE264_BADSTREAM, dec->nal_text = "out-of-bounds value";
	return print_header(dec, ret);
}



/**
 * Version string reports all needed info to rebuild the exact same library.
 */
#ifndef COMMIT_ID
	#define COMMIT_ID "$Format:%h$"
#endif
#ifndef TARGET_TRIPLE
	#define TARGET_TRIPLE "unknown"
#endif
#ifndef TARGET_CPU
	#define TARGET_CPU "unknown"
#endif
#ifndef VARIANTS
	#define VARIANTS "unknown"
#endif
#ifndef CFLAGS
	#define CFLAGS "unknown"
#endif
#define VER_STR(x) VER_STR2(x)
#define VER_STR2(x) #x
#if defined(__EMSCRIPTEN__) && __has_include(<emscripten/version.h>)
	#include <emscripten/version.h>
	#define VER_COMPILER "emcc " VER_STR(__EMSCRIPTEN_MAJOR__) "." VER_STR(__EMSCRIPTEN_MINOR__) "." VER_STR(__EMSCRIPTEN_TINY__) " (" __VERSION__ ")"
#elif defined(__clang__)
	#define VER_COMPILER __VERSION__
#elif defined(__GNUC__)
	#define VER_COMPILER "GCC " __VERSION__
#else
	#define VER_COMPILER "unknown compiler"
#endif
#if SIMD == SSE
	#define VER_SIMD "SSE"
#elif SIMD == NEON
	#define VER_SIMD "NEON"
#elif SIMD == WASM
	#define VER_SIMD "WASM"
#elif SIMD == CLANG
	#define VER_SIMD "CLANG"
#elif SIMD == CBMC
	#define VER_SIMD "CBMC"
#else
	#define VER_SIMD "NONE"
#endif

unsigned edge264_version(void) {
	return EDGE264_VERSION_MAJOR << 16 | EDGE264_VERSION_MINOR << 8 | EDGE264_VERSION_PATCH;
}

const char *edge264_version_string(void) {
	return VER_STR(EDGE264_VERSION_MAJOR) "." VER_STR(EDGE264_VERSION_MINOR) "." VER_STR(EDGE264_VERSION_PATCH) " (" COMMIT_ID "); "
		VER_COMPILER "; " TARGET_TRIPLE " (" TARGET_CPU "); SIMD: " VER_SIMD
		"; VARIANTS: " VARIANTS "; CFLAGS: " CFLAGS;
}



int edge264_open(Edge264Decoder **pdec, const Edge264Settings *settings) {
	if (pdec == NULL)
		return EDGE264_BADPARAM;
	*pdec = NULL;
	Edge264Decoder *dec = aligned_alloc(64, sizeof(*dec)); // maximal SIMD type alignment used in edge264
	if (dec == NULL)
		return EDGE264_NOMEM;
	memset(dec, 0, sizeof(*dec));
	if (settings != NULL)
		dec->set = *settings;
	int reserved = 0;
	for (int i = 0; i < sizeof(dec->set.reserved); i++)
		reserved |= dec->set.reserved[i];
	if (reserved || dec->set.flags & ~(EDGE264_SET_LOGTIMINGS * 2 - 1) || dec->set.n_threads > 16 ||
		dec->set.min_reorder_depth < -1 || dec->set.min_reorder_depth > 16 ||
		(dec->set.alloc_cb != NULL) != (dec->set.free_cb != NULL))
		return aligned_free(dec), EDGE264_BADPARAM;
	#ifndef HAS_LOGS
		if (dec->set.flags & (EDGE264_SET_LOGSPS | EDGE264_SET_LOGSEI | EDGE264_SET_LOGHEADERS | EDGE264_SET_LOGMBS))
			return aligned_free(dec), EDGE264_NOTSUP;
	#endif
	if (dec->set.log_cb == NULL)
		dec->set.flags &= EDGE264_SET_NONALCOPY;
	if (dec->set.flags & EDGE264_SET_LOGMBS)
		dec->set.flags |= EDGE264_SET_LOGHEADERS;
	if (dec->set.flags & EDGE264_SET_LOGHEADERS)
		dec->set.flags |= EDGE264_SET_LOGSPS;
	if (dec->set.alloc_cb == NULL) {
		dec->set.alloc_cb = edge264_internal_alloc;
		dec->set.free_cb = edge264_internal_free;
	}
	if ((dec->PPS = aligned_alloc(16, sizeof(*dec->PPS))) == NULL)
		return aligned_free(dec), EDGE264_NOMEM;
	memset(dec->PPS, 0, sizeof(*dec->PPS));
	dec->log_base_us = get_relative_time_us();
	dec->au.currPic[0] = dec->au.currPic[1] = dec->au.spare_frame = -1;
	dec->PrevRefFrameNum[0] = dec->PrevRefFrameNum[1] = -1;
	dec->prevFrameId = UINT_MAX; // wraps to 0 for the first frame
	dec->inter_view_flag = 1;
	dec->au.inter_view_ref = 1;
	dec->base_views = UINT64_MAX;
	dec->frame_top_poc = dec->frame_bottom_poc = INT64_MIN;
	dec->last_output_poc = INT64_MIN;
	
	// select parser functions based on CPU capabilities and logs mode
	dec->worker_loop = ADD_VARIANT(edge264_worker_loop);
	for (int i = 0; i < 32; i++)
		dec->parse_nal_unit[i] = i > 0 && i < 24 ? unsup_NAL : ignore_NAL; // 0 and 24..31 are unspecified and ignored (7.4.1)
	dec->parse_nal_unit[1] = dec->parse_nal_unit[5] = ADD_VARIANT(edge264_parse_slice_layer_without_partitioning);
	dec->parse_nal_unit[6] = dec->parse_nal_unit[12] = ignore_NAL;
	dec->parse_nal_unit[9] = ADD_VARIANT(edge264_parse_access_unit_delimiter);
	dec->parse_nal_unit[7] = dec->parse_nal_unit[15] = ADD_VARIANT(edge264_parse_seq_parameter_set);
	dec->parse_nal_unit[8] = ADD_VARIANT(edge264_parse_pic_parameter_set);
	dec->parse_nal_unit[10] = dec->parse_nal_unit[11] = ADD_VARIANT(edge264_parse_end_of_sequence);
	dec->parse_nal_unit[14] = dec->parse_nal_unit[20] = ADD_VARIANT(edge264_parse_nal_unit_header_extension);
	#if defined(HAS_X86_64_V2) || defined(HAS_X86_64_V3)
		__builtin_cpu_init();
	#endif
	#ifdef HAS_X86_64_V2
		// macOS's clang does not support x86-64-v3/v2 feature string yet
		if (__builtin_cpu_supports("popcnt") &&
			__builtin_cpu_supports("sse3") &&
			__builtin_cpu_supports("sse4.1") &&
			__builtin_cpu_supports("sse4.2") &&
			__builtin_cpu_supports("ssse3")) {
			dec->worker_loop = edge264_worker_loop_v2;
			dec->parse_nal_unit[1] = dec->parse_nal_unit[5] = edge264_parse_slice_layer_without_partitioning_v2;
			dec->parse_nal_unit[7] = dec->parse_nal_unit[15] = edge264_parse_seq_parameter_set_v2;
			dec->parse_nal_unit[8] = edge264_parse_pic_parameter_set_v2;
			dec->parse_nal_unit[9] = edge264_parse_access_unit_delimiter_v2;
			dec->parse_nal_unit[10] = dec->parse_nal_unit[11] = edge264_parse_end_of_sequence_v2;
			dec->parse_nal_unit[14] = dec->parse_nal_unit[20] = edge264_parse_nal_unit_header_extension_v2;
		}
	#endif
	#ifdef HAS_X86_64_V3
		if (__builtin_cpu_supports("avx") &&
			__builtin_cpu_supports("avx2") &&
			__builtin_cpu_supports("bmi") &&
			__builtin_cpu_supports("bmi2") &&
			__builtin_cpu_supports("fma")) {
			dec->worker_loop = edge264_worker_loop_v3;
			dec->parse_nal_unit[1] = dec->parse_nal_unit[5] = edge264_parse_slice_layer_without_partitioning_v3;
			dec->parse_nal_unit[7] = dec->parse_nal_unit[15] = edge264_parse_seq_parameter_set_v3;
			dec->parse_nal_unit[8] = edge264_parse_pic_parameter_set_v3;
			dec->parse_nal_unit[9] = edge264_parse_access_unit_delimiter_v3;
			dec->parse_nal_unit[10] = dec->parse_nal_unit[11] = edge264_parse_end_of_sequence_v3;
			dec->parse_nal_unit[14] = dec->parse_nal_unit[20] = edge264_parse_nal_unit_header_extension_v3;
		}
	#endif
	#ifdef HAS_LOGS
		if (dec->set.flags & EDGE264_SET_LOGHEADERS) {
			dec->parse_nal_unit[1] = dec->parse_nal_unit[5] = edge264_parse_slice_layer_without_partitioning_log;
			dec->parse_nal_unit[8] = edge264_parse_pic_parameter_set_log;
			dec->parse_nal_unit[9] = edge264_parse_access_unit_delimiter_log;
			dec->parse_nal_unit[10] = dec->parse_nal_unit[11] = edge264_parse_end_of_sequence_log;
			dec->parse_nal_unit[14] = dec->parse_nal_unit[20] = edge264_parse_nal_unit_header_extension_log;
		}
		if (dec->set.flags & EDGE264_SET_LOGMBS)
			dec->worker_loop = edge264_worker_loop_log;
		if (dec->set.flags & EDGE264_SET_LOGSPS)
			dec->parse_nal_unit[7] = dec->parse_nal_unit[15] = edge264_parse_seq_parameter_set_log;
		if (dec->set.flags & EDGE264_SET_LOGSEI)
			dec->parse_nal_unit[6] = edge264_parse_sei_log;
		dec->sei_indent = dec->set.flags & EDGE264_SET_LOGHEADERS ? "    " : "  ";
	#endif
	
	// by default start 2 threads per logical core since they often wait for reference rows, but don't hold more frames for them
	int default_depth = dec->set.n_threads;
	if (dec->set.n_threads == 0) {
		#ifdef _WIN32
			int n_cpus = atoi(getenv("NUMBER_OF_PROCESSORS"));
		#else
			int n_cpus = sysconf(_SC_NPROCESSORS_ONLN);
		#endif
		default_depth = clip3(1, 16, n_cpus);
		dec->set.n_threads = default_depth > 1 ? mins(default_depth * 2, 16) : 1;
	}
	if (dec->set.min_reorder_depth <= 0)
		dec->set.min_reorder_depth = dec->set.min_reorder_depth == 0 && dec->set.n_threads > 1 ? default_depth : 0;
	
	// if multithreading is disabled we are done, otherwise initialize all
	if (dec->set.n_threads == 1)
		return *pdec = dec, 0;
	if (pthread_mutex_init(&dec->lock, NULL) == 0) {
		if (pthread_cond_init(&dec->task_ready, NULL) == 0) {
			int conds = 0;
			while (conds < 64 && pthread_cond_init(&dec->task_progress[conds], NULL) == 0)
				conds++;
			if (conds == 64) {
				if (pthread_cond_init(&dec->task_complete, NULL) == 0) {
					int i = 0;
					while (i < dec->set.n_threads && pthread_create(&dec->threads[i], NULL, dec->worker_loop, (void *)((uintptr_t)dec + i)) == 0)
						i++;
					if (i == dec->set.n_threads)
						return *pdec = dec, 0;
					join_threads(dec, i);
					pthread_cond_destroy(&dec->task_complete);
				}
			}
			while (conds-- > 0)
				pthread_cond_destroy(&dec->task_progress[conds]);
			pthread_cond_destroy(&dec->task_ready);
		}
		pthread_mutex_destroy(&dec->lock);
	}
	aligned_free(dec->PPS);
	aligned_free(dec);
	return EDGE264_NOMEM;
}



/**
 * Returns EDGE264_AVAILFRAME if edge264_get_frame has a frame to output.
 */
static int check_avail_frame(Edge264Decoder *dec) {
	int64_t lowest_poc[2] = {INT64_MAX, INT64_MAX}; // [is_bumped]
	for (uint64_t o = dec->to_get_frames; o; o &= o - 1) {
		int pic = __builtin_ctzll(o), is_bumped = dec->output_frames >> pic & 1;
		if (dec->FieldOrderCnt[pic][0] != dec->frame_top_poc)
			lowest_poc[is_bumped] = minll(lowest_poc[is_bumped], dec->FieldOrderCnt[pic][0]);
	}
	if (dec->is_avail_signaled || lowest_poc[1] >= lowest_poc[0])
		return 0;
	dec->is_avail_signaled = 1;
	return EDGE264_AVAILFRAME;
}



// FIXME end_access_unit should call this instead of the opposite for better coverage
int edge264_end_access_unit(Edge264Decoder *dec) {
	if (dec == NULL)
		return EDGE264_BADPARAM;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	end_access_unit(dec);
	int ret = check_avail_frame(dec);
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
	return ret;
}



int edge264_end_sequence(Edge264Decoder *dec) {
	if (dec == NULL)
		return EDGE264_BADPARAM;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	end_sequence(dec);
	int ret = check_avail_frame(dec);
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
	return ret;
}



int edge264_end_stream(Edge264Decoder *dec) {
	if (dec == NULL)
		return EDGE264_BADPARAM;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	end_sequence(dec);
	memset(dec->sps, 0, sizeof(dec->sps)); // reverts to 2D
	memset(dec->PPS, 0, (dec->max_pps_id + 1) * sizeof(*dec->PPS));
	int ret = check_avail_frame(dec);
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
	return ret;
}



void edge264_discard_frames(Edge264Decoder *dec) {
	if (dec == NULL)
		return;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	
	// drop the tasks not started yet, and interrupt the others without waiting for them
	for (unsigned p = dec->pending_tasks; p; p &= p - 1) {
		int i = __builtin_ctz(p);
		if (dec->set.nal_cb != NULL)
			dec->set.nal_cb(dec->set.nal_ctx, dec->tasks[i].gb.nal_ref, 0);
	}
	dec->busy_tasks &= ~dec->pending_tasks;
	dec->pending_tasks = 0;
	__atomic_store_n(&dec->reset_tasks, 1, __ATOMIC_RELAXED);
	for (int i = 0; dec->set.n_threads > 1 && i < 64; i++)
		pthread_cond_broadcast(&dec->task_progress[i]); // no frame will progress anymore
	dec->to_get_frames = dec->output_frames = 0; // discard all frames rather than outputting them
	dec->frame_top_poc = INT64_MIN; // and skip end_access_unit
	end_sequence(dec);
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
}



void edge264_close(Edge264Decoder **pdec) {
	Edge264Decoder *dec = pdec != NULL ? *pdec : NULL;
	if (dec != NULL) {
		*pdec = NULL;
		if (dec->set.n_threads > 1) {
			join_threads(dec, dec->set.n_threads);
			pthread_mutex_destroy(&dec->lock);
			pthread_cond_destroy(&dec->task_ready);
			for (int i = 0; i < 64; i++)
				pthread_cond_destroy(&dec->task_progress[i]);
			pthread_cond_destroy(&dec->task_complete);
		}
		for (int i = 0; i < 64; i++) {
			if (dec->samples_buffers[i] != NULL)
				dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[i], dec->alloc_refs[i]);
			if (dec->mb_buffers[i] != NULL)
				aligned_free(dec->mb_buffers[i] - 1);
		}
		for (int i = 0; i < 32; i++) {
			if (dec->set.nal_cb != NULL && dec->pending_tasks & 1u << i) // slices that no worker started
				dec->set.nal_cb(dec->set.nal_ctx, dec->tasks[i].gb.nal_ref, 0);
			aligned_free(dec->tasks[i].nal_copy);
		}
		aligned_free(dec->PPS);
		aligned_free(dec);
	}
}



int edge264_decode_nal(Edge264Decoder *dec, const uint8_t *buf, size_t size, void *nal_ref, uint64_t frame_ref)
{
	// initial checks before parsing
	if (dec == NULL || buf == NULL || size == 0)
		return EDGE264_BADPARAM;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	
	// give back the samples from the application that are not used anymore, including the last frame lent
	if (dec->set.alloc_cb != edge264_internal_alloc) {
		for (uint64_t o = ~(unavail_frames(dec) | r_frames(dec) | w_frames(dec)); o; o &= o - 1) {
			int i = __builtin_ctzll(o);
			if (dec->samples_buffers[i] != NULL) {
				dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[i], dec->alloc_refs[i]);
				dec->samples_buffers[i] = NULL;
			}
		}
	}
	
	// parse the NAL byte header and prefill the cache with the next byte, since refill reads 2 bytes before CPB
	dec->nal_buf = buf;
	dec->frame_ref = frame_ref;
	dec->nal_ref_idc = buf[0] >> 5 & 0x3;
	dec->nal_unit_type = buf[0] & 0x1f;
	dec->gb.cpb_off = 2 - (ptrdiff_t)size;
	dec->gb.end = buf + size;
	dec->gb.oob = buf[0] >> 7; // forbidden_zero_bit
	dec->gb.nal_ref = nal_ref;
	dec->gb.msb_cache = (size_t)((size > 1 ? buf[1] : 0) << 1 | 1) << (SIZE_BIT - 9);
	refill(&dec->gb, 0);
	Parser parser = dec->parse_nal_unit[dec->nal_unit_type];
	dec->nal_text = NULL;
	dec->log_pos = 0;
	if (dec->set.flags & EDGE264_SET_LOGHEADERS || (dec->set.flags & EDGE264_SET_LOGSPS && (dec->nal_unit_type == 7 || dec->nal_unit_type == 15))) {
		dec->log_pos = snprintf(dec->log_buf, sizeof(dec->log_buf),
			"\n- nal_ref_idc: %u\n"
			"  nal_unit_type: %u # %s\n",
			dec->nal_ref_idc,
			dec->nal_unit_type, nal_unit_type_names[dec->nal_unit_type]);
	}
	int ret = parser(dec);
	// printf("nal_unit_type=%d, ret=%d\n\n", dec->nal_unit_type, ret);
	assert(__builtin_popcountll((dec->au.next_short_term_frames | dec->au.next_long_term_frames) & dec->base_views) <= maxs(dec->sps[0].max_num_ref_frames, 1));
	assert(__builtin_popcountll((dec->au.next_short_term_frames | dec->au.next_long_term_frames) & ~dec->base_views) <= maxs(dec->sps[1].max_num_ref_frames, 1));
	assert(__builtin_popcountll(dec->to_get_frames & ~dec->output_frames & dec->base_views) <= dec->sps[0].max_num_reorder_frames);
	assert(__builtin_popcountll(dec->to_get_frames & ~dec->output_frames & ~dec->base_views) <= dec->sps[1].max_num_reorder_frames);
	assert(__builtin_popcountll(dpb_frames(dec, 0)) <= dec->sps[0].max_dec_frame_buffering);
	assert(__builtin_popcountll(dpb_frames(dec, 1)) <= dec->sps[1].max_dec_frame_buffering);
	
	// give back the NAL if it was consumed, unless a task took charge of it
	if (dec->set.nal_cb != NULL && dec->gb.end != NULL && ret < EDGE264_FULL)
		dec->set.nal_cb(dec->set.nal_ctx, dec->gb.nal_ref, ret);
	if (ret == 0)
		ret = check_avail_frame(dec);
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
	return ret;
}



int edge264_get_frame(Edge264Decoder *dec, Edge264Frame *out) {
	if (dec == NULL || out == NULL)
		return EDGE264_BADPARAM;
	if (dec->set.n_threads > 1)
		pthread_mutex_lock(&dec->lock);
	
	// give back the samples from the application that are not used anymore
	if (dec->set.alloc_cb != edge264_internal_alloc) {
		for (uint64_t o = ~(unavail_frames(dec) | r_frames(dec) | w_frames(dec)); o; o &= o - 1) {
			int i = __builtin_ctzll(o);
			if (dec->samples_buffers[i] != NULL) {
				dec->set.free_cb(dec->set.alloc_ctx, dec->samples_buffers[i], dec->alloc_refs[i]);
				dec->samples_buffers[i] = NULL;
			}
		}
	}
	
	// find lowest to-output POC, excluding current frame
	int64_t lowest_poc = INT64_MAX;
	for (uint64_t o = dec->to_get_frames; o; o &= o - 1) {
		int pic = __builtin_ctzll(o);
		int64_t poc = dec->FieldOrderCnt[pic][0];
		if (poc != dec->frame_top_poc && poc < lowest_poc)
			lowest_poc = poc;
	}

	// select bumped/non-bumped frames matching this POC
	int pics[2] = {-1, -1};
	for (uint64_t o = dec->to_get_frames; o; o &= o - 1) {
		int pic = __builtin_ctzll(o), v = ~dec->base_views >> pic & 1;
		// on ties take the oldest frame
		if (dec->FieldOrderCnt[pic][0] == lowest_poc && (pics[v] < 0 || (int32_t)(dec->FrameIds[pic] - dec->FrameIds[pics[v]]) < 0))
			pics[v] = pic;
	}

	// output once pic0 or pic1 is set and all of them are bumped and fully decoded
	int pic0 = pics[0], pic1 = pics[1], res = EDGE264_NOFRAME;
	if ((pic0 >= 0 || pic1 >= 0) &&
		(pic0 < 0 || dec->output_frames & 1ull << pic0) &&
		(pic1 < 0 || dec->output_frames & 1ull << pic1))
	{
		while ((pic0 >= 0 && __atomic_load_n(&dec->next_deblock_addr[pic0], __ATOMIC_RELAXED) != INT_MAX) || (pic1 >= 0 && __atomic_load_n(&dec->next_deblock_addr[pic1], __ATOMIC_RELAXED) != INT_MAX))
			pthread_cond_wait(&dec->task_complete, &dec->lock);
		memset(out, 0, sizeof(*out));
		out->fmt = dec->format;
		out->fmt.flags = (out->fmt.flags & ~EDGE264_FMT_MVC) | (pic1 >= 0 ? EDGE264_FMT_MVC : 0); // unset for frames preceding the first SSPS
		int top = out->fmt.crop_offsets[0];
		int left = out->fmt.crop_offsets[3];
		int offY = top * out->fmt.stride_luma + (left << (out->fmt.bit_depth > 8));
		int topC = top >> (out->fmt.chroma_format_idc == 1);
		int leftC = left >> (out->fmt.chroma_format_idc < 3);
		int offC = dec->plane_size_Y + topC * out->fmt.stride_chroma + (leftC << (out->fmt.bit_depth > 8));
		if (pic0 >= 0) {
			out->samples[0] = dec->samples_buffers[pic0] + offY;
			out->samples[1] = dec->samples_buffers[pic0] + offC;
			out->samples[2] = dec->samples_buffers[pic0] + offC + (out->fmt.stride_chroma >> 1);
			out->alloc_ref = dec->alloc_refs[pic0];
		}
		if (pic1 >= 0) {
			out->samples_mvc[0] = dec->samples_buffers[pic1] + offY;
			out->samples_mvc[1] = dec->samples_buffers[pic1] + offC;
			out->samples_mvc[2] = dec->samples_buffers[pic1] + offC + (out->fmt.stride_chroma >> 1);
			out->alloc_ref_mvc = dec->alloc_refs[pic1];
		}
		int first = pic0 < 0 || (pic1 >= 0 && (int32_t)(dec->FrameIds[pic1] - dec->FrameIds[pic0]) < 0) ? pic1 : pic0;
		uint64_t views = (pic0 >= 0 ? 1ull << pic0 : 0) | (pic1 >= 0 ? 1ull << pic1 : 0);
		int64_t bottom_poc = dec->FieldOrderCnt[first][1];
		out->display_order = lowest_poc;
		out->frame_ref = dec->frame_refs[first];
		out->decode_order = dec->FrameIds[first];
		out->frame_flags = (dec->erroneous_frames & views ? EDGE264_FRM_CONCEALED : 0) |
			(dec->missing_ref_frames & views ? EDGE264_FRM_MISSINGREF : 0) |
			(lowest_poc < dec->last_output_poc ? EDGE264_FRM_OUTOFORDER : 0) |
			(dec->slice_type_frames[0] & views ? EDGE264_FRM_HASPSLICE : 0) |
			(dec->slice_type_frames[1] & views ? EDGE264_FRM_HASBSLICE : 0) |
			(dec->slice_type_frames[2] & views ? EDGE264_FRM_HASISLICE : 0) |
			(lowest_poc != bottom_poc ? EDGE264_FRM_INTERLACED : 0) |
			(lowest_poc < bottom_poc ? EDGE264_FRM_TOPFIELDFIRST : 0);
		assert((dec->to_get_frames & dec->output_frames & views) == views);
		dec->to_get_frames &= ~views;
		dec->output_frames &= ~views;
		dec->last_output_poc = lowest_poc > dec->last_output_poc ? lowest_poc : dec->last_output_poc;
		res = 0;
	}
	if (dec->set.n_threads > 1)
		pthread_mutex_unlock(&dec->lock);
	return res;
}
