/**
 * Every file should be compilable on its own by including this file.
 */

#ifndef edge264_COMMON_H
#define edge264_COMMON_H

#include <assert.h>
#include <limits.h>
#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
	#include <processthreadsapi.h>
	#include <profileapi.h>
	#define ssize_t ptrdiff_t
	#define aligned_alloc(alignment, size) _aligned_malloc(size, alignment)
	#define aligned_free _aligned_free
#elif defined(__ANDROID__) && __ANDROID_API__ < 28
	#include <malloc.h> // Bionic provides aligned_alloc only since API 28
	#include <unistd.h>
	#include <sys/resource.h>
	#define aligned_alloc(alignment, size) memalign(alignment, size)
	#define aligned_free free
#else
	#include <unistd.h>
	#include <sys/resource.h>
	#define aligned_free free
#endif

// Automatic selection of SIMD backend if not defined by environment
#define NONE 0 // work in progress to allow scalar decoding, not enabled yet
#define SSE 1
#define NEON 2
#define WASM 3
#define CLANG 4
#define CBMC 5
#ifndef SIMD
	#if defined(__CPROVER__)
		#define SIMD CBMC
	#elif defined(__wasm_simd128__) // placed ahead to favor explicit WASM over SSE/NEON-inferred
		#define SIMD WASM
	#elif defined(__SSE2__)
		#define SIMD SSE
	#elif defined(__ARM_NEON)
		#define SIMD NEON
	#elif defined(__clang__)
		#define SIMD CLANG
	#else
		#error "No supported vector intrinsics found (SSE, NEON, WASM, clang)"
	#endif
#endif
#if SIMD == SSE
	#include <immintrin.h>
#elif SIMD == NEON
	#include <arm_neon.h>
#elif SIMD == WASM
	#include <wasm_simd128.h>
#endif

// Values for the current VARIANT that may be passed during compilation
#define LOGS 1
#define X86_64_V2 2
#define X86_64_V3 3
#ifndef ADD_VARIANT
	#define ADD_VARIANT(f) f
#endif

#include "../edge264.h"



/**
 * Fields declared in structs should not impose wrapping on arithmetic, thus
 * should preferably promote to signed integers:
 * - for 8|16 bit scalars, prefer unsigned if range of values allow it
*    (simpler range checks for CBMC)
 * - for 32|64 bit scalars, prefer signed if range of values allow it
 * - for vectors, prefer signed if range of values allow it
 */
typedef int8_t i8x4 __attribute__((vector_size(4)));
typedef int8_t i8x8 __attribute__((vector_size(8)));
typedef uint8_t u8x8 __attribute__((vector_size(8)));
typedef int16_t i16x4 __attribute__((vector_size(8)));
typedef uint16_t u16x4 __attribute__((vector_size(8)));
typedef int32_t i32x2 __attribute__((vector_size(8)));
typedef int8_t i8x16 __attribute__((vector_size(16)));
typedef int16_t i16x8 __attribute__((vector_size(16)));
typedef int32_t i32x4 __attribute__((vector_size(16)));
typedef int64_t i64x2 __attribute__((vector_size(16)));
typedef uint8_t u8x16 __attribute__((vector_size(16)));
typedef uint16_t u16x8 __attribute__((vector_size(16)));
typedef uint32_t u32x4 __attribute__((vector_size(16)));
typedef uint64_t u64x2 __attribute__((vector_size(16)));
typedef int8_t i8x32 __attribute__((vector_size(32))); // alignment for 256-bit extensions
typedef int16_t i16x16 __attribute__((vector_size(32)));
typedef uint16_t u16x16 __attribute__((vector_size(32)));
typedef int32_t i32x8 __attribute__((vector_size(32)));
typedef int32_t i32x16 __attribute__((vector_size(64))); // for initialization of neighbouring offsets



/**
 * Bitstream parsing context is put in a struct so that it can be included at
 * the start of both stream and nal structures, thus their pointers can be sent
 * to bitstream functions without offsets.
 */
typedef struct {
	const uint8_t *end; // first byte past end of buffer, capped to 001 or 000 sequence when detected
	ptrdiff_t cpb_off; // CPB offset relative to end (CPB = end + cpb_off), positive when overreading
	union { size_t lsb_cache; size_t range; };
	union { size_t msb_cache; size_t offset; };
	int oob; // set when get_ue/get_se read an out-of-bounds value (returned as 0)
} Edge264GetBits;



/**
 * Although we waste some space by storing some neighbouring values for more
 * than their lifespans, packing everything in a single structure is arguably
 * the simplest to maintain. Neighbouring values from the same or a different
 * macroblock are obtained with memory offsets precomputed in ctx. With this
 * technique we spare the use of intermediate caches thus reduce memory writes.
 * 
 * In 9.3.3.1.1, ctxIdxInc is always the result of flagA+flagB or flagA+2*flagB,
 * so we use Edge264CtxIdxFlags to pack flags together to allow adding them in
 * parallel with flagsA + flagsB + (flagsB & twice).
 * 
 * CABAC bit values of 8x8 blocks are stored in compact 8-bit patterns that
 * allow retrieving A+B*2 efficiently:
 *   1 6
 * 0|5 3
 * 4|2 7
 */
typedef union {
	struct {
		uint8_t mb_field_decoding_flag;
		uint8_t mb_skip_flag;
		uint8_t mb_type_I_NxN;
		uint8_t mb_type_B_Direct;
		uint8_t transform_size_8x8_flag;
		uint8_t intra_chroma_pred_mode_non_zero;
		uint8_t CodedBlockPatternChromaDC;
		uint8_t CodedBlockPatternChromaAC;
		union { uint8_t coded_block_flags_16x16[3]; int32_t coded_block_flags_16x16_s; };
		union { uint8_t inter_eqs[4]; uint32_t inter_eqs_s; }; // 2 flags per 4x4 block storing right/bottom equality of mvs&ref, not part of ctxIdxInc but packed here to save space
	};
	i8x16 v;
} Edge264CtxIdxFlags;
static const Edge264CtxIdxFlags flags_twice = {
	.CodedBlockPatternChromaDC = 1,
	.CodedBlockPatternChromaAC = 1,
	.coded_block_flags_16x16 = {1, 1, 1},
};
typedef struct {
	union {
		struct {
			uint8_t mbIsInterFlag:1; // 0..1
			uint8_t filterInternalEdgesFlag:1; // 0..1, cleared once deblocked
			uint8_t filterLeftMbEdgeFlag:1; // 0..1
			uint8_t filterTopMbEdgeFlag:1; // 0..1
		};
		uint8_t deblock_flags; // all 4 bits above
	};
	int8_t FilterOffsetA; // -12..12
	int8_t FilterOffsetB; // -12..12
	uint8_t recovery_bits; // bit 0 is flipped for each new frame, bits 1-7 are 0 if correct or a 1..65 concealment weight
	union { int8_t QP[3]; i8x4 QP_s; }; // [iYCbCr], -36..51, _36..39, -36..39, QP in the spec (signed version)
	union { uint32_t bits[2]; uint64_t bits_l; }; // 0..0xffffff {cbp/ref_idx_nz, cbf_Y/Cb/Cr 8x8}
	union { int8_t Intra4x4PredMode[16]; int32_t Intra4x4PredMode_s[4]; i8x16 Intra4x4PredMode_v; }; // [i4x4]
	union { uint8_t nC[48]; int32_t nC_s[12]; i8x16 nC_v[3]; }; // 0..16 for CAVLC (number of coeffs) and deblocking, 0 if unavailable
	union { uint8_t absMvd[64]; int64_t absMvd_l[8]; i8x16 absMvd_v[4]; }; // [LX][i4x4][compIdx], 0..128
	// fields used by mbCol thus kept together for slice prefetching (do not reorder!)
	Edge264CtxIdxFlags f;
	union { int8_t refIdx[8]; int32_t refIdx_s[2]; int64_t refIdx_l; }; // [LX][i8x8], -1..31
	union { int8_t refPic[8]; int32_t refPic_s[2]; int64_t refPic_l; }; // [LX][i8x8], -1..63
	union { int16_t mvs[64]; int32_t mvs_s[32]; int64_t mvs_l[16]; i16x8 mvs_v[8]; }; // [LX][i4x4][compIdx], -32768..32767
} Edge264Macroblock;
static Edge264Macroblock unavail_mb = {
	.f.mb_skip_flag = 1,
	.f.mb_type_I_NxN = 1,
	.f.mb_type_B_Direct = 1,
	.refIdx = {-1, -1, -1, -1, -1, -1, -1, -1},
	.bits[0] = 0xac, // cbp
	.Intra4x4PredMode = {-2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2, -2},
};



/**
 * Parameter sets are defined as structs so that we can parse them into
 * temporary storage, then copy them into persistent context after
 * trailing_bits are detected.
 */
typedef struct {
	union {
		struct {
			uint8_t chroma_format_idc; // 0..3
			uint8_t ChromaArrayType; // 0..3
			uint8_t BitDepth_Y; // 8..14
			uint8_t BitDepth_C;
			uint16_t pic_width_in_mbs; // 1..1023
			uint16_t pic_height_in_mbs; // 1..1055
			uint16_t frame_crop_offsets[4]; // {top,right,bottom,left}
		};
		i8x16 frame_format;
	};
	uint8_t qpprime_y_zero_transform_bypass_flag; // 0..1
	uint8_t log2_max_frame_num; // 4..16
	uint8_t pic_order_cnt_type; // 0..2
	uint8_t log2_max_pic_order_cnt_lsb; // 4..16, pic_order_cnt_type==0
	uint8_t delta_pic_order_always_zero_flag; // 0..1, pic_order_cnt_type==1
	uint8_t num_ref_frames_in_pic_order_cnt_cycle; // 0..255, pic_order_cnt_type==1
	uint8_t max_num_ref_frames; // 0..16, capped at 8 with MVC so that each view fits in 32 slots
	uint8_t frame_mbs_only_flag; // 0..1
	uint8_t mb_adaptive_frame_field_flag; // 0..1
	uint8_t direct_8x8_inference_flag; // 0..1
	uint8_t max_dec_frame_buffering; // 0..16
	uint8_t max_num_reorder_frames; // 0..16
	uint8_t nal_hrd_cpb_cnt; // 0..32, zero when nal_hrd_parameters_present_flag is zero
	uint8_t vcl_hrd_cpb_cnt; // 0..32, zero when vcl_hrd_parameters_present_flag is zero
	uint8_t initial_cpb_removal_delay_length; // 1..32
	uint8_t cpb_removal_delay_length; // 1..32
	uint8_t dpb_output_delay_length; // 1..32
	uint8_t time_offset_length; // 0..31
	uint8_t pic_struct_present_flag; // 0..1
	uint8_t seq_scaling_matrix_present_flag; // 0..1
	int16_t offset_for_non_ref_pic; // -32768..32767, pic_order_cnt_type==1
	int16_t offset_for_top_to_bottom_field; // -32768..32767, pic_order_cnt_type==1
	int16_t PicOrderCntDeltas[255]; // -32768..32767, pic_order_cnt_type==1
	uint32_t num_units_in_tick; // 0..2^32-1
	uint32_t time_scale; // 0..2^32-1
	union { uint8_t weightScale4x4[6][16]; u8x16 weightScale4x4_v[6]; };
	union { uint8_t weightScale8x8[6][64]; u8x16 weightScale8x8_v[6*4]; };
} Edge264SeqParameterSet;
typedef struct {
	uint8_t entropy_coding_mode_flag; // 0..1
	uint8_t bottom_field_pic_order_in_frame_present_flag; // 0..1
	uint8_t num_ref_idx_active[2]; // 1..32, non-zero if PPS has been initialized
	uint8_t weighted_pred_flag; // 0..1
	uint8_t weighted_bipred_idc; // 0..2
	uint8_t QPprime_Y; // 0..87
	int8_t chroma_qp_index_offset; // -12..12
	uint8_t deblocking_filter_control_present_flag; // 0..1
	uint8_t constrained_intra_pred_flag; // 0..1
	uint8_t transform_8x8_mode_flag; // 0..1
	uint8_t pic_scaling_matrix_present_flag; // 0..1
	int8_t second_chroma_qp_index_offset; // -12..12
	union { uint8_t weightScale4x4[6][16]; u8x16 weightScale4x4_v[6]; }; // 0 to fall back to SPS
	union { uint8_t weightScale8x8[6][64]; u8x16 weightScale8x8_v[6*4]; };
} Edge264PicParameterSet;



/**
 * This structure stores all the data necessary to decode a slice, such that it
 * can be copied into Edge264Context when a worker starts decoding it.
 */
typedef struct {
	Edge264GetBits gb; // must be first in struct to use the same pointer for bitstream functions
	uint8_t slice_type; // 0..2
	uint8_t field_pic_flag; // 0..1
	uint8_t bottom_field_flag; // 0..1
	uint8_t MbaffFrameFlag; // 0..1
	uint8_t direct_spatial_mv_pred_flag; // 0..1
	uint8_t luma_log2_weight_denom; // 0..7
	uint8_t chroma_log2_weight_denom; // 0..7
	uint8_t disable_deblocking_filter_idc; // 0..2
	int8_t FilterOffsetA; // -12..12
	int8_t FilterOffsetB; // -12..12
	uint8_t ChromaArrayType; // 0..3
	uint8_t direct_8x8_inference_flag; // 0..1
	uint8_t col_short_term; // 0..1, RefPicList[1][0] is a short-term ref (inter-view refs are not, G.8.4)
	uint8_t cabac_init_idc; // 0..3
	int8_t next_deblock_idc; // -1..63, -1 if next_deblock_addr is not written back to dec, currPic otherwise
	uint8_t frame_flip_bit; // 0..1
	uint16_t pic_width_in_mbs; // 1..1023
	uint16_t pic_height_in_mbs; // 1..1055
	uint16_t stride[3]; // 16..65472 (at max width, 16bit & field pic), [iYCbCr]
	uint32_t FrameId;
	int32_t plane_size_Y;
	int32_t plane_size_C;
	int32_t next_deblock_addr; // INT_MIN..INT_MAX
	int32_t first_mb_in_slice; // 0..139263
	uint64_t prev_long_term_frames;
	union { int8_t QP[3]; i8x4 QP_s; }; // same as mb
	Edge264UnrefCb unref_cb; // copy from decode_NAL
	void *unref_arg; // copy from decode_NAL
	Edge264Macroblock *mb_buffer;
	Edge264Macroblock *mbCol_buffer;
	uint8_t *samples_buffers[64];
	union { uint16_t samples_clip[3][8]; i16x8 samples_clip_v[3]; }; // [iYCbCr], maximum sample value
	union { int8_t RefPicList[2][32]; int64_t RefPicList_l[8]; i8x16 RefPicList_v[4]; }; // -1..63
	union { int16_t diff_poc[64]; i16x8 diff_poc_v[8]; }; // -32768..32767
	Edge264PicParameterSet pps;
	union { int16_t explicit_weights[3][64]; i16x8 explicit_weights_v[3*8]; }; // [iYCbCr][LX][RefIdx], -128..128
	int8_t explicit_offsets[3][64]; // -128..127
} Edge264Task;



/**
 * This structure stores the context data needed by each thread to decode
 * a slice, such that we can dedicate a single register pointer to it.
 */
typedef struct Edge264Context {
	Edge264Task t; // must be first in struct to use the same pointer for bitstream functions
	int8_t Intra4x4PredMode_inter; // 2 or -2 (constrained intra), keep 4 byte aligned for SSSE3 set8 optimization
	int8_t thread_id; // -1..15
	uint8_t mb_qp_delta_nz; // 0..1
	uint16_t mbx;
	uint16_t mby;
	int32_t CurrMbAddr;
	int32_t mb_skip_run;
	uint8_t *samples_mb[3]; // address of top-left byte of each plane in current macroblock
	Edge264Macroblock * _mb; // backup storage for macro mb
	const Edge264Macroblock * _mbA; // backup storage for macro mbA
	const Edge264Macroblock * _mbB; // backup storage for macro mbB
	const Edge264Macroblock * _mbC; // backup storage for macro mbC
	const Edge264Macroblock * _mbD; // backup storage for macro mbD
	const Edge264Macroblock *mbCol;
	Edge264Decoder *d;
	Edge264CtxIdxFlags inc; // increments for CABAC indices of macroblock syntax elements
	union { uint8_t unavail4x4[48]; i8x16 unavail4x4_v[3]; }; // unavailability of neighbouring A/B/C/D blocks
	union { uint8_t unavail_intra[16]; i8x16 unavail_intra_v; }; // unavail4x4 for intra prediction
	union { uint8_t nC_inc[3][16]; i8x16 nC_inc_v[3]; }; // stores the intra/inter default increment from unavailable neighbours (9.3.3.1.1.9)
	union { uint8_t cabac[1024]; i8x16 cabac_v[64]; };
	
	// neighbouring offsets (relative to the start of each array in mb)
	union { int16_t A4x4_int8[16]; i16x16 A4x4_int8_v; };
	union { int32_t B4x4_int8[16]; i32x16 B4x4_int8_v; };
	union { int16_t ACbCr_int8[16]; i16x8 ACbCr_int8_v[2]; };
	union { int32_t BCbCr_int8[16]; i32x8 BCbCr_int8_v[2]; };
	union { int8_t refIdx4x4_C[16]; int32_t refIdx4x4_C_s[4]; i8x16 refIdx4x4_C_v; }; // shuffle vector for mv prediction
	union { int16_t absMvd_A[16]; i16x16 absMvd_A_v; };
	union { int32_t absMvd_B[16]; i32x16 absMvd_B_v; };
	union { int16_t mvs_A[16]; i16x16 mvs_A_v; };
	union { int32_t mvs_B[16]; i32x16 mvs_B_v; };
	union { int32_t mvs_C[16]; i32x16 mvs_C_v; };
	union { int32_t mvs_D[16]; i32x16 mvs_D_v; };
	
	// Inter context
	uint8_t transform_8x8_mode_flag; // updated during parsing to account for noSubMbPartSizeLessThan8x8Flag
	uint8_t num_ref_idx_mask;
	int16_t DistScaleFactor[32]; // [refIdxL0]
	union { int8_t clip_ref_idx[8]; i8x8 clip_ref_idx_v; }; // -1..31
	union { uint8_t MapPicToList0[64]; i8x16 MapPicToList0_v[4]; };
	union { uint8_t implicit_weights[32][32]; i8x16 implicit_weights_v[32][2]; }; // w1 for [ref0][ref1], stored with +64 offset
	union { uint8_t edge_buf[2016]; int64_t edge_buf_l[252]; i8x16 edge_buf_v[126]; };
	
	// Residuals context
	union { uint16_t ctxIdxOffsets[4]; i16x4 ctxIdxOffsets_l; }; // {cbf,sig_flag,last_sig_flag,coeff_abs}
	union { uint8_t coeff_abs_inc[8]; i8x8 coeff_abs_inc_l; };
	union { uint8_t sig_inc[64]; i8x8 sig_inc_l; i8x16 sig_inc_v[4]; };
	union { uint8_t last_inc[64]; i8x8 last_inc_l; i8x16 last_inc_v[4]; };
	union { uint8_t scan[64]; i8x4 scan_s; i8x8 scan_l; i8x16 scan_v[4]; };
	union { int8_t QP_C[2][64]; i8x16 QP_C_v[8]; };
	union { int32_t c[64]; i32x4 c_v[16]; i32x8 c_V[8]; }; // non-scaled residual coefficients
	
	// Deblocking context
	union { uint8_t alpha[16]; int32_t alpha_s[4]; i8x16 alpha_v; }; // {internal_Y,internal_Cb,internal_Cr,0,0,0,0,0,left_Y,left_Cb,left_Cr,0,top_Y,top_Cb,top_Cr,0}
	union { uint8_t beta[16]; int32_t beta_s[4]; i8x16 beta_v; }; // 0..18
	union { int32_t tC0_s[16]; int64_t tC0_l[8]; i8x16 tC0_v[4]; i8x32 tC0_V[2]; }; // 4 bytes per edge in deblocking order -> 8 luma edges then 8 alternating Cb/Cr edges
	
	// Logging context
	uint64_t log_base_us; // timestamp of decoder initialization
	Edge264LogCb log_cb;
	void *log_ctx;
	const char *log_indent;
	uint16_t log_pos; // next writing position in log_buf
	char log_buf[4096];
} Edge264Context;
#define mb ctx->_mb
#define mbA ctx->_mbA
#define mbB ctx->_mbB
#define mbC ctx->_mbC
#define mbD ctx->_mbD



/**
 * Access unit state changed by slice headers, parsed into temporary storage
 * which overwrites the decoder copy once the header is valid (local_* fields
 * only pass values between parsing functions).
 */
typedef struct {
	int8_t view_id; // 0..1, view of the last slice accepted
	int8_t currPic[2]; // [view], slot of each view of the current frame, or -1 if absent
	int8_t is_curr_ref[2]; // [view], nal_ref_idc != 0
	int8_t is_idr_frame;
	int8_t is_mmco5_frame; // applied by end_access_unit to all views
	int8_t inter_view_ref; // 0..1, inter_view_flag of the base view
	int8_t local_mmco5Pic; // slot of the current view rebased by the mmco5 of the frame being ended, or -1
	int8_t spare_frame; // allocated slot kept for the absent view of the current frame, or -1
	uint8_t pic_parameter_set_id; // of the last view entered, for detecting new access units
	int32_t idr_pic_id; // of the last view entered, for detecting new access units
	int32_t pic_order_cnt_lsb; // of the last view entered, for detecting new access units
	int32_t delta_pic_order_cnt_bottom; // of the last view entered, for detecting new access units
	int32_t delta_pic_order_cnt0; // of the last view entered, for detecting new access units
	int32_t delta_pic_order_cnt1; // of the last view entered, for detecting new access units
	int32_t local_FrameNum; // of the current slice
	int64_t local_TopFieldOrderCnt; // of the current slice, including poc_msb
	int64_t local_BottomFieldOrderCnt; // of the current slice, including poc_msb
	uint64_t local_gap_pics; // slots reserved for the non-existing frames of a frame_num gap
	uint64_t local_gap_unrefs; // short-term references removed to make room for non-existing frames
	uint64_t next_short_term_frames; // short-term/non-existing references to apply at end_access_unit
	uint64_t next_long_term_frames; // long-term/non-existing references to apply at end_access_unit
	union { int8_t next_LongTermFrameIdx[64]; i8x16 next_LongTermFrameIdx_v[4]; }; // to apply at end_access_unit
} Edge264AccessUnit;



/**
 * This structure stores all variables scoped to the entire stream.
 * 
 * These fields are divided in four scopes, from outermost to innermost:
 * _ decoder: from edge264_open to edge264_close, spanning all sequences
 * _ sequence: reinits at each flush, end of buffer, end of sequence/stream
 *   NAL, change of frame format in SPS/SSPS
 * _ GOP: splits at an IDR frame or after a frame with mmco5
 * _ access unit: active while currPic[0]>=0 or currPic[1]>=0, ends when the
 *   next one starts or at the end of sequence
 *
 * The frame buffer stores empty and used frames with a Structure Of Arrays
 * pattern, while using as few arrays as possible to prevent impossible storage
 * patterns (e.g. a ref being both short and long term).
 * It keeps a pool of allocated frames for reuse. When decoding a new frame:
 * _ A frame slot is chosen then immediately inserted in the DPB (a subset of
 *   the frame buffer).
 * _ When selected by the "bumping" process for output, it is marked in
 *   output_frames (it may still be in the DPB, though not waiting for output).
 * _ edge264_get_frame yields the bumped frame with lowest POC. Once returned
 *   to edge264 the frame slot is kept to be reused for another frame.
 * 
 * Ref flags are stored in prev_short_term_frames and prev_long_term_frames bitfields:
 * _ short-term refs have values (1, 0)
 * _ long-term refs have values (0, 1)
 * _ non-existing refs from gaps in frame_num have values (1, 1)
 * Output status is stored in to_get_frames and output_frames bitfields:
 * _ frames held for reordering in the DPB have values (1, 0)
 * _ frames that have been bumped from the DPB for output and are stored for
 *   future retrieval by get_frame have values (1, 1)
 * _ frames yielded by get_frame and waiting to be returned have values (0, 1)
 * Memory management control operations are captured by next_short_term_frames
 * and next_long_term_frames which store the future state of references of each
 * view that will replace the previous one when the current frame is complete.
 * 
 * With MVC, as per spec the bumping process operates independently on
 * left&right views, so output status is tracked per view. edge264_get_frame
 * simply takes the next pair of bumped frames with the lowest POC. Base views
 * are allocated in slots 0..31 and non-base views in slots 32..63., and
 * max_num_ref_frames is capped at 8 so they never starve.
 * With multithreading, a frame being in DPB or bumped is independent from its
 * decoding state. It may be bumped even before starting to decode. However it
 * must be complete to be yielded by get_frame.
 * A frame slot is free for reuse when it is not a reference [anymore], it has
 * been yielded and reclaimed after edge264_get_frame, and it is not being used
 * as a reference in the asynchronous decoding of another frame.
 * 
 * edge264 applies a number of limits on the sizes of the different structures
 * storing frames. Hitting any of these limits will trigger ENOBUFS to block
 * until a frame slot is freed:
 * _ number of frames in the DPB (max_dec_frame_buffering)
 * _ number of slots of each view (base_views), a new frame needing one in both
 *   views with MVC, so that ending it can always insert its missing view
 */
typedef int (*Parser)(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
typedef struct Edge264Decoder {
	// decoder scope
	Edge264GetBits gb; // must be first in the struct to use the same pointer for bitstream functions
	int8_t shutdown; // 0..1, set to order worker threads to exit
	int8_t nal_ref_idc; // 2 significant bits, value for the current NAL
	int8_t nal_unit_type; // 5 significant bits, value for the current NAL
	int8_t IdrPicFlag; // 1 significant bit, value for the current slice NAL
	int8_t inter_view_flag; // 1 significant bit, value of the current prefix NAL
	uint8_t max_pps_id; // 0..255, last index of PPS
	uint32_t prevFrameId; // starts at UINT_MAX to wrap to 0 for the first frame
	int32_t poc_msb; // upper 32 bits of 64-bit POCs, incremented at each GOP
	int32_t plane_size_Y;
	int32_t plane_size_C;
	Parser parse_nal_unit[32];
	Edge264PicParameterSet *PPS; // [pic_parameter_set_id], grown in powers of 2
	void *(*worker_loop)(void *);
	uint8_t *samples_buffers[64];
	Edge264Macroblock *mb_buffers[64];
	uint64_t frame_flip_bits; // bitfield storing target values of bit 0 in mb->recovery_bits for each frame
	pthread_t threads[16];
	pthread_mutex_t lock;
	pthread_cond_t task_ready;
	pthread_cond_t task_progress; // signals next_deblock_addr has been updated
	pthread_cond_t task_complete;
	uint16_t pending_tasks; // task fields are accessed concurrently from multiple threads, and reset by worker_loop when tasks complete
	uint16_t busy_tasks; // bitmask for tasks that are either pending or processed in a thread
	uint16_t ready_tasks;
	volatile union { uint64_t task_dependencies[16]; u64x2 task_dependencies_v[8]; }; // frames on which each task depends to start
	union { int8_t taskPics[16]; i8x16 taskPics_v; }; // values of currPic for each task
	Edge264Task tasks[16];
	Edge264Settings set;
	Edge264SeqParameterSet sps[2]; // [view]
	uint64_t base_views; // static positions of base (vs non-base) slots, lower 32 bits once a SSPS is received
	Edge264Frame out; // frame format, changed along with the fields below only by set_frame_format
	uint64_t log_base_us; // timestamp of decoder initialization
	const char *sei_indent; // indentation of SEI fields in logs
	const char *nal_text; // reason for the result of the current NAL, or NULL if obvious
	uint16_t log_pos; // next writing position in log_buf
	char log_buf[9417];
	
	// sequence scope (cleared by new_sequence from hH onward, so keep all scopes below)
	int8_t hH; // last decoded timestamp hours, 0..23
	int8_t mM; // last decoded timestamp minutes, 0..59
	int8_t sS; // last decoded timestamp seconds, 0..59
	uint64_t to_get_frames; // bitfield for frames that have not been returned by get_frame yet
	uint64_t output_frames; // bitfield for frames that have been bumped for output and not returned yet
	uint64_t erroneous_frames; // bitfield for frames with concealed macroblocks or inferred from a frame_num gap
	int64_t last_output_poc; // POC of the last frame returned by get_frame, frames below it are dropped
	uint32_t FrameIds[64]; // unique identifiers for each frame, incremented in decoding order
	int32_t FrameNums[64]; // signed to be used along FieldOrderCnt in initial reference ordering
	int64_t FieldOrderCnt[64][2]; // [pic][top/bottom], upper half is poc_msb of the GOP to keep output in increasing order
	int32_t remaining_mbs[64] __attribute__((aligned(64))); // when 0 all mbs have been decoded yet not deblocked
	union { int32_t next_deblock_addr[64]; i32x4 next_deblock_addr_v[16]; }; // next CurrMbAddr value for which mbB will be deblocked, when INT_MAX the picture is complete
	
	// GOP scope
	int32_t PrevRefFrameNum[2]; // one per view
	int32_t prevPicOrderCnt[2]; // one per view, inherited from the other view when missing since POCs are equal (G.8.1)
	uint64_t prev_short_term_frames; // bitfield for indices of short-term/non-existing references before decoding current view
	uint64_t prev_long_term_frames; // bitfield for indices of long-term/non-existing references before decoding current view
	union { int8_t prev_LongTermFrameIdx[64]; i8x16 prev_LongTermFrameIdx_v[4]; }; // values before decoding current view
	
	// access unit scope
	int64_t frame_top_poc; // POC of the current frame, withheld by get_frame until the frame ends
	int64_t frame_bottom_poc;
	Edge264AccessUnit au;
} Edge264Decoder;



#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
	#error "Little-endian CPU required at the moment until requested and testable"
#endif
#define little_endian32(x) (x)
#define little_endian64(x) (x)
#define big_endian32 __builtin_bswap32
#define big_endian64 __builtin_bswap64

#if UINT_MAX != 4294967295U || ULLONG_MAX != 18446744073709551615U
	#error "edge264 currently expects 32-bit int and 64-bit long long"
#endif
#ifndef WORD_BIT
	#define WORD_BIT 32
#endif
#if SIZE_MAX == 4294967295U
	#define SIZE_BIT 32
	#define clz __builtin_clz
	#define ctz __builtin_ctz
#elif SIZE_MAX == 18446744073709551615U
	#define SIZE_BIT 64
	#define clz __builtin_clzll
	#define ctz __builtin_ctzll
#endif

#ifndef noinline
	#define noinline __attribute__((noinline))
#endif
#if defined(__clang__)
	#define always_inline __attribute__((always_inline))
	#define cold __attribute__((cold))
#elif defined(__GNUC__)
	#define always_inline inline __attribute__((always_inline))
	#define cold __attribute__((cold))
#elif defined(_MSC_VER)
	#define always_inline __forceinline
	#define cold
#else
	#ifndef always_inline
		#define always_inline inline
	#endif
	#ifndef cold
		#define cold
	#endif
#endif
static always_inline int mins(int a, int b) { return (a < b) ? a : b; }
static always_inline int maxs(int a, int b) { return (a > b) ? a : b; }
static always_inline int64_t minll(int64_t a, int64_t b) { return (a < b) ? a : b; }
static always_inline int64_t maxll(int64_t a, int64_t b) { return (a > b) ? a : b; }
static always_inline unsigned minu(unsigned a, unsigned b) { return (a < b) ? a : b; }
static always_inline unsigned maxu(unsigned a, unsigned b) { return (a > b) ? a : b; }
static always_inline intptr_t maxt(intptr_t a, intptr_t b) {return a > b ? a : b;}
// compatible with any of the pointers wrapping around
static always_inline void *minp(const void *a, const void *b) { return (void *)(a < b ? a : b); }
static always_inline int clip3(int a, int b, int c) { return mins(maxs(c, a), b); }
#ifndef __builtin_clzg // works as long as __builtin_clzg is a macro
	static always_inline int __builtin_clzg(unsigned a, int b) { return a ? __builtin_clz(a) : b; }
#endif
#ifndef __builtin_ctzg
	static always_inline int __builtin_ctzg(unsigned a, int b) { return a ? __builtin_ctz(a) : b; }
#endif



/**
 * CRC-32C hashing of complete frames. Initialize with anything except 0
 */
#if defined(__ARM_FEATURE_CRC32)
	#include <arm_acle.h>
	#define crc32c_u32 __crc32cw
#elif defined(__SSE4_2__)
	#include <nmmintrin.h>
	#define crc32c_u32 _mm_crc32_u32
#else
	static inline uint32_t crc32c_u32(uint32_t crc, uint32_t word) {
		crc ^= word;
		for (int k = 0; k < 32; k++)
			crc = (crc >> 1) ^ (0x82f63b78 & -(crc & 1));
		return crc;
	}
#endif
static inline uint32_t crc32c(uint32_t crc, const uint32_t *buf, size_t n) {
	for (size_t i = 0; i < n; i++)
		crc = crc32c_u32(crc, buf[i]);
	return crc;
}

static inline uint32_t hash_frame(uint32_t crc, const Edge264Frame *frame) {
	_Static_assert(offsetof(Edge264Frame, return_arg) - offsetof(Edge264Frame, bit_depth_Y) == 32, "fields must fill 8 words");
	Edge264Frame f;
	memcpy(&f, frame, sizeof(f));
	memset(&f.stride_Y, 0, offsetof(Edge264Frame, FrameId) - offsetof(Edge264Frame, stride_Y));
	crc = crc32c(crc, (const uint32_t *)&f.bit_depth_Y, 8);

	for (int view = 0; view < 2; view++) {
		const uint8_t * const *planes = view ? f.samples_mvc : f.samples;
		if (planes[0] == NULL)
			continue;
		for (int iYCbCr = 0; iYCbCr < 3; iYCbCr++) {
			int row = iYCbCr == 0 ? f.width_Y << (f.bit_depth_Y > 8) : f.width_C << (f.bit_depth_C > 8);
			int height = iYCbCr == 0 ? f.height_Y : f.height_C;
			int stride = iYCbCr == 0 ? frame->stride_Y : frame->stride_C;
			for (int y = 0; y < height; y++) {
				const uint8_t *p = planes[iYCbCr] + y * stride;
				// alignment is stable across systems since samples buffer is 16-byte aligned
				int lead = mins(-(uintptr_t)p & 3, row);
				int trail = (row - lead) & 3;
				const uint8_t *aligned = p + lead;
				int words = (row - lead) >> 2;
				uint32_t word = 0;
				if (lead > 0) {
					memcpy(&word, p, lead);
					crc = crc32c_u32(crc, word);
				}
				crc = crc32c(crc, (const uint32_t *)aligned, words);
				if (trail > 0) {
					word = 0;
					memcpy(&word, aligned + words * 4, trail);
					crc = crc32c_u32(crc, word);
				}
			}
		}
	}
	return crc;
}



/**
 * Constants that are common to several files
 */
static const i8x16 scan_4x4[2] = {
	{0, 4, 1, 2, 5, 8, 12, 9, 6, 3, 7, 10, 13, 14, 11, 15},
	{0, 1, 4, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15},
};
static const i8x16 scan_8x8_cavlc[2][4] = {{
	{ 0,  9, 10, 18, 33,  5, 27, 56, 28, 15, 43, 51, 23, 52, 46, 61},
	{ 8, 16,  3, 25, 26,  6, 34, 49, 21, 22, 50, 44, 31, 59, 39, 62},
	{ 1, 24,  4, 32, 19, 13, 41, 42, 14, 29, 57, 37, 38, 60, 47, 55},
	{ 2, 17, 11, 40, 12, 20, 48, 35,  7, 36, 58, 30, 45, 53, 54, 63},
}, {
	{ 0,  9, 16,  7, 18, 19, 20, 27, 28, 35, 36, 43, 45, 56, 54, 60},
	{ 1,  3, 11, 12, 13, 25, 21, 33, 29, 41, 37, 49, 46, 57, 55, 61},
	{ 2,  4,  5, 17, 14, 32, 22, 40, 30, 48, 38, 50, 47, 52, 58, 62},
	{ 8, 10,  6, 24, 15, 26, 23, 34, 31, 42, 39, 44, 51, 53, 59, 63},
}};
static const i8x16 scan_8x8_cabac[2][4] = {{
	{ 0,  8,  1,  2,  9, 16, 24, 17, 10,  3,  4, 11, 18, 25, 32, 40},
	{33, 26, 19, 12,  5,  6, 13, 20, 27, 34, 41, 48, 56, 49, 42, 35},
	{28, 21, 14,  7, 15, 22, 29, 36, 43, 50, 57, 58, 51, 44, 37, 30},
	{23, 31, 38, 45, 52, 59, 60, 53, 46, 39, 47, 54, 61, 62, 55, 63},
}, {
	{ 0,  1,  2,  8,  9,  3,  4, 10, 16, 11,  5,  6,  7, 12, 17, 24},
	{18, 13, 14, 15, 19, 25, 32, 26, 20, 21, 22, 23, 27, 33, 40, 34},
	{28, 29, 30, 31, 35, 41, 48, 42, 36, 37, 38, 39, 43, 49, 50, 44},
	{45, 46, 47, 51, 56, 57, 52, 53, 54, 55, 58, 59, 60, 61, 62, 63},
}};
static const i8x16 scan_chroma[2] = {
	{0, 1, 2, 3, 4, 5, 6, 7},
	{0, 2, 1, 4, 6, 3, 5, 7, 8, 10, 9, 12, 14, 11, 13, 15}
};

static const int8_t inc8x8[12] = {0, 5, 4, 2, 8, 13, 12, 10, 16, 21, 20, 18};
static const int8_t bit8x8[12] = {5, 3, 2, 7, 13, 11, 10, 15, 21, 19, 18, 23};

static const int8_t x444[16] = {0, 4, 0, 4, 8, 12, 8, 12, 0, 4, 0, 4, 8, 12, 8, 12};
static const int8_t y444[16] = {0, 0, 4, 4, 0, 0, 4, 4, 8, 8, 12, 12, 8, 8, 12, 12};
static const int8_t x420[8] = {0, 4, 0, 4, 0, 4, 0, 4};
static const int8_t y420[8] = {0, 0, 4, 4, 0, 0, 4, 4};

static const i8x16 sig_inc_8x8[2][4] = {{
	{ 0,  1,  2,  3,  4,  5,  5,  4,  4,  3,  3,  4,  4,  4,  5,  5},
	{ 4,  4,  4,  4,  3,  3,  6,  7,  7,  7,  8,  9, 10,  9,  8,  7},
	{ 7,  6, 11, 12, 13, 11,  6,  7,  8,  9, 14, 10,  9,  8,  6, 11},
	{12, 13, 11,  6,  9, 14, 10,  9, 11, 12, 13, 11, 14, 10, 12,  0},
	}, {
	{ 0,  1,  1,  2,  2,  3,  3,  4,  5,  6,  7,  7,  7,  8,  4,  5},
	{ 6,  9, 10, 10,  8, 11, 12, 11,  9,  9, 10, 10,  8, 11, 12, 11},
	{ 9,  9, 10, 10,  8, 11, 12, 11,  9,  9, 10, 10,  8, 13, 13,  9},
	{ 9, 10, 10,  8, 13, 13,  9,  9, 10, 10, 14, 14, 14, 14, 14,  0},
}};
static const i8x8 sig_inc_chromaDC_422 = {0, 0, 1, 1, 2, 2, 2};
static const i8x16 last_inc_8x8[4] = {
	{0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1},
	{2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2},
	{3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4},
	{5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 8},
};

// really big, defined in edge264.c
extern const int8_t edge264_cabac_context_init[4][1024][2] __attribute__((aligned(16)));



/**
 * Each intraNxN mode is converted to one of these modes right before decoding
 * to select the proper internal routine.
 */
enum Intra4x4Modes {
	I4x4_V_8,
	I4x4_H_8,
	I4x4_DC_8,
	I4x4_DC_A_8,
	I4x4_DC_B_8,
	I4x4_DC_AB_8,
	I4x4_DDL_8,
	I4x4_DDL_C_8,
	I4x4_DDR_8,
	I4x4_VR_8,
	I4x4_HD_8,
	I4x4_VL_8,
	I4x4_VL_C_8,
	I4x4_HU_8,
};

enum Intra8x8Modes {
	I8x8_V_8,
	I8x8_V_C_8,
	I8x8_V_D_8,
	I8x8_V_CD_8,
	I8x8_H_8,
	I8x8_H_D_8,
	I8x8_DC_8,
	I8x8_DC_A_8,
	I8x8_DC_AC_8,
	I8x8_DC_AD_8,
	I8x8_DC_ACD_8,
	I8x8_DC_B_8,
	I8x8_DC_BD_8,
	I8x8_DC_C_8,
	I8x8_DC_D_8,
	I8x8_DC_CD_8,
	I8x8_DC_AB_8,
	I8x8_DDL_8,
	I8x8_DDL_C_8,
	I8x8_DDL_D_8,
	I8x8_DDL_CD_8,
	I8x8_DDR_8,
	I8x8_DDR_C_8,
	I8x8_VR_8,
	I8x8_VR_C_8,
	I8x8_HD_8,
	I8x8_VL_8,
	I8x8_VL_C_8,
	I8x8_VL_D_8,
	I8x8_VL_CD_8,
	I8x8_HU_8,
	I8x8_HU_D_8,
};

enum Intra16x16Modes {
	I16x16_V_8,
	I16x16_H_8,
	I16x16_DC_8,
	I16x16_DC_A_8,
	I16x16_DC_B_8,
	I16x16_DC_AB_8,
	I16x16_P_8,
};

enum IntraChromaModes {
	IC8x8_DC_8,
	IC8x8_DC_A_8,
	IC8x8_DC_B_8,
	IC8x8_DC_AB_8,
	IC8x8_H_8,
	IC8x8_V_8,
	IC8x8_P_8,
};



/**
 * These macros account for the differences in offset addressing between
 * architectures, whether or not they can add and scale a stride to a pointer
 * in a single load.
 * Call DECL_SSTRIDE/DECL_DSTRIDE once to compute scaled source/destination
 * strides, then SADDR(p, n)/DADDR(p, n) will return p + stride * n
 */
#if SIMD == SSE || SIMD == NEON && !defined(__aarch64__)
	#define DECL_SSTRIDE(value) ssize_t _sstride1 = (value), _sstride3 = _sstride1 * 3, _nsstride1 = -_sstride1, _nsstride3 = _nsstride1 * 3
	#define DECL_DSTRIDE(value) ssize_t _dstride1 = (value), _dstride3 = _dstride1 * 3, _ndstride1 = -_dstride1, _ndstride3 = _ndstride1 * 3
	#define SADDR(p, n) ((p) + __builtin_choose_expr(n == -4, _nsstride1 * 4, __builtin_choose_expr(n == -3, _nsstride3, __builtin_choose_expr(n == -2, _nsstride1 * 2, __builtin_choose_expr(n == -1, _nsstride1, __builtin_choose_expr(n == 1, _sstride1, __builtin_choose_expr(n == 2, _sstride1 * 2, __builtin_choose_expr(n == 3, _sstride3, __builtin_choose_expr(n == 4, _sstride1 * 4, 0)))))))))
	#define DADDR(p, n) ((p) + __builtin_choose_expr(n == -4, _ndstride1 * 4, __builtin_choose_expr(n == -3, _ndstride3, __builtin_choose_expr(n == -2, _ndstride1 * 2, __builtin_choose_expr(n == -1, _ndstride1, __builtin_choose_expr(n == 1, _dstride1, __builtin_choose_expr(n == 2, _dstride1 * 2, __builtin_choose_expr(n == 3, _dstride3, __builtin_choose_expr(n == 4, _dstride1 * 4, 0)))))))))
#else
	#define DECL_SSTRIDE(value) ssize_t _sstride1 = (value), _sstride2 = _sstride1 * 2, _sstride3 = _sstride1 * 3, _sstride4 = _sstride1 * 4, _nsstride1 = -_sstride1, _nsstride2 = _nsstride1 * 2, _nsstride3 = _nsstride1 * 3, _nsstride4 = _nsstride1 * 4
	#define DECL_DSTRIDE(value) ssize_t _dstride1 = (value), _dstride2 = _dstride1 * 2, _dstride3 = _dstride1 * 3, _dstride4 = _dstride1 * 4, _ndstride1 = -_dstride1, _ndstride2 = _ndstride1 * 2, _ndstride3 = _ndstride1 * 3, _ndstride4 = _ndstride1 * 4
	#define SADDR(p, n) ((p) + __builtin_choose_expr(n == -4, _nsstride4, __builtin_choose_expr(n == -3, _nsstride3, __builtin_choose_expr(n == -2, _nsstride2, __builtin_choose_expr(n == -1, _nsstride1, __builtin_choose_expr(n == 1, _sstride1, __builtin_choose_expr(n == 2, _sstride2, __builtin_choose_expr(n == 3, _sstride3, __builtin_choose_expr(n == 4, _sstride4, 0)))))))))
	#define DADDR(p, n) ((p) + __builtin_choose_expr(n == -4, _ndstride4, __builtin_choose_expr(n == -3, _ndstride3, __builtin_choose_expr(n == -2, _ndstride2, __builtin_choose_expr(n == -1, _ndstride1, __builtin_choose_expr(n == 1, _dstride1, __builtin_choose_expr(n == 2, _dstride2, __builtin_choose_expr(n == 3, _dstride3, __builtin_choose_expr(n == 4, _dstride4, 0)))))))))
#endif



/**
 * Custom vector intrinsics provide a common denominator for multiple SIMD ISAs,
 * and make for more compact code. You may also find more specific functions at
 * the start of each file.
 * 
 * Common functions defined here are:
 * _ absN - elementwise absolute value
 * _ avgu8 - unsigned elementwise average
 * _ broadcastN - copy a N-bit element to all elements
 * _ combine64 - combine the low half of one vector with the high half of another
 * _ cvtloNuM - extend the low unsigned N-bit elements to M bits
 * _ cvtloNsM - extend the low signed N-bit elements to M bits
 * _ cvthiNuM - extend the high unsigned N-bit elements to M bits
 * _ cvthiNsM - extend the high signed N-bit elements to M bits
 * _ hadd16 - add pairs of any-signed (0..32767) 16-bit integers from two vectors into a single any-signed result
 * _ ifelse_mask - select each element from two vectors based on mask elements i a third vector
 * _ loadaN - load N low bits from an aligned pointer, zeroing the rest of the vector
 * _ loadaNxM - load M aligned pointers of N bits, such that NxM==128
 * _ loaduN - load N low bits from an unaligned pointer, zeroing the rest of the vector
 * _ loaduNxM - load M unaligned pointers of N bits, such that NxM==128
 * _ maddubx - multiply unsigned with any-signed (0..127) 8-bit elements then add pairs to 16-bit with any saturation
 * _ maddxbs - multiply any-signed (0..127) with signed 8-bit elements then add pairs to 16-bit with any saturation
 * _ minN - minimum of signed N-bit elements
 * _ maxN - maximum of signed N-bit elements
 * _ minu8 - minimum of unsigned 8-bit elements
 * _ maxu8 - maximum of unsigned 8-bit elements
 * _ movemask - extract all sign bits from 8-bit elements into a 16-bit unsigned value
 * _ packsN - saturate signed N-bit elements to half their size
 * _ packus16 - saturate signed 16-bit elements to unsigned 8-bit elements
 * _ setN - copy a N-bit integer to all elements
 * _ shld - concatenate two size_t values and shift them left to extract a single value
 * _ shl128 - shift positions up in byte increments without care for the values inserted
 * _ shr128 - shift positions down in byte increments without care for the values inserted
 * _ shlc128 - shift positions up in byte increments while inserting a copy of the lowest value
 * _ shrc128 - shift positions down in byte increments while inserting a copy of the highest value
 * _ shrd128 - concatenate two vectors and shift positions down then extract a single vector
 * _ shlv128 - shift positions up in byte increments by a variable amount while inserting zeros
 * _ shrv128 - shift positions down in byte increments by a variable amount while inserting zeros
 * _ shrz128 - shift positions down in byte increments while inserting zeros
 * _ shrlos16 - shift signed 16-bit values right then narrow to their low 8 bits, returned as uint64_t
 * _ shrrs16 - shift signed 16-bit values right with rounding
 * _ shrru16 - shift unsigned 16-bit values right with rounding
 * _ shrpus16 - shift signed 16-bit values right then pack to 8-bit unsigned values
 * _ shuffle - permute a vector given a vector of indices without care for out-of-bounds indices
 * _ shufflen - permute a vector given a vector of indices while inserting -1 at negative indices
 * _ shufflez - permute a vector given a vector of indices while inserting zeros at negative indices
 * _ shuffle2 - permute an array the size of two vectors without care for out-of-bounds indices
 * _ shuffle3 - permute an array the size of three vectors without care for out-of-bounds indices
 * _ shuffle4z - permute an array the size of four vectors while inserting zeros at negative indices
 * _ subsu8 - substract and saturate unsigned 8-bit elements
 * _ sum8 - sum 16 unsigned 8-bit elements together and return a low 16-bit value, the rest being undefined
 * _ trnlo32 - zip even elements from two vectors
 * _ trnhi32 - zip odd elements from two vectors
 * _ unziploN - deinterleave the even N-bit elements from two vectors
 * _ unziphiN - deinterleave the odd N-bit elements from two vectors
 * _ ziploN - interleave the low N-bit elements from two vectors
 * _ ziphiN - interleave the high N-bit elements from two vectors
 */
static const int8_t shz_mask[48] = {
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
	 0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15,
	-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
#define loada32(p) ((i32x4){*(int32_t *)(p)})
#define loada64(p) ((i64x2){*(int64_t *)(p)})
#define loada128(p) (*(i8x16*)(p))
#define loada32x4(p0, p1, p2, p3) (i32x4){*(int32_t *)(p0), *(int32_t *)(p1), *(int32_t *)(p2), *(int32_t *)(p3)}
#define loada64x2(p0, p1) (i64x2){*(int64_t *)(p0), *(int64_t *)(p1)}
#if SIMD == SSE
	#define adds16(a, b) (i16x8)_mm_adds_epi16(a, b)
	#define avgu8(a, b) (i8x16)_mm_avg_epu8(a, b)
	#define broadcast8(a, i) shuffle(a, _mm_set1_epi8(i))
	// FIXME broadcast pairs together based on most frequent patterns (ex. shufflelo(0, 0, 1, 1)) to help CSE
	#define broadcast16(a, i) (i16x8)__builtin_choose_expr((i) < 4, _mm_shuffle_epi32(_mm_shufflelo_epi16(a, _MM_SHUFFLE(0, 0, i, i)), _MM_SHUFFLE(0, 0, 0, 0)), _mm_shuffle_epi32(_mm_shufflehi_epi16(a, _MM_SHUFFLE(0, 0, i & 3, i & 3)), _MM_SHUFFLE(2, 2, 2, 2)))
	#define broadcast32(a, i) (i32x4)_mm_shuffle_epi32(a, _MM_SHUFFLE(i, i, i, i))
	#define broadcast64(a, i) (i64x2)_mm_shuffle_epi32(a, _MM_SHUFFLE(2 * i + 1, 2 * i, 2 * i + 1, 2 * i))
	#define combine64(a, b) (i64x2)_mm_shuffle_ps((__m128)(a), (__m128)(b), _MM_SHUFFLE(3, 2, 1, 0))
	#define cvthi8u16(a) (u16x8)_mm_unpackhi_epi8(a, (i8x16){})
	#define cvthi16u32(a) (u32x4)_mm_unpackhi_epi16(a, (i8x16){})
	#define loadu32(p) ((i32x4){*(int32_t *)(p)}) // GCC < 12 doesn't define _mm_loadu_si32
	#define loadu64(p) (i64x2)_mm_loadl_epi64((__m128i*)(p))
	#define loadu128(p) (i8x16)_mm_loadu_si128((__m128i*)(p))
	#define loadu32x4(p0, p1, p2, p3) (i32x4){*(int32_t *)(p0), *(int32_t *)(p1), *(int32_t *)(p2), *(int32_t *)(p3)}
	#define loadu64x2(p0, p1) (i64x2){*(int64_t *)(p0), *(int64_t *)(p1)}
	#define maxu8(a, b) (i8x16)_mm_max_epu8(a, b)
	#define minu8(a, b) (i8x16)_mm_min_epu8(a, b)
	#define max16(a, b) (i16x8)_mm_max_epi16(a, b)
	#define min16(a, b) (i16x8)_mm_min_epi16(a, b)
	#define movemask(a) _mm_movemask_epi8(a)
	#define packs16(a, b) (i8x16)_mm_packs_epi16(a, b)
	#define packs32(a, b) (i16x8)_mm_packs_epi32(a, b)
	#define packus16(a, b) (i8x16)_mm_packus_epi16(a, b)
	#define set8(i) (i8x16)_mm_set1_epi8(i)
	#define set16(i) (i16x8)_mm_set1_epi16(i)
	#define set32(i) (i32x4)_mm_set1_epi32(i)
	#define set64(i) (i64x2)_mm_set1_epi64x(i)
	#define shl128(a, i) (i8x16)_mm_slli_si128(a, i)
	#define shr128(a, i) (i8x16)_mm_srli_si128(a, i)
	#define shrz128(a, i) (i8x16)_mm_srli_si128(a, i)
	#define shrrs16(a, i) (((i16x8)(a) + (1 << ((i) - 1))) >> (i))
	#define shrru16(a, i) (u16x8)_mm_avg_epu16((u16x8)(a) >> ((i) - 1), (i16x8){})
	#define shrpus16(a, b, i) (u8x16)_mm_packus_epi16((i16x8)(a) >> (i), (i16x8)(b) >> (i))
	#define shrrpu16(a, b, i) (u8x16)_mm_packus_epi16(_mm_avg_epu16((u16x8)(a) >> ((i) - 1), (i8x16){}), _mm_avg_epu16((u16x8)(b) >> ((i) - 1), (i8x16){}))
	#define subsu8(a, b) (u8x16)_mm_subs_epu8(a, b)
	#define trnlo32(a, b) (i32x4)_mm_shuffle_epi32((__m128i)_mm_shuffle_ps((__m128)(a), (__m128)(b), _MM_SHUFFLE(2, 0, 2, 0)), _MM_SHUFFLE(3, 1, 2, 0))
	#define trnhi32(a, b) (i32x4)_mm_shuffle_epi32((__m128i)_mm_shuffle_ps((__m128)(a), (__m128)(b), _MM_SHUFFLE(3, 1, 3, 1)), _MM_SHUFFLE(3, 1, 2, 0))
	#define unziplo32(a, b) (i32x4)_mm_shuffle_ps((__m128)(a), (__m128)(b), _MM_SHUFFLE(2, 0, 2, 0))
	#define unziphi32(a, b) (i32x4)_mm_shuffle_ps((__m128)(a), (__m128)(b), _MM_SHUFFLE(3, 1, 3, 1))
	#define ziplo8(a, b) (i8x16)_mm_unpacklo_epi8(a, b)
	#define ziplo16(a, b) (i16x8)_mm_unpacklo_epi16(a, b)
	#define ziplo32(a, b) (i32x4)_mm_unpacklo_epi32(a, b)
	#define ziplo64(a, b) (i64x2)_mm_unpacklo_epi64(a, b)
	#define ziphi8(a, b) (i8x16)_mm_unpackhi_epi8(a, b)
	#define ziphi16(a, b) (i16x8)_mm_unpackhi_epi16(a, b)
	#define ziphi32(a, b) (i32x4)_mm_unpackhi_epi32(a, b)
	#define ziphi64(a, b) (i64x2)_mm_unpackhi_epi64(a, b)
	static always_inline i16x8 cvthi8s16(i8x16 a) {return (i16x8)ziphi8(a, a) >> 8;}
	static always_inline i32x4 cvthi16s32(i16x8 a) {return (i32x4)ziphi16(a, a) >> 16;}
	#ifndef __wasm_simd128__
		static always_inline size_t shld(size_t l, size_t h, size_t i) {asm("shld %%cl, %1, %0" : "+rm" (h) : "r" (l), "c" (i)); return h;}
	#else
		static always_inline size_t shld(size_t l, size_t h, int i) {return h << i | l >> 1 >> (~i & (SIZE_BIT - 1));}
	#endif
	static always_inline u16x8 sum8(u8x16 a) {u16x8 v = _mm_sad_epu8(a, (i8x16){}); return v + (u16x8)_mm_srli_si128(v, 8);}
	#define maddxbs maddubs
	#define maddubx (u16x8)maddubs
	#ifdef __SSE4_1__
		#define cvtlo8u16(a) (i16x8)_mm_cvtepu8_epi16(a)
		#define cvtlo8s16(a) (i16x8)_mm_cvtepi8_epi16(a)
		#define cvtlo16u32(a) (i32x4)_mm_cvtepu16_epi32(a)
		#define cvtlo16s32(a) (i32x4)_mm_cvtepi16_epi32(a)
		#define ifelse_mask(v, t, f) (i8x16)_mm_blendv_epi8(f, t, v)
		#define ifelse_msb(v, t, f) (i8x16)_mm_blendv_epi8(f, t, v)
		#define min8(a, b) (i8x16)_mm_min_epi8(a, b)
		#define max8(a, b) (i8x16)_mm_max_epi8(a, b)
	#else
		#define cvtlo8u16(a) (i16x8)_mm_unpacklo_epi8(a, (i8x16){})
		#define cvtlo16u32(a) (i32x4)_mm_unpacklo_epi16(a, (i16x8){})
		static always_inline i16x8 cvtlo8s16(i8x16 a) {return (i16x8)_mm_unpacklo_epi8(a, a) >> 8;}
		static always_inline i32x4 cvtlo16s32(i16x8 a) {return (i32x4)_mm_unpacklo_epi16(a, a) >> 16;}
		static always_inline i8x16 ifelse_mask(i8x16 v, i8x16 t, i8x16 f) { return t & v | f & ~v; }
		static always_inline i8x16 ifelse_msb(i8x16 v, i8x16 t, i8x16 f) { i8x16 m = (v < 0); return t & m | f & ~m; }
		static always_inline i8x16 min8(i8x16 a, i8x16 b) { i8x16 v = b > a; return a & v | b & ~v; }
		static always_inline i8x16 max8(i8x16 a, i8x16 b) { i8x16 v = a > b; return a & v | b & ~v; }
	#endif
	#ifdef __SSSE3__
		static const int8_t shc_mask[48] = {
			 0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
			 0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 15,
			15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15};
		#define abs8(a) (u8x16)_mm_abs_epi8(a)
		#define abs16(a) (u16x8)_mm_abs_epi16(a)
		#define hadd16(a, b) (i16x8)_mm_hadd_epi16(a, b)
		#define maddubs(a, b) (i16x8)_mm_maddubs_epi16(a, b)
		#define shrd128(l, h, i) (i8x16)_mm_alignr_epi8(h, l, i)
		#define shlc128(a, i) (i8x16)_mm_shuffle_epi8(a, _mm_loadu_si128((__m128i*)(shc_mask + 16 - (i))))
		#define shrc128(a, i) (i8x16)_mm_shuffle_epi8(a, _mm_loadu_si128((__m128i*)(shc_mask + 16 + (i))))
		#define shlv128(a, i) (i8x16)_mm_shuffle_epi8(a, _mm_loadu_si128((__m128i*)(shz_mask + 16 - (i))))
		#define shrv128(a, i) (i8x16)_mm_shuffle_epi8(a, _mm_loadu_si128((__m128i*)(shz_mask + 16 + (i))))
		static always_inline i8x16 shuffle(i8x16 a, i8x16 m) { return (i8x16)_mm_shuffle_epi8(a, m); }
		static always_inline i8x16 shufflen(i8x16 a, i8x16 m) {return (i8x16)_mm_shuffle_epi8(a, m) | (0 > m);}
		static always_inline i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {return ifelse_mask(16 > m, _mm_shuffle_epi8(a, m), _mm_shuffle_epi8(b, m));}
		static always_inline i8x16 shuffle3(const i8x16 *p, i8x16 m) {return ifelse_mask(16 > m, _mm_shuffle_epi8(p[0], m), ifelse_mask(32 > m, _mm_shuffle_epi8(p[1], m), _mm_shuffle_epi8(p[2], m)));}
		static always_inline i8x16 shuffle4z(const i8x16 *p, i8x16 m) {return ifelse_mask(32 > m, ifelse_mask(16 > m, _mm_shuffle_epi8(p[0], m), _mm_shuffle_epi8(p[1], m)), ifelse_mask(48 > m, _mm_shuffle_epi8(p[2], m), _mm_shuffle_epi8(p[3], m)));}
		#define shufflez shuffle
	#else
		#define shrd128(l, h, i) ((i8x16)_mm_srli_si128(l, i) | (i8x16)_mm_slli_si128(h, 16 - (i)))
		#define shlc128(a, i) ({i8x16 _a = a; shrd128(_mm_shuffle_epi32(_mm_shufflelo_epi16(_mm_unpacklo_epi8(_a, _a), _MM_SHUFFLE(0, 0, 0, 0)), _MM_SHUFFLE(0, 0, 0, 0)), _a, 16 - (i));})
		#define shrc128(a, i) ({i8x16 _a = a; shrd128(_a, _mm_shuffle_epi32(_mm_shufflehi_epi16(_mm_unpackhi_epi8(_a, _a), _MM_SHUFFLE(3, 3, 3, 3)), _MM_SHUFFLE(3, 3, 3, 3)), i);})
		static always_inline u8x16 abs8(i8x16 a) { return _mm_min_epu8(-a, a); }
		static always_inline u16x8 abs16(i16x8 a) { return _mm_max_epi16(-a, a); }
		static inline i16x8 hadd16(i16x8 a, i16x8 b) { return _mm_packs_epi32((i32x4)((i16x8)((i32x4)a << 16) + a) >> 16, (i32x4)((i16x8)((i32x4)b << 16) + b) >> 16); }
		static inline i16x8 maddubs(u8x16 a, i8x16 b) { return _mm_adds_epi16(((u16x8)a << 8 >> 8) * ((i16x8)b << 8 >> 8), ((u16x8)a >> 8) * ((i16x8)b >> 8)); }
		// for SSE2 shlv/shrv we rely on defined behaviour for out-of-bounds shifts
		static inline i8x16 shlv128(i8x16 a, int i) {i *= 8; u64x2 lo = _mm_slli_si128(a, 8); return _mm_sll_epi64(a, (i32x4){i}) | _mm_srl_epi64(lo, (i32x4){64 - i}) | _mm_sll_epi64(lo, (i32x4){i - 64});}
		static inline i8x16 shrv128(i8x16 a, int i) {i *= 8; u64x2 hi = _mm_srli_si128(a, 8); return _mm_srl_epi64(a, (i32x4){i}) | _mm_sll_epi64(hi, (i32x4){64 - i}) | _mm_srl_epi64(hi, (i32x4){i - 64});}
		// no way to make clang use __builtin_shufflevector, and GCC performs worse with __builtin_shuffle :(
		static i8x16 shuffle(i8x16 a, i8x16 m) { m &= 15; return (i8x16){a[m[0]], a[m[1]], a[m[2]], a[m[3]], a[m[4]], a[m[5]], a[m[6]], a[m[7]], a[m[8]], a[m[9]], a[m[10]], a[m[11]], a[m[12]], a[m[13]], a[m[14]], a[m[15]]}; }
		static i8x16 shufflen(i8x16 a, i8x16 m) {return shuffle(a, m) | (0 > m);}
		static i8x16 shufflez(i8x16 a, i8x16 m) {return shuffle(a, m) & ~(0 > m);}
		static i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {m &= 31; union {int8_t q[32]; i8x16 v[2];} p = {.v = {a, b}}; return (i8x16){p.q[m[0]], p.q[m[1]], p.q[m[2]], p.q[m[3]], p.q[m[4]], p.q[m[5]], p.q[m[6]], p.q[m[7]], p.q[m[8]], p.q[m[9]], p.q[m[10]], p.q[m[11]], p.q[m[12]], p.q[m[13]], p.q[m[14]], p.q[m[15]]};}
		static i8x16 shuffle3(const i8x16 *p, i8x16 m) {union { int8_t q[16]; i8x16 v; } _m = {.v = _mm_min_epu8(m, _mm_set1_epi8(47))}; for (int i = 0; i < 16; i++) _m.q[i] = ((int8_t *)p)[_m.q[i]]; return _m.v;}
		static i8x16 shuffle4z(const i8x16 *p, i8x16 m) {union { int8_t q[16]; i8x16 v; } _m = {.v = m & 63}; for (int i = 0; i < 16; i++) _m.q[i] = ((int8_t *)p)[_m.q[i]]; return _m.v & ~(m < 0);}
	#endif
#elif SIMD == NEON
	#define abs8(a) (u8x16)vabsq_s8(a)
	#define abs16(a) (u16x8)vabsq_s16(a)
	#define avgu8(a, b) (u8x16)vrhaddq_u8(a, b)
	#define combine64(a, b) (i64x2)vcombine_s8(vget_low_s8(a), vget_high_s8(b))
	#define cvtlo8u16(a) (u16x8)vmovl_u8(vget_low_u8(a))
	#define cvtlo8s16(a) (i16x8)vmovl_s8(vget_low_s8(a))
	#define cvtlo16u32(a) (u32x4)vmovl_u16(vget_low_u16(a))
	#define cvtlo16s32(a) (i32x4)vmovl_s16(vget_low_s16(a))
	#define ifelse_mask(v, t, f) (i8x16)vbslq_s8(v, t, f)
	#define ifelse_msb(v, t, f) (i8x16)vbslq_s8((i8x16)(v) >> 7, t, f)
	#define min8(a, b) (i8x16)vminq_s8(a, b)
	#define max8(a, b) (i8x16)vmaxq_s8(a, b)
	#define min16(a, b) (i16x8)vminq_s16(a, b)
	#define max16(a, b) (i16x8)vmaxq_s16(a, b)
	#define minu8(a, b) (u8x16)vminq_u8(a, b)
	#define maxu8(a, b) (u8x16)vmaxq_u8(a, b)
	#define set8(i) (i8x16)vdupq_n_s8(i)
	#define set16(i) (i16x8)vdupq_n_s16(i)
	#define set32(i) (i32x4)vdupq_n_s32(i)
	#define set64(i) (i64x2)vdupq_n_s64(i)
	#define shl128(a, i) (i8x16)({i8x16 _a = (a); vextq_s8(_a, _a, 16 - (i));})
	#define shr128(a, i) (i8x16)({i8x16 _a = (a); vextq_s8(_a, _a, i);})
	#define shlc128(a, i) (i8x16)({i8x16 _a = (a); vextq_s8(broadcast8(_a, 0), _a, 16 - (i));})
	#define shrc128(a, i) (i8x16)({i8x16 _a = (a); vextq_s8(_a, broadcast8(_a, 15), i);})
	#define shrd128(l, h, i) (i8x16)vextq_s8(l, h, i)
	#define shrlos16(a, i) (uint64_t)vshrn_n_s16(a, i)
	#define shrrs16(a, i) (i16x8)vrshrq_n_s16(a, i)
	#define shrru16(a, i) (i16x8)vrshrq_n_u16(a, i)
	#define shlv128(a, i) shufflez(a, loadu128(shz_mask + 16 - (i)))
	#define shrv128(a, i) shufflez(a, loadu128(shz_mask + 16 + (i)))
	#define shrz128(a, i) (i8x16)vextq_s8(a, (i8x16){}, i)
	#define subsu8(a, b) (u8x16)vqsubq_u8(a, b)
	static always_inline i32x4 loadu32(const void *p) {i32x4 a = {}; memcpy(&a, p, 4); return a;}
	static always_inline i64x2 loadu64(const void *p) {i64x2 a = {}; memcpy(&a, p, 8); return a;}
	static always_inline i8x16 loadu128(const void *p) {i8x16 a = {}; memcpy(&a, p, 16); return a;}
	static always_inline i32x4 loadu32x4(const void *p0, const void *p1, const void *p2, const void *p3) {i32x4 a; memcpy((int32_t*)&a, p0, 4); memcpy((int32_t*)&a + 1, p1, 4); memcpy((int32_t*)&a + 2, p2, 4); memcpy((int32_t*)&a + 3, p3, 4); return a;}
	static always_inline i64x2 loadu64x2(const void *p0, const void *p1) {i64x2 a; memcpy((int64_t*)&a, p0, 8); memcpy((int64_t*)&a + 1, p1, 8); return a;}
	static always_inline unsigned movemask(i8x16 a) {u8x16 b = vshrq_n_u8(a, 7), c = vsraq_n_u16(b, b, 7), d = vsraq_n_u32(c, c, 14), e = vsraq_n_u64(d, d, 28); return e[0] | e[8] << 8;}
	// FIXME look to optimize (int -> size_t, 63-i trick)
	static always_inline size_t shld(size_t l, size_t h, int i) {return h << i | l >> 1 >> (~i & (SIZE_BIT - 1));}
	#ifdef __aarch64__
		#define broadcast8(a, i) (i8x16)vdupq_laneq_s8(a, i)
		#define broadcast16(a, i) (i16x8)vdupq_laneq_s16(a, i)
		#define broadcast32(a, i) (i32x4)vdupq_laneq_s32(a, i)
		#define broadcast64(a, i) (i64x2)vdupq_laneq_s64(a, i)
		#define cvtaddhi8u16(a, b) (u16x8)vaddl_high_u8(a, b)
		#define cvthi8u16(a) (u16x8)vmovl_high_u8(a)
		#define cvthi8s16(a) (u16x8)vmovl_high_s8(a)
		#define cvthi16u32(a) (u32x4)vmovl_high_u16(a)
		#define cvthi16s32(a) (i32x4)vmovl_high_s16(a)
		#define hadd16(a, b) (i16x8)vpaddq_s16(a, b)
		#define packs16(a, b) (i16x8)vqmovn_high_s16(vqmovn_s16(a), b)
		#define packs32(a, b) (i16x8)vqmovn_high_s32(vqmovn_s32(a), b)
		#define packus16(a, b) (u8x16)vqmovun_high_s16(vqmovun_s16(a), b)
		#define shrrpu16(a, b, i) (u8x16)vqrshrn_high_n_u16(vqrshrn_n_u16(a, i), b, i)
		#define shrpus16(a, b, i) (u8x16)vqshrun_high_n_s16(vqshrun_n_s16(a, i), b, i)
		#define unziplo32(a, b) (i32x4)vuzp1q_s32(a, b)
		#define unziphi32(a, b) (i32x4)vuzp2q_s32(a, b)
		#define ziplo8(a, b) (i8x16)vzip1q_s8(a, b)
		#define ziphi8(a, b) (i8x16)vzip2q_s8(a, b)
		#define ziplo16(a, b) (i16x8)vzip1q_s16(a, b)
		#define ziphi16(a, b) (i16x8)vzip2q_s16(a, b)
		#define ziplo32(a, b) (i16x8)vzip1q_s32(a, b)
		#define ziphi32(a, b) (i16x8)vzip2q_s32(a, b)
		#define ziplo64(a, b) (i64x2)vzip1q_s64(a, b)
		#define ziphi64(a, b) (i64x2)vzip2q_s64(a, b)
		static always_inline u16x8 maddubx(u8x16 a, u8x16 b) {return vpaddq_s16(vmull_u8(vget_low_u8(a), vget_low_u8(b)), vmull_high_u8(a, b));}
		static always_inline i16x8 maddxbs(i8x16 a, i8x16 b) {return vpaddq_s16(vmull_s8(vget_low_s8(a), vget_low_s8(b)), vmull_high_s8(a, b));}
		// FIXME try again to macro it?
		static always_inline i8x16 shuffle(i8x16 a, i8x16 m) {return vqtbl1q_s8(a, m);}
		static always_inline i8x16 shufflen(i8x16 a, i8x16 m) {return vqtbx1q_s8(m, a, m);}
		static always_inline i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {return vqtbl2q_s8((int8x16x2_t){a, b}, m);}
		static always_inline i8x16 shuffle3(const i8x16 *p, i8x16 m) {return vqtbl3q_s8(*(int8x16x3_t *)p, m);}
		static always_inline i8x16 shuffle4z(const i8x16 *p, i8x16 m) {return vqtbl4q_s8(*(int8x16x4_t *)p, m);}
		static always_inline u16x8 sum8(u8x16 a) {u16x8 b; asm("uaddlv %h0, %1.16b" : "=w" (b) : "w" (a)); return b;}
		static always_inline i32x4 trnlo32(i32x4 a, i32x4 b) {return vtrn1q_s32(a, b);}
		static always_inline i32x4 trnhi32(i32x4 a, i32x4 b) {return vtrn2q_s32(a, b);}
	#else
		#define broadcast8(a, i) (i8x16)vdupq_lane_s8(__builtin_choose_expr((i) < 8, vget_low_s8(a), vget_high_s8(a)), (i) & 7)
		#define broadcast16(a, i) (i16x8)vdupq_lane_s16(__builtin_choose_expr((i) < 4, vget_low_s16(a), vget_high_s16(a)), (i) & 3)
		#define broadcast32(a, i) (i32x4)vdupq_lane_s32(__builtin_choose_expr((i) < 2, vget_low_s32(a), vget_high_s32(a)), (i) & 1)
		#define broadcast64(a, i) (i64x2)vdupq_lane_s64(__builtin_choose_expr((i) < 1, vget_low_s64(a), vget_high_s64(a)), 0)
		#define cvtaddhi8u16(a, b) vaddl_u8(vget_high_u8(a), vget_high_u8(b))
		#define cvthi8u16(a) (u16x8)vmovl_u8(vget_high_u8(a))
		#define cvthi8s16(a) (u16x8)vmovl_s8(vget_high_s8(a))
		#define cvthi16u32(a) (u32x4)vmovl_u16(vget_high_u16(a))
		#define cvthi16s32(a) (i32x4)vmovl_s16(vget_high_s16(a))
		#define packs16(a, b) (i16x8)vcombine_s8(vqmovn_s16(a), vqmovn_s16(b))
		#define packs32(a, b) (i16x8)vcombine_s16(vqmovn_s32(a), vqmovn_s32(b))
		#define packus16(a, b) (u8x16)vcombine_u8(vqmovun_s16(a), vqmovun_s16(b))
		#define shrrpu16(a, b, i) (u8x16)vcombine_u8(vqrshrn_n_u16(a, i), vqrshrn_n_u16(b, i))
		#define shrpus16(a, b, i) (u8x16)vcombine_u8(vqshrun_n_s16(a, i), vqshrun_n_s16(b, i))
		#define trnlo32(a, b) ((i32x4)vtrnq_s32(a, b).val[0])
		#define trnhi32(a, b) ((i32x4)vtrnq_s32(a, b).val[1])
		#define unziplo32(a, b) (i32x4)vuzpq_s32(a, b).val[0]
		#define unziphi32(a, b) (i32x4)vuzpq_s32(a, b).val[1]
		#define ziplo8(a, b) (i8x16)vzipq_s8(a, b).val[0]
		#define ziphi8(a, b) (i8x16)vzipq_s8(a, b).val[1]
		#define ziplo16(a, b) (i16x8)vzipq_s16(a, b).val[0]
		#define ziphi16(a, b) (i16x8)vzipq_s16(a, b).val[1]
		#define ziplo32(a, b) (i16x8)vzipq_s32(a, b).val[0]
		#define ziphi32(a, b) (i16x8)vzipq_s32(a, b).val[1]
		#define ziplo64(a, b) (i64x2)vcombine_s64(vget_low_s64(a), vget_low_s64(b))
		#define ziphi64(a, b) (i64x2)vcombine_s64(vget_high_s64(a), vget_high_s64(b))
		static always_inline i16x8 hadd16(i16x8 a, i16x8 b) {return vcombine_s16(vpadd_s16(vget_low_s16(a), vget_high_s16(a)), vpadd_s16(vget_low_s16(b), vget_high_s16(b)));}
		static always_inline u16x8 maddubx(u8x16 a, u8x16 b) {u16x8 c = vmull_u8(vget_low_u8(a), vget_low_u8(b)); u16x8 d = vmull_u8(vget_high_u8(a), vget_high_u8(b)); return vcombine_s16(vpadd_s16(vget_low_s16(c), vget_high_s16(c)), vpadd_s16(vget_low_s16(d), vget_high_s16(d)));}
		static always_inline i16x8 maddxbs(i8x16 a, i8x16 b) {i16x8 c = vmull_s8(vget_low_s8(a), vget_low_s8(b)); i16x8 d = vmull_s8(vget_high_s8(a), vget_high_s8(b)); return vcombine_s16(vpadd_s16(vget_low_s16(c), vget_high_s16(c)), vpadd_s16(vget_low_s16(d), vget_high_s16(d)));}
		static always_inline i8x16 shuffle(i8x16 a, i8x16 m) {int8x8x2_t b = {vget_low_s8(a), vget_high_s8(a)}; return vcombine_s8(vtbl2_s8(b, vget_low_s8(m)), vtbl2_s8(b, vget_high_s8(m)));}
		static always_inline i8x16 shufflen(i8x16 a, i8x16 m) {int8x8x2_t b = {vget_low_s8(a), vget_high_s8(a)}; return vcombine_s8(vtbx2_s8(vget_low_s8(m), b, vget_low_s8(m)), vtbx2_s8(vget_high_s8(m), b, vget_high_s8(m)));}
		static always_inline i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {int8x8x4_t p = {vget_low_s8(a), vget_high_s8(a), vget_low_s8(b), vget_high_s8(b)}; return vcombine_s8(vtbl4_s8(p, vget_low_s8(m)), vtbl4_s8(p, vget_high_s8(m)));}
		static inline i8x16 shuffle3(const i8x16 *p, i8x16 m) {i8x16 m16 = m - 16; int8x8x2_t a = *(int8x8x2_t *)p; int8x8x4_t b = *(int8x8x4_t *)(p + 1); return vcombine_s8(vtbx4_s8(vtbl2_s8(a, vget_low_s8(m)), b, vget_low_s8(m16)), vtbx4_s8(vtbl2_s8(a, vget_high_s8(m)), b, vget_high_s8(m16)));}
		static inline i8x16 shuffle4z(const i8x16 *p, i8x16 m) {i8x16 m32 = m - 32; int8x8x4_t a = *(int8x8x4_t *)p, b = *(int8x8x4_t *)(p + 2); return vcombine_s8(vtbx4_s8(vtbl4_s8(a, vget_low_s8(m)), b, vget_low_s8(m32)), vtbx4_s8(vtbl4_s8(a, vget_high_s8(m)), b, vget_high_s8(m32)));}
		static inline u16x8 sum8(u8x16 a) {u16x8 b = vpaddlq_u8(a); u16x4 c = vadd_u16(vget_low_u16(b), vget_high_u16(b)); u16x4 d = vsra_n_u32(c, c, 16); return vcombine_u16((u16x4)vsra_n_u64((uint64x1_t)d, (uint64x1_t)d, 32), (u16x4){});}
	#endif
	#define shufflez shuffle
#elif SIMD == WASM
	#define abs8(a) (u8x16)wasm_i8x16_abs(a)
	#define abs16(a) (u16x8)wasm_i16x8_abs(a)
	#define avgu8(a, b) (u8x16)wasm_u8x16_avgr(a, b)
	// using shufflevector instead of wasm_i8x16_shuffle lets clang eliminate (i8x16){}
	#define broadcast8(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i)
	#define broadcast16(a, i) __builtin_shufflevector((i16x8)(a), (i16x8){}, i, i, i, i, i, i, i, i)
	#define broadcast32(a, i) __builtin_shufflevector((i32x4)(a), (i32x4){}, i, i, i, i)
	#define broadcast64(a, i) __builtin_shufflevector((i64x2)(a), (i64x2){}, i, i)
	#define combine64(a, b) (i64x2)wasm_i64x2_shuffle(a, b, 0, 3)
	#define cvtlo8u16(a) (u16x8)wasm_u16x8_extend_low_u8x16(a)
	#define cvthi8u16(a) (u16x8)wasm_u16x8_extend_high_u8x16(a)
	#define cvtlo8s16(a) (i16x8)wasm_i16x8_extend_low_i8x16(a)
	#define cvthi8s16(a) (i16x8)wasm_i16x8_extend_high_i8x16(a)
	#define cvtlo16u32(a) (u32x4)wasm_u32x4_extend_low_u16x8(a)
	#define cvthi16u32(a) (u32x4)wasm_u32x4_extend_high_u16x8(a)
	#define cvtlo16s32(a) (i32x4)wasm_i32x4_extend_low_i16x8(a)
	#define cvthi16s32(a) (i32x4)wasm_i32x4_extend_high_i16x8(a)
	#define hadd16(a, b) (i16x8)wasm_i16x8_narrow_i32x4(wasm_i32x4_extadd_pairwise_i16x8(a), wasm_i32x4_extadd_pairwise_i16x8(b))
	#define loadu32(p) (i32x4)wasm_v128_load32_zero(p)
	#define loadu64(p) (i64x2)wasm_v128_load64_zero(p)
	#define loadu128(p) (i8x16)wasm_v128_load(p)
	#define loadu32x4(p0, p1, p2, p3) (i32x4)wasm_v128_load32_lane(p3, wasm_v128_load32_lane(p2, wasm_v128_load32_lane(p1, wasm_v128_load32_zero(p0), 1), 2), 3)
	#define loadu64x2(p0, p1) (i64x2)wasm_v128_load64_lane(p1, wasm_v128_load64_zero(p0), 1)
	#define min8(a, b) (i8x16)wasm_i8x16_min(a, b)
	#define max8(a, b) (i8x16)wasm_i8x16_max(a, b)
	#define min16(a, b) (i16x8)wasm_i16x8_min(a, b)
	#define max16(a, b) (i16x8)wasm_i16x8_max(a, b)
	#define minu8(a, b) (u8x16)wasm_u8x16_min(a, b)
	#define maxu8(a, b) (u8x16)wasm_u8x16_max(a, b)
	#define movemask(a) wasm_i8x16_bitmask(a)
	#define packs16(a, b) (i8x16)wasm_i8x16_narrow_i16x8(a, b)
	#define packs32(a, b) (i16x8)wasm_i16x8_narrow_i32x4(a, b)
	#define packus16(a, b) (i8x16)wasm_u8x16_narrow_i16x8(a, b)
	#define set8(i) (i8x16)wasm_i8x16_splat(i)
	#define set16(i) (i16x8)wasm_i16x8_splat(i)
	#define set32(i) (i32x4)wasm_i32x4_splat(i)
	#define set64(i) (i64x2)wasm_i64x2_splat(i)
	// if we use -1 here clang puts 0 which is much less efficient
	#define shl128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (0 - (i)) & 15, (1 - (i)) & 15, (2 - (i)) & 15, (3 - (i)) & 15, (4 - (i)) & 15, (5 - (i)) & 15, (6 - (i)) & 15, (7 - (i)) & 15, (8 - (i)) & 15, (9 - (i)) & 15, (10 - (i)) & 15, (11 - (i)) & 15, (12 - (i)) & 15, (13 - (i)) & 15, (14 - (i)) & 15, (15 - (i)) & 15)
	#define shr128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (0 + (i)) & 15, (1 + (i)) & 15, (2 + (i)) & 15, (3 + (i)) & 15, (4 + (i)) & 15, (5 + (i)) & 15, (6 + (i)) & 15, (7 + (i)) & 15, (8 + (i)) & 15, (9 + (i)) & 15, (10 + (i)) & 15, (11 + (i)) & 15, (12 + (i)) & 15, (13 + (i)) & 15, (14 + (i)) & 15, (15 + (i)) & 15)
	#define shlc128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 0 ? 0 : 0 - (i), (i) > 1 ? 0 : 1 - (i), (i) > 2 ? 0 : 2 - (i), (i) > 3 ? 0 : 3 - (i), (i) > 4 ? 0 : 4 - (i), (i) > 5 ? 0 : 5 - (i), (i) > 6 ? 0 : 6 - (i), (i) > 7 ? 0 : 7 - (i), (i) > 8 ? 0 : 8 - (i), (i) > 9 ? 0 : 9 - (i), (i) > 10 ? 0 : 10 - (i), (i) > 11 ? 0 : 11 - (i), (i) > 12 ? 0 : 12 - (i), (i) > 13 ? 0 : 13 - (i), (i) > 14 ? 0 : 14 - (i), (i) > 15 ? 0 : 15 - (i))
	#define shrc128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 15 ? 15 : (i) + 0, (i) > 14 ? 15 : (i) + 1, (i) > 13 ? 15 : (i) + 2, (i) > 12 ? 15 : (i) + 3, (i) > 11 ? 15 : (i) + 4, (i) > 10 ? 15 : (i) + 5, (i) > 9 ? 15 : (i) + 6, (i) > 8 ? 15 : (i) + 7, (i) > 7 ? 15 : (i) + 8, (i) > 6 ? 15 : (i) + 9, (i) > 5 ? 15 : (i) + 10, (i) > 4 ? 15 : (i) + 11, (i) > 3 ? 15 : (i) + 12, (i) > 2 ? 15 : (i) + 13, (i) > 1 ? 15 : (i) + 14, (i) > 0 ? 15 : (i) + 15)
	#define shrd128(l, h, i) (i8x16)wasm_i8x16_shuffle(l, h, 0 + (i), 1 + (i), 2 + (i), 3 + (i), 4 + (i), 5 + (i), 6 + (i), 7 + (i), 8 + (i), 9 + (i), 10 + (i), 11 + (i), 12 + (i), 13 + (i), 14 + (i), 15 + (i))
	#define shrlos16(a, i) (uint64_t)__builtin_convertvector((i16x8)(a) >> (i), i8x8)
	#define shrpus16(a, b, i) (u8x16)wasm_u8x16_narrow_i16x8((i16x8)(a) >> (i), (i16x8)(b) >> (i))
	#define shrrpu16(a, b, i) (u8x16)wasm_u8x16_narrow_i16x8(((u16x8)(a) + (1 << ((i) - 1))) >> (i), ((u16x8)(b) + (1 << ((i) - 1))) >> (i))
	#define shrrs16(a, i) (((i16x8)(a) + (1 << ((i) - 1))) >> (i))
	#define shrru16(a, i) (((u16x8)(a) + (1 << ((i) - 1))) >> (i))
	#define shlv128(a, i) (i8x16)wasm_i8x16_swizzle(a, loadu128(shz_mask + 16 - (i)))
	#define shrv128(a, i) (i8x16)wasm_i8x16_swizzle(a, loadu128(shz_mask + 16 + (i)))
	#define shrz128(a, i) (i8x16)wasm_i8x16_shuffle(a, (i8x16){}, 0 + (i), 1 + (i), 2 + (i), 3 + (i), 4 + (i), 5 + (i), 6 + (i), 7 + (i), 8 + (i), 9 + (i), 10 + (i), 11 + (i), 12 + (i), 13 + (i), 14 + (i), 15 + (i))
	#define subsu8(a, b) (u8x16)wasm_u8x16_sub_sat(a, b)
	#define trnlo32(a, b) (i32x4)wasm_i32x4_shuffle(a, b, 0, 4, 2, 6)
	#define trnhi32(a, b) (i32x4)wasm_i32x4_shuffle(a, b, 1, 5, 3, 7)
	#define unziplo32(a, b) (i32x4)wasm_i32x4_shuffle(a, b, 0, 2, 4, 6)
	#define unziphi32(a, b) (i32x4)wasm_i32x4_shuffle(a, b, 1, 3, 5, 7)
	#define ziplo8(a, b) (i8x16)wasm_i8x16_shuffle(a, b, 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23)
	#define ziphi8(a, b) (i8x16)wasm_i8x16_shuffle(a, b, 8, 24, 9, 25, 10, 26, 11, 27, 12, 28, 13, 29, 14, 30, 15, 31)
	#define ziplo16(a, b) (i16x8)wasm_i16x8_shuffle(a, b, 0, 8, 1, 9, 2, 10, 3, 11)
	#define ziphi16(a, b) (i16x8)wasm_i16x8_shuffle(a, b, 4, 12, 5, 13, 6, 14, 7, 15)
	#define ziplo32(a, b) (i16x8)wasm_i32x4_shuffle(a, b, 0, 4, 1, 5)
	#define ziphi32(a, b) (i16x8)wasm_i32x4_shuffle(a, b, 2, 6, 3, 7)
	#define ziplo64(a, b) (i64x2)wasm_i64x2_shuffle(a, b, 0, 2)
	#define ziphi64(a, b) (i64x2)wasm_i64x2_shuffle(a, b, 1, 3)
	// relaxed_dot missed an unsigned version! (using signed saturation here for better SSE2 support)
	static u16x8 maddubx(u8x16 a, u8x16 b) {return wasm_i16x8_narrow_i32x4(wasm_u32x4_extadd_pairwise_u16x8(wasm_u16x8_extmul_low_u8x16(a, b)), wasm_u32x4_extadd_pairwise_u16x8(wasm_u16x8_extmul_high_u8x16(a, b)));}
	static inline size_t shld(size_t l, size_t h, size_t i) {return h << i | l >> 1 >> (~i & (SIZE_BIT - 1));}
	#define shufflez shuffle
	#if defined(__clang__) && __clang_major__ >= 14
		#define sum8(a) ((u16x8){__builtin_reduce_add(__builtin_convertvector((u8x16)(a), u16x16))})
	#else
		static u16x8 sum8(u8x16 a) {u16x8 b = wasm_u32x4_extadd_pairwise_u16x8(wasm_u16x8_extadd_pairwise_u8x16(a)); u16x8 c = b + (u16x8)((u64x2)b >> 32); return c + (u16x8)shr128(c, 8);}
	#endif
	#ifdef __wasm_relaxed_simd__
		#define ifelse_mask(v, t, f) (i8x16)wasm_i8x16_relaxed_laneselect(t, f, v)
		#define ifelse_msb(v, t, f) (i8x16)wasm_i8x16_relaxed_laneselect(t, f, (i8x16)(v) >> 7)
		#define maddxbs(a, b) (i16x8)wasm_i16x8_relaxed_dot_i8x16_i7x16(b, a)
		static always_inline i8x16 shuffle(i8x16 a, i8x16 m) {return wasm_i8x16_relaxed_swizzle(a, m);}
		static i8x16 shufflen(i8x16 a, i8x16 m) {return wasm_i8x16_relaxed_swizzle(a, m) | (0 > m);}
		static i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {return wasm_i8x16_swizzle(a, m) | wasm_i8x16_relaxed_swizzle(b, m - 16);}
		static i8x16 shuffle3(const i8x16 *p, i8x16 m) {return wasm_i8x16_swizzle(p[0], m) | wasm_i8x16_swizzle(p[1], m - 16) | wasm_i8x16_relaxed_swizzle(p[2], m - 32);}
		static i8x16 shuffle4z(const i8x16 *p, i8x16 m) {return wasm_i8x16_swizzle(p[0], m) | wasm_i8x16_swizzle(p[1], m - 16) | wasm_i8x16_swizzle(p[2], m - 32) | wasm_i8x16_relaxed_swizzle(p[3], m - 48);}
	#else
		#define ifelse_mask(v, t, f) (i8x16)wasm_v128_bitselect(t, f, v)
		#define ifelse_msb(v, t, f) (i8x16)wasm_v128_bitselect(t, f, (i8x16)(v) >> 7)
		// maddubs original polyfill is awful for NEON -> favor the shortest WASM code
		static i16x8 maddxbs(i8x16 a, i8x16 b) {return wasm_i16x8_narrow_i32x4(wasm_i32x4_extadd_pairwise_i16x8(wasm_i16x8_extmul_low_i8x16(a, b)), wasm_i32x4_extadd_pairwise_i16x8(wasm_i16x8_extmul_high_i8x16(a, b)));}
		static always_inline i8x16 shuffle(i8x16 a, i8x16 m) {return wasm_i8x16_swizzle(a, m);}
		static i8x16 shufflen(i8x16 a, i8x16 m) {return wasm_i8x16_swizzle(a, m) | (0 > m);}
		static i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {return wasm_i8x16_swizzle(a, m) | wasm_i8x16_swizzle(b, m - 16);}
		static i8x16 shuffle3(const i8x16 *p, i8x16 m) {return wasm_i8x16_swizzle(p[0], m) | wasm_i8x16_swizzle(p[1], m - 16) | wasm_i8x16_swizzle(p[2], m - 32);}
		static i8x16 shuffle4z(const i8x16 *p, i8x16 m) {return wasm_i8x16_swizzle(p[0], m) | wasm_i8x16_swizzle(p[1], m - 16) | wasm_i8x16_swizzle(p[2], m - 32) | wasm_i8x16_swizzle(p[3], m - 48);}
	#endif
#elif SIMD == CLANG
	// prefer functions for non-trivial macros since they may compile on a non-SIMD CPU
	#define abs8(a) (u8x16)__builtin_elementwise_abs((i8x16)(a))
	#define abs16(a) (u16x8)__builtin_elementwise_abs((i16x8)(a))
	#define adds16(a, b) __builtin_elementwise_add_sat((i16x8)(a), (i16x8)(b))
	#define broadcast8(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i)
	#define broadcast16(a, i) __builtin_shufflevector((i16x8)(a), (i16x8){}, i, i, i, i, i, i, i, i)
	#define broadcast32(a, i) __builtin_shufflevector((i32x4)(a), (i32x4){}, i, i, i, i)
	#define broadcast64(a, i) __builtin_shufflevector((i64x2)(a), (i64x2){}, i, i)
	#define combine64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 0, 3)
	#define min8(a, b) __builtin_elementwise_min((i8x16)(a), (i8x16)(b))
	#define max8(a, b) __builtin_elementwise_max((i8x16)(a), (i8x16)(b))
	#define min16(a, b) __builtin_elementwise_min((i16x8)(a), (i16x8)(b))
	#define max16(a, b) __builtin_elementwise_max((i16x8)(a), (i16x8)(b))
	#define minu8(a, b) __builtin_elementwise_min((u8x16)(a), (u8x16)(b))
	#define maxu8(a, b) __builtin_elementwise_max((u8x16)(a), (u8x16)(b))
	#define shl128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 0 ? -1 : 0 - (i), (i) > 1 ? -1 : 1 - (i), (i) > 2 ? -1 : 2 - (i), (i) > 3 ? -1 : 3 - (i), (i) > 4 ? -1 : 4 - (i), (i) > 5 ? -1 : 5 - (i), (i) > 6 ? -1 : 6 - (i), (i) > 7 ? -1 : 7 - (i), (i) > 8 ? -1 : 8 - (i), (i) > 9 ? -1 : 9 - (i), (i) > 10 ? -1 : 10 - (i), (i) > 11 ? -1 : 11 - (i), (i) > 12 ? -1 : 12 - (i), (i) > 13 ? -1 : 13 - (i), (i) > 14 ? -1 : 14 - (i), (i) > 15 ? -1 : 15 - (i))
	#define shr128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 15 ? -1 : 0 + (i), (i) > 14 ? -1 : 1 + (i), (i) > 13 ? -1 : 2 + (i), (i) > 12 ? -1 : 3 + (i), (i) > 11 ? -1 : 4 + (i), (i) > 10 ? -1 : 5 + (i), (i) > 9 ? -1 : 6 + (i), (i) > 8 ? -1 : 7 + (i), (i) > 7 ? -1 : 8 + (i), (i) > 6 ? -1 : 9 + (i), (i) > 5 ? -1 : 10 + (i), (i) > 4 ? -1 : 11 + (i), (i) > 3 ? -1 : 12 + (i), (i) > 2 ? -1 : 13 + (i), (i) > 1 ? -1 : 14 + (i), (i) > 0 ? -1 : 15 + (i))
	#define shlc128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 0 ? 0 : 0 - (i), (i) > 1 ? 0 : 1 - (i), (i) > 2 ? 0 : 2 - (i), (i) > 3 ? 0 : 3 - (i), (i) > 4 ? 0 : 4 - (i), (i) > 5 ? 0 : 5 - (i), (i) > 6 ? 0 : 6 - (i), (i) > 7 ? 0 : 7 - (i), (i) > 8 ? 0 : 8 - (i), (i) > 9 ? 0 : 9 - (i), (i) > 10 ? 0 : 10 - (i), (i) > 11 ? 0 : 11 - (i), (i) > 12 ? 0 : 12 - (i), (i) > 13 ? 0 : 13 - (i), (i) > 14 ? 0 : 14 - (i), (i) > 15 ? 0 : 15 - (i))
	#define shrc128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, (i) > 15 ? 15 : (i) + 0, (i) > 14 ? 15 : (i) + 1, (i) > 13 ? 15 : (i) + 2, (i) > 12 ? 15 : (i) + 3, (i) > 11 ? 15 : (i) + 4, (i) > 10 ? 15 : (i) + 5, (i) > 9 ? 15 : (i) + 6, (i) > 8 ? 15 : (i) + 7, (i) > 7 ? 15 : (i) + 8, (i) > 6 ? 15 : (i) + 9, (i) > 5 ? 15 : (i) + 10, (i) > 4 ? 15 : (i) + 11, (i) > 3 ? 15 : (i) + 12, (i) > 2 ? 15 : (i) + 13, (i) > 1 ? 15 : (i) + 14, (i) > 0 ? 15 : (i) + 15)
	#define shrd128(l, h, i) __builtin_shufflevector((i8x16)(l), (i8x16)(h), 0 + (i), 1 + (i), 2 + (i), 3 + (i), 4 + (i), 5 + (i), 6 + (i), 7 + (i), 8 + (i), 9 + (i), 10 + (i), 11 + (i), 12 + (i), 13 + (i), 14 + (i), 15 + (i))
	#define shrlos16(a, i) (uint64_t)__builtin_convertvector((i16x8)(a) >> (i), i8x8)
	#define shrz128(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, 0 + (i), 1 + (i), 2 + (i), 3 + (i), 4 + (i), 5 + (i), 6 + (i), 7 + (i), 8 + (i), 9 + (i), 10 + (i), 11 + (i), 12 + (i), 13 + (i), 14 + (i), 15 + (i))
	#define subsu8(a, b) (u8x16)__builtin_elementwise_sub_sat((u8x16)(a), (u8x16)(b))
	#define sum8(a) ((u16x8){__builtin_reduce_add(__builtin_convertvector((u8x16)(a), u16x16))})
	#define trnlo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 4, 2, 6)
	#define trnhi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 1, 5, 3, 7)
	#define unziplo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 2, 4, 6)
	#define unziphi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 1, 3, 5, 7)
	#define ziplo8(a, b) __builtin_shufflevector((i8x16)(a), (i8x16)(b), 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23)
	#define ziphi8(a, b) __builtin_shufflevector((i8x16)(a), (i8x16)(b), 8, 24, 9, 25, 10, 26, 11, 27, 12, 28, 13, 29, 14, 30, 15, 31)
	#define ziplo16(a, b) __builtin_shufflevector((i16x8)(a), (i16x8)(b), 0, 8, 1, 9, 2, 10, 3, 11)
	#define ziphi16(a, b) __builtin_shufflevector((i16x8)(a), (i16x8)(b), 4, 12, 5, 13, 6, 14, 7, 15)
	#define ziplo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 4, 1, 5)
	#define ziphi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 2, 6, 3, 7)
	#define ziplo64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 0, 2)
	#define ziphi64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 1, 3)
	static inline i8x16 ifelse_mask(i8x16 v, i8x16 t, i8x16 f) {return t & v | f & ~v;}
	static inline i8x16 set8(int i) {return (i8x16){i, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i};}
	static inline i16x8 set16(int i) {return (i16x8){i, i, i, i, i, i, i, i};}
	static inline i32x4 set32(int i) {return (i32x4){i, i, i, i};}
	static inline i64x2 set64(int64_t i) {return (i64x2){i, i};}
	// clang lacks a non-const shuffle builtin, but can detect it here fortunately
	static inline i8x16 shuffle(i8x16 a, i8x16 m) {m &= 15; return (i8x16){a[m[0]], a[m[1]], a[m[2]], a[m[3]], a[m[4]], a[m[5]], a[m[6]], a[m[7]], a[m[8]], a[m[9]], a[m[10]], a[m[11]], a[m[12]], a[m[13]], a[m[14]], a[m[15]]}; }
	static inline i8x16 shufflen(i8x16 a, i8x16 m) {return shuffle(a, m) | (m < 0);}
	static inline i8x16 shufflez(i8x16 a, i8x16 m) {return shuffle(a, m) & ~(m < 0);}
	static u8x16 avgu8(u8x16 a, u8x16 b) {return (a >> 1) + (b >> 1) + ((a | b) & 1);}
	static u16x8 cvtlo8u16(u8x16 a) {return __builtin_convertvector((u8x8){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]}, u16x8);}
	static u16x8 cvthi8u16(u8x16 a) {return __builtin_convertvector((u8x8){a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]}, u16x8);}
	static i16x8 cvtlo8s16(i8x16 a) {return __builtin_convertvector((i8x8){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]}, i16x8);}
	static i16x8 cvthi8s16(i8x16 a) {return __builtin_convertvector((i8x8){a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]}, i16x8);}
	static u32x4 cvtlo16u32(u16x8 a) {return __builtin_convertvector((u16x4){a[0], a[1], a[2], a[3]}, u32x4);}
	static u32x4 cvthi16u32(u16x8 a) {return __builtin_convertvector((u16x4){a[4], a[5], a[6], a[7]}, u32x4);}
	static i32x4 cvtlo16s32(i16x8 a) {return __builtin_convertvector((i16x4){a[0], a[1], a[2], a[3]}, i32x4);}
	static i32x4 cvthi16s32(i16x8 a) {return __builtin_convertvector((i16x4){a[4], a[5], a[6], a[7]}, i32x4);}
	static i16x8 hadd16(i16x8 a, i16x8 b) {return (i16x8){a[0] + a[1], a[2] + a[3], a[4] + a[5], a[6] + a[7], b[0] + b[1], b[2] + b[3], b[4] + b[5], b[6] + b[7]};}
	static i8x16 ifelse_msb(i8x16 v, i8x16 t, i8x16 f) {i8x16 m = (v < 0); return t & m | f & ~m;}
	static i32x4 loadu32(const void *p) {i32x4 v = {}; memcpy(&v, p, 4); return v;}
	static i64x2 loadu64(const void *p) {i64x2 v = {}; memcpy(&v, p, 8); return v;}
	static i8x16 loadu128(const void *p) {i8x16 v = {}; memcpy(&v, p, 16); return v;}
	static i32x4 loadu32x4(const void *p0, const void *p1, const void *p2, const void *p3) {i32x4 v; memcpy((int32_t*)&v, p0, 4); memcpy((int32_t*)&v + 1, p1, 4); memcpy((int32_t*)&v + 2, p2, 4); memcpy((int32_t*)&v + 3, p3, 4); return v;}
	static i64x2 loadu64x2(const void *p0, const void *p1) {i64x2 v; memcpy((int64_t*)&v, p0, 8); memcpy((int64_t*)&v + 1, p1, 8); return v;}
	static i16x8 maddubs(u8x16 a, i8x16 b) {return __builtin_elementwise_add_sat((i16x8)((u16x8)a << 8 >> 8) * ((i16x8)b << 8 >> 8), (i16x8)((u16x8)a >> 8) * ((i16x8)b >> 8));}
	static int movemask(i8x16 a) {return __builtin_reduce_add((u16x16)__builtin_convertvector(a >> 7, i16x16) & (u16x16){1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 8192, 16384, 32768});}
	static i8x16 packs16(i16x8 a, i16x8 b) {i16x8 lo = set16(-128), hi = set16(127); a = __builtin_elementwise_min(__builtin_elementwise_max(a, lo), hi); b = __builtin_elementwise_min(__builtin_elementwise_max(b, lo), hi); return __builtin_convertvector((i16x16){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]}, i8x16);}
	static i16x8 packs32(i32x4 a, i32x4 b) {i32x4 lo = set32(-32768), hi = set32(32767); a = __builtin_elementwise_min(__builtin_elementwise_max(a, lo), hi); b = __builtin_elementwise_min(__builtin_elementwise_max(b, lo), hi); return __builtin_convertvector((i32x8){a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]}, i16x8);}
	static u8x16 packus16(i16x8 a, i16x8 b) {i16x8 lo = set16(0), hi = set16(255); a = __builtin_elementwise_min(__builtin_elementwise_max(a, lo), hi); b = __builtin_elementwise_min(__builtin_elementwise_max(b, lo), hi); return __builtin_convertvector((u16x16){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]}, u8x16);}
	static size_t shld(size_t l, size_t h, size_t i) {return h << i | l >> 1 >> (~i & (SIZE_BIT - 1));}
	static i8x16 shlv128(i8x16 a, int i) {return shufflez(a, loadu128(shz_mask + 16 - i));}
	static i8x16 shrv128(i8x16 a, int i) {return shufflez(a, loadu128(shz_mask + 16 + i));}
	static i16x8 shrrs16(i16x8 a, int i) {return (a + set16(1 << (i - 1))) >> i;}
	static u16x8 shrru16(u16x8 a, int i) {return (a + set16(1 << (i - 1))) >> i;}
	static u8x16 shrpus16(i16x8 a, i16x8 b, int i) {return packus16(a >> i, b >> i);}
	static u8x16 shrrpu16(u16x8 a, u16x8 b, int i) {u16x8 o = set16(1 << (i - 1)), hi = set16(255), c = __builtin_elementwise_min((a + o) >> i, hi), d = __builtin_elementwise_min((b + o) >> i, hi); return __builtin_convertvector((u16x16){c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7], d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]}, u8x16);}
	static i8x16 shuffle2(i8x16 a, i8x16 b, i8x16 m) {return ifelse_mask(m < 16, shuffle(a, m), shuffle(b, m - 16));}
	static i8x16 shuffle3(const i8x16 *p, i8x16 m) {return ifelse_mask(m > 15, ifelse_mask(m > 31, shuffle(p[2], m), shuffle(p[1], m)), shuffle(p[0], m));}
	static i8x16 shuffle4z(const i8x16 *p, i8x16 m) {return ifelse_mask(m > 31, ifelse_mask(m > 47, shuffle(p[3], m), shuffle(p[2], m)), ifelse_mask(m > 15, shuffle(p[1], m), shufflez(p[0], m)));}
	#define maddxbs maddubs
	#define maddubx (u16x8)maddubs
#elif SIMD == CBMC
	#define broadcast8(a, i) __builtin_shufflevector((i8x16)(a), (i8x16){}, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i)
	#define broadcast16(a, i) __builtin_shufflevector((i16x8)(a), (i16x8){}, i, i, i, i, i, i, i, i)
	#define broadcast32(a, i) __builtin_shufflevector((i32x4)(a), (i32x4){}, i, i, i, i)
	#define broadcast64(a, i) __builtin_shufflevector((i64x2)(a), (i64x2){}, i, i)
	#define combine64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 0, 3)
	#define trnlo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 4, 2, 6)
	#define trnhi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 1, 5, 3, 7)
	#define unziplo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 2, 4, 6)
	#define unziphi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 1, 3, 5, 7)
	#define ziplo8(a, b) __builtin_shufflevector((i8x16)(a), (i8x16)(b), 0, 16, 1, 17, 2, 18, 3, 19, 4, 20, 5, 21, 6, 22, 7, 23)
	#define ziphi8(a, b) __builtin_shufflevector((i8x16)(a), (i8x16)(b), 8, 24, 9, 25, 10, 26, 11, 27, 12, 28, 13, 29, 14, 30, 15, 31)
	#define ziplo16(a, b) __builtin_shufflevector((i16x8)(a), (i16x8)(b), 0, 8, 1, 9, 2, 10, 3, 11)
	#define ziphi16(a, b) __builtin_shufflevector((i16x8)(a), (i16x8)(b), 4, 12, 5, 13, 6, 14, 7, 15)
	#define ziplo32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 0, 4, 1, 5)
	#define ziphi32(a, b) __builtin_shufflevector((i32x4)(a), (i32x4)(b), 2, 6, 3, 7)
	#define ziplo64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 0, 2)
	#define ziphi64(a, b) __builtin_shufflevector((i64x2)(a), (i64x2)(b), 1, 3)
	static u8x16 abs8(i8x16 a) {u8x16 r; for (int k = 0; k < 16; k++) r[k] = abs(a[k]); return r;}
	static u16x8 abs16(i16x8 a) {u16x8 r; for (int k = 0; k < 8; k++) r[k] = abs(a[k]); return r;}
	static i16x8 adds16(i16x8 a, i16x8 b) {i16x8 r; for (int k = 0; k < 8; k++) r[k] = mins(maxs(a[k] + b[k], -32768), 32767); return r;}
	static u8x16 avgu8(u8x16 a, u8x16 b) {u8x16 r; for (int k = 0; k < 16; k++) r[k] = (a[k] + b[k] + 1) >> 1; return r;}
	static u16x8 cvtlo8u16(u8x16 a) {return __builtin_convertvector((u8x8){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]}, u16x8);}
	static u16x8 cvthi8u16(u8x16 a) {return __builtin_convertvector((u8x8){a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]}, u16x8);}
	static i16x8 cvtlo8s16(i8x16 a) {return __builtin_convertvector((i8x8){a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]}, i16x8);}
	static i16x8 cvthi8s16(i8x16 a) {return __builtin_convertvector((i8x8){a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]}, i16x8);}
	static u32x4 cvtlo16u32(u16x8 a) {return __builtin_convertvector((u16x4){a[0], a[1], a[2], a[3]}, u32x4);}
	static u32x4 cvthi16u32(u16x8 a) {return __builtin_convertvector((u16x4){a[4], a[5], a[6], a[7]}, u32x4);}
	static i32x4 cvtlo16s32(i16x8 a) {return __builtin_convertvector((i16x4){a[0], a[1], a[2], a[3]}, i32x4);}
	static i32x4 cvthi16s32(i16x8 a) {return __builtin_convertvector((i16x4){a[4], a[5], a[6], a[7]}, i32x4);}
	static i16x8 hadd16(i16x8 a, i16x8 b) {i16x8 r; for (int k = 0; k < 4; k++) {assert(a[k * 2] >= 0 && a[k * 2 + 1] >= 0 && b[k * 2] >= 0 && b[k * 2 + 1] >= 0); int s = a[k * 2] + a[k * 2 + 1], t = b[k * 2] + b[k * 2 + 1]; if (s <= 32767) r[k] = s; if (t <= 32767) r[k + 4] = t;} return r;}
	static i8x16 ifelse_mask(i8x16 v, i8x16 t, i8x16 f) {i8x16 r; for (int k = 0; k < 16; k++) {if (v[k] == -1) r[k] = t[k]; else if (v[k] == 0) r[k] = f[k];} return r;}
	static i8x16 ifelse_msb(i8x16 v, i8x16 t, i8x16 f) {i8x16 r; for (int k = 0; k < 16; k++) r[k] = v[k] < 0 ? t[k] : f[k]; return r;}
	static i32x4 loadu32(const void *p) {i32x4 v = {}; memcpy(&v, p, 4); return v;}
	static i64x2 loadu64(const void *p) {i64x2 v = {}; memcpy(&v, p, 8); return v;}
	static i8x16 loadu128(const void *p) {i8x16 v = {}; memcpy(&v, p, 16); return v;}
	static i32x4 loadu32x4(const void *p0, const void *p1, const void *p2, const void *p3) {i32x4 v; memcpy((int32_t*)&v, p0, 4); memcpy((int32_t*)&v + 1, p1, 4); memcpy((int32_t*)&v + 2, p2, 4); memcpy((int32_t*)&v + 3, p3, 4); return v;}
	static i64x2 loadu64x2(const void *p0, const void *p1) {i64x2 v; memcpy((int64_t*)&v, p0, 8); memcpy((int64_t*)&v + 1, p1, 8); return v;}
	static u16x8 maddubx(u8x16 a, u8x16 b) {u16x8 r; for (int k = 0; k < 8; k++) {assert(b[k * 2] < 128 && b[k * 2 + 1] < 128); int s = a[k * 2] * b[k * 2] + a[k * 2 + 1] * b[k * 2 + 1]; if (s <= 32767) r[k] = s;} return r;}
	static i16x8 maddxbs(u8x16 a, i8x16 b) {i16x8 r; for (int k = 0; k < 8; k++) {assert(a[k * 2] < 128 && a[k * 2 + 1] < 128); r[k] = a[k * 2] * b[k * 2] + a[k * 2 + 1] * b[k * 2 + 1];} return r;}
	static i8x16 min8(i8x16 a, i8x16 b) {i8x16 r; for (int k = 0; k < 16; k++) r[k] = a[k] < b[k] ? a[k] : b[k]; return r;}
	static i8x16 max8(i8x16 a, i8x16 b) {i8x16 r; for (int k = 0; k < 16; k++) r[k] = a[k] > b[k] ? a[k] : b[k]; return r;}
	static i16x8 min16(i16x8 a, i16x8 b) {i16x8 r; for (int k = 0; k < 8; k++) r[k] = a[k] < b[k] ? a[k] : b[k]; return r;}
	static i16x8 max16(i16x8 a, i16x8 b) {i16x8 r; for (int k = 0; k < 8; k++) r[k] = a[k] > b[k] ? a[k] : b[k]; return r;}
	static u8x16 minu8(u8x16 a, u8x16 b) {u8x16 r; for (int k = 0; k < 16; k++) r[k] = a[k] < b[k] ? a[k] : b[k]; return r;}
	static u8x16 maxu8(u8x16 a, u8x16 b) {u8x16 r; for (int k = 0; k < 16; k++) r[k] = a[k] > b[k] ? a[k] : b[k]; return r;}
	static unsigned movemask(i8x16 a) {unsigned r = 0; for (int k = 0; k < 16; k++) if (a[k] < 0) r |= 1u << k; return r;} // using __CPROVER_assume on m actually slows CBMC down
	static i8x16 packs16(i16x8 a, i16x8 b) {i8x16 r; for (int k = 0; k < 8; k++) { r[k] = mins(maxs(a[k], -128), 127); r[k + 8] = mins(maxs(b[k], -128), 127);} return r;}
	static i16x8 packs32(i32x4 a, i32x4 b) {i16x8 r; for (int k = 0; k < 4; k++) { r[k] = mins(maxs(a[k], -32768), 32767); r[k + 4] = mins(maxs(b[k], -32768), 32767);} return r;}
	static u8x16 packus16(i16x8 a, i16x8 b) {u8x16 r; for (int k = 0; k < 8; k++) { r[k] = mins(maxs(a[k], 0), 255); r[k + 8] = mins(maxs(b[k], 0), 255);} return r;}
	static i8x16 set8(int i) {return (i8x16){i, i, i, i, i, i, i, i, i, i, i, i, i, i, i, i};}
	static i16x8 set16(int i) {return (i16x8){i, i, i, i, i, i, i, i};}
	static i32x4 set32(int i) {return (i32x4){i, i, i, i};}
	static i64x2 set64(int64_t i) {return (i64x2){i, i};}
	static size_t shld(size_t l, size_t h, size_t i) {return h << i | l >> 1 >> (~i & (SIZE_BIT - 1));}
	static i8x16 shl128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = i; k < 16; k++) r[k] = a[k - i]; return r;}
	static i8x16 shr128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16 - i; k++) r[k] = a[k + i]; return r;}
	static i8x16 shlc128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = a[maxs(k - i, 0)]; return r;}
	static i8x16 shrc128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = a[mins(k + i, 15)]; return r;}
	static i8x16 shlv128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = (k >= i) ? a[k - i] : 0; return r;}
	static i8x16 shrv128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = (k + i < 16) ? a[k + i] : 0; return r;}
	static i8x16 shrd128(i8x16 l, i8x16 h, unsigned i) {assert(i <= 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = (i + k < 16) ? l[i + k] : h[i + k - 16]; return r;}
	static i8x16 shrz128(i8x16 a, unsigned i) {assert(i < 16); i8x16 r; for (int k = 0; k < 16; k++) r[k] = k + i < 16 ? a[k + i] : 0; return r;}
	static uint64_t shrlos16(i16x8 a, unsigned i) {assert(i < 16); return (uint64_t)__builtin_convertvector(a >> i, i8x8);}
	static i16x8 shrrs16(i16x8 a, unsigned i) {assert(i < 16); return (a + set16(1 << (i - 1))) >> i;}
	static u16x8 shrru16(u16x8 a, unsigned i) {assert(i < 16); u16x8 r; for (int k = 0; k < 8; k++) {unsigned s = a[k] + (1u << (i - 1)); if (s <= 65535) r[k] = s >> i;} return r;}
	static u8x16 shrpus16(i16x8 a, i16x8 b, unsigned i) {assert(i < 16); return packus16(a >> i, b >> i);}
	static u8x16 shrrpu16(u16x8 a, u16x8 b, unsigned i) {assert(i <= 8); u8x16 r; for (int k = 0; k < 8; k++) {unsigned s = a[k] + (1u << (i - 1)), t = b[k] + (1u << (i - 1)); if (s <= 65535) r[k] = minu(s >> i, 255); if (t <= 65535) r[k + 8] = minu(t >> i, 255);} return r;}
	static i8x16 shuffle(i8x16 a, u8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {if (m[k] < 16) r[k] = a[m[k]];} return r;}
	static i8x16 shufflen(i8x16 a, i8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {if (m[k] == -1) r[k] = -1; else if (m[k] >= 0 && m[k] < 16) r[k] = a[m[k]];} return r;}
	static i8x16 shufflez(i8x16 a, i8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {if (m[k] < 16) r[k] = m[k] < 0 ? 0 : a[m[k]];} return r;}
	static i8x16 shuffle2(i8x16 a, i8x16 b, u8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {if (m[k] < 32) r[k] = (m[k] < 16) ? a[m[k]] : b[m[k] - 16];} return r;}
	static i8x16 shuffle3(const i8x16 *p, u8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {if (m[k] < 48) r[k] = ((const int8_t *)p)[m[k]];} return r;}
	static i8x16 shuffle4z(const i8x16 *p, i8x16 m) {i8x16 r; for (int k = 0; k < 16; k++) {assert(m[k] < 64); r[k] = (m[k] < 0) ? 0 : ((const int8_t *)p)[m[k]];} return r;}
	static u8x16 subsu8(u8x16 a, u8x16 b) {u8x16 r; for (int k = 0; k < 16; k++) r[k] = maxs(a[k] - b[k], 0); return r;}
	static u16x8 sum8(u8x16 a) {u16x8 r; r[0] = a[0] + a[1] + a[2] + a[3] + a[4] + a[5] + a[6] + a[7] + a[8] + a[9] + a[10] + a[11] + a[12] + a[13] + a[14] + a[15]; return r;}
#endif



/**
 * Helper functions
 */
static always_inline i16x8 median16(i16x8 a, i16x8 b, i16x8 c) {
	return max16(min16(max16(a, b), c), min16(a, b));
}
static always_inline u8x16 pack_absMvd(i16x8 a) {
	i16x8 x = broadcast32(a, 0);
	return abs8(packs16(x, x));
}
static always_inline ptrdiff_t bytes_to_end(Edge264GetBits *gb) {
	return gb->cpb_off - ((SIZE_BIT * 2 + 6 - ctz(gb->lsb_cache)) >> 3);
}
#ifdef __BMI2__ // FIXME and not AMD pre-Zen3
	#include <immintrin.h>
	static always_inline int extract_neighbours(unsigned f) { return _pext_u32(f, 0x27); }
	static always_inline int mvd_flags2ref_idx(unsigned f) { return _pext_u32(f, 0x11111111); }
#else
	static always_inline int extract_neighbours(unsigned f) {
		return (f & 7) | (f >> 2 & 8);
	}
	static always_inline int mvd_flags2ref_idx(unsigned f) {
		int a = f & 0x11111111;
		int b = a | a >> 3;
		int c = b | b >> 6;
		return (c & 0xf) | (c >> 12 & 0xf0);
	}
#endif
static uint64_t refs_to_mask(Edge264Task *t) {
	uint64_t m = 0;
	for (int i = 0; i < 16; i++) {
		int pic0 = t->RefPicList[0][i], pic1 = t->RefPicList[1][i];
		m |= (uint64_t)(pic0 >= 0) << (pic0 & 63) | (uint64_t)(pic1 >= 0) << (pic1 & 63);
	}
	return m;
}
static always_inline uint64_t ready_frames(Edge264Decoder *dec) {
	i32x4 last = set32(INT_MAX);
	uint64_t m = 0;
	for (int i = 0; i < 4; i++) {
		const i32x4 *v = dec->next_deblock_addr_v + i * 4;
		m |= (uint64_t)movemask(packs16(packs32(v[0] == last, v[1] == last), packs32(v[2] == last, v[3] == last))) << i * 16;
	}
	return m;
}
static always_inline unsigned ready_tasks(Edge264Decoder *dec) {
	uint64_t not_ready = ~ready_frames(dec);
	unsigned ready = 0;
	for (unsigned p = dec->pending_tasks; p; p &= p - 1) {
		int i = __builtin_ctz(p);
		ready |= ((dec->task_dependencies[i] & not_ready) == 0) << i;
	}
	return ready;
}
static inline uint64_t dpb_frames(Edge264Decoder *dec, int view) {
	return (dec->au.next_short_term_frames | dec->au.next_long_term_frames | dec->to_get_frames & ~dec->output_frames) & (dec->base_views ^ -view);
}
static inline uint64_t unavail_frames(Edge264Decoder *dec) {
	return dec->prev_short_term_frames | dec->prev_long_term_frames | dec->to_get_frames | dec->output_frames | (uint64_t)(dec->au.spare_frame >= 0) << (dec->au.spare_frame & 63);
}
static inline uint64_t depended_frames(Edge264Decoder *dec) {
	u64x2 a = dec->task_dependencies_v[0] | dec->task_dependencies_v[1] | dec->task_dependencies_v[2] | dec->task_dependencies_v[3] |
	          dec->task_dependencies_v[4] | dec->task_dependencies_v[5] | dec->task_dependencies_v[6] | dec->task_dependencies_v[7];
	return a[0] | a[1];
}
// relative time with microsecond precision
static always_inline uint64_t get_relative_time_us() {
	#ifdef _WIN32
		LARGE_INTEGER ticks, frequency;
		QueryPerformanceFrequency(&frequency);
		QueryPerformanceCounter(&ticks);
		return ticks.QuadPart * 1000000 / frequency.QuadPart; // could be optimized with mul+shift but not critical
	#else
		struct timespec tp;
		clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &tp);
		return (uint64_t)tp.tv_sec * 1000000 + tp.tv_nsec / 1000;
	#endif
}



/**
 * Logging functions
 */
static int ret_to_idx(int ret) {
	u8x16 retcodes = {0, ENOBUFS, ENOTSUP, EBADMSG, EINVAL, ENODATA, ENOMEM, ENOMSG};
	return __builtin_ctz(movemask((u8x16)set8(ret) == retcodes) | 1 << 8);
}
static const char *ret_to_str(int ret) {
	static const char *retnames[] = {"0", "ENOBUFS", "ENOTSUP", "EBADMSG", "EINVAL", "ENODATA", "ENOMEM", "ENOMSG", "Unknown"};
	return retnames[ret_to_idx(ret)];
}
static noinline int print_header(Edge264Decoder *dec, int ret) {
	if (dec->set.log_verbosity >= 1 && ret != ENOBUFS) {
		if (dec->log_pos < sizeof(dec->log_buf))
			dec->log_pos += snprintf(dec->log_buf + dec->log_pos, sizeof(dec->log_buf) - dec->log_pos,
				dec->nal_text ? "%snal_result: {code: %s, text: %s}\n" : "%snal_result: {code: %s}\n",
				dec->log_pos ? "  " : "- ", ret_to_str(ret), dec->nal_text);
		dec->set.log_cb(dec->set.log_ctx, dec->log_buf);
	}
	return ret;
}
#if VARIANT == LOGS
	#define log_dec(dec, ...) {\
		if (dec->log_pos < sizeof(dec->log_buf))\
			dec->log_pos += snprintf(dec->log_buf + dec->log_pos, sizeof(dec->log_buf) - dec->log_pos, __VA_ARGS__);}
	static noinline int print_sei(Edge264Decoder *dec, int ret) {
		log_dec(dec, "%ssei_result: %s\n", dec->sei_indent, ret_to_str(ret));
		dec->set.log_cb(dec->set.log_ctx, dec->log_buf);
		return ret;
	}
	#define log_mb(ctx, ...) {\
		if (ctx->log_pos < sizeof(ctx->log_buf))\
			ctx->log_pos += snprintf(ctx->log_buf + ctx->log_pos, sizeof(ctx->log_buf) - ctx->log_pos, __VA_ARGS__);}
	static inline int print_mb(Edge264Context *ctx) {
		ctx->log_cb(ctx->log_ctx, ctx->log_buf);
		return 0;
	}
#else
	#define log_dec(...)
	#define log_mb(...)
	#define print_mb(ctx) (0)
#endif
static always_inline const char *unsup_if(int cond) { return cond ? " # unsupported" : ""; }
#define print_i8x16(a) {\
	i8x16 _v = a;\
	printf(#a ":");\
	for (int _i = 0; _i < 16; _i++)\
		printf(" %d", _v[_i]);\
	putchar('\n');}
#define print_u8x16(a) {\
	u8x16 _v = a;\
	printf(#a ":");\
	for (int _i = 0; _i < 16; _i++)\
		printf(" %3d", _v[_i]);\
	putchar('\n');}
#define print_i16x8(a) {\
	i16x8 _v = a;\
	printf(#a ":");\
	for (int _i = 0; _i < 8; _i++)\
		printf(" %6d", _v[_i]);\
	putchar('\n');}
#define print_i32x4(a) {\
	i32x4 _v = a;\
	printf(#a ":");\
	for (int _i = 0; _i < 4; _i++)\
		printf(" %6d", _v[_i]);\
	putchar('\n');}



/**
 * Function declarations used across files are put in a single block here
 * instead of .h files because they are so few.
 */
// edge264_bitstream.c
static inline size_t get_bytes(Edge264GetBits *gb, int nbytes);
static noinline int refill(Edge264GetBits *gb, int ret);
static noinline int get_u1(Edge264GetBits *gb);
static noinline unsigned get_uv(Edge264GetBits *gb, int v);
static noinline unsigned get_ue16(Edge264GetBits *gb, unsigned upper);
static noinline int get_se16(Edge264GetBits *gb, int lower, int upper);
#if SIZE_BIT == 32
	static noinline unsigned get_ue32(Edge264GetBits *gb, unsigned upper);
	static noinline int get_se32(Edge264GetBits *gb, int lower, int upper);
#else
	#define get_ue32 get_ue16
	#define get_se32 get_se16
#endif
static noinline int renorm_bits(Edge264Context * restrict ctx, int bits);
static int renorm_fixed(Edge264Context * restrict ctx, int ret);
static inline int get_ae_inline(Edge264Context * restrict ctx, int ctxIdx);
static noinline int get_ae(Edge264Context * restrict ctx, int ctxIdx);
static inline int get_bypass(Edge264Context *ctx);
static int cabac_start(Edge264Context *ctx);
static int cabac_terminate(Edge264Context *ctx);
static void cabac_init(Edge264Context *ctx);

// edge264_deblock.c
static noinline void deblock_mb(Edge264Context *ctx);

// edge264_inter.c
static void noinline decode_inter(Edge264Context *ctx, int i, int w, int h);

// edge264_intra.c
static cold noinline void decode_intra4x4(uint8_t * restrict p, size_t stride, int mode, i16x8 clip);
static cold noinline void decode_intra8x8(uint8_t * restrict p, size_t stride, int mode, i16x8 clip);
static cold noinline void decode_intra16x16(uint8_t * restrict p, size_t stride, int mode, i16x8 clip);
static cold noinline void decode_intraChroma(uint8_t * restrict p, size_t stride, int mode, i16x8 clip);

// edge264_mvpred.c
static noinline void decode_P_skip(Edge264Context *ctx);
static inline void decode_inter_16x16(Edge264Context *ctx, i16x8 mvd, int lx);
static inline void decode_inter_8x16_left(Edge264Context *ctx, i16x8 mvd, int lx);
static inline void decode_inter_8x16_right(Edge264Context *ctx, i16x8 mvd, int lx);
static inline void decode_inter_16x8_top(Edge264Context *ctx, i16x8 mvd, int lx);
static inline void decode_inter_16x8_bottom(Edge264Context *ctx, i16x8 mvd, int lx);
static noinline void decode_direct_mv_pred(Edge264Context *ctx, unsigned direct_mask);

// edge264_residual.c
static noinline void add_idct4x4(Edge264Context *ctx, int iYCbCr, int DCidx, uint8_t *p);
static void add_dc4x4(Edge264Context *ctx, int iYCbCr, int DCidx, uint8_t *p);
static void add_idct8x8(Edge264Context *ctx, int iYCbCr, uint8_t *p);
static void transform_dc4x4(Edge264Context *ctx, int iYCbCr);
static void transform_dc2x2(Edge264Context *ctx);

// edge264_slice.c
static noinline void parse_slice_data_cavlc(Edge264Context *ctx);
static noinline void parse_slice_data_cabac(Edge264Context *ctx);

// edge264_headers.c
static int new_sequence(Edge264Decoder *dec);
void *edge264_worker_loop(void *d);
void *edge264_worker_loop_v2(void *d);
void *edge264_worker_loop_v3(void *d);
void *edge264_worker_loop_log(void *d);
int edge264_parse_slice_layer_without_partitioning(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_slice_layer_without_partitioning_v2(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_slice_layer_without_partitioning_v3(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_slice_layer_without_partitioning_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_access_unit_delimiter(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_access_unit_delimiter_v2(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_access_unit_delimiter_v3(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_access_unit_delimiter_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_sei_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_nal_unit_header_extension(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_nal_unit_header_extension_v2(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_nal_unit_header_extension_v3(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_nal_unit_header_extension_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_pic_parameter_set(Edge264Decoder *dec,  Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_pic_parameter_set_v2(Edge264Decoder *dec,  Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_pic_parameter_set_v3(Edge264Decoder *dec,  Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_pic_parameter_set_log(Edge264Decoder *dec,  Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_seq_parameter_set(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_seq_parameter_set_v2(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_seq_parameter_set_v3(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_seq_parameter_set_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_end_of_sequence(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_end_of_sequence_v2(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_end_of_sequence_v3(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);
int edge264_parse_end_of_sequence_log(Edge264Decoder *dec, Edge264UnrefCb unref_cb, void *unref_arg);

#endif
