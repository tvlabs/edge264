/**
 * Copyright (c) 2013-2014, Celticom / TVLabs
 * Copyright (c) 2014-2026, edge264 authors
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of their
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS BE LIABLE FOR ANY
 * DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
 * ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
#ifndef edge264_H
#define edge264_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(EDGE264_BUILD) && defined(_WIN32)
	#define EDGE264_API __declspec(dllexport)
#elif defined(EDGE264_BUILD) && defined(__GNUC__)
	#define EDGE264_API __attribute__((visibility("default")))
#else
	#define EDGE264_API
#endif

#define EDGE264_VERSION_MAJOR 1
#define EDGE264_VERSION_MINOR 0
#define EDGE264_VERSION_PATCH 0

#define EDGE264_NEWFORMAT 1
#define EDGE264_FULL 2
#define EDGE264_NOFRAME 3
#define EDGE264_WOULDBLOCK 4
#define EDGE264_NOTSUP 5
#define EDGE264_BADSTREAM 6
#define EDGE264_BADPARAM 7
#define EDGE264_NOMEM 8

#define EDGE264_SET_NONALCOPY (1 << 0)

#define EDGE264_FRM_OUTOFORDER (1 << 2)

typedef struct Edge264Decoder Edge264Decoder;

typedef void (*Edge264LogCb)(void *log_ctx, const char *str);
typedef void (*Edge264NalCb)(void *nal_ctx, const uint8_t *buf, int ret);
typedef void (*Edge264UnrefCb)(int ret, void *unref_arg);
typedef void (*Edge264AllocCb)(void **samples, unsigned samples_size, void **mbs, unsigned mbs_size, int errno_on_fail, void *alloc_ctx);
typedef void (*Edge264FreeCb)(void *samples, void *mbs, void *alloc_ctx);

typedef struct Edge264Settings {
	Edge264LogCb log_cb; // receives one YAML block per NAL/SEI/macroblock
	                     // called from main thread except slice timings and macroblocks in multithreading
	void *log_ctx;
	Edge264NalCb nal_cb; // not used yet
	void *nal_ctx;
	Edge264AllocCb alloc_cb; // called on main thread to request new frame buffer
	Edge264FreeCb free_cb; // called on main thread to give back frame buffer
	void *alloc_ctx;
	uint32_t flags; // EDGE264_SET_* flags
	uint8_t n_threads; // 0: auto, 1: decode on calling thread, 2..16: decode on worker threads
	uint8_t max_level; // hard limit on memory (e.g. 480p=31, 720p=32, 1080p=42, 4K=52)
	uint8_t min_reorder_depth; // 0..16, lower bound on frames held for reordering
	uint8_t log_verbosity; // 0: none, 1: NAL results, 2: + SEI, 3: + NAL headers, 4: + macroblocks
	uint8_t reserved[32]; // 0
} Edge264Settings;

typedef struct Edge264Frame {
	const uint8_t *samples[3]; // Y/Cb/Cr planes
	const uint8_t *samples_mvc[3]; // second view
	const uint8_t *mb_errors; // probabilities (0..100) for each macroblock to be erroneous, NULL if there are no errors, values are spaced by stride_mb in memory
	int8_t bit_depth_Y; // 8..14, samples are stored on 16 bits when above 8
	int8_t bit_depth_C;
	int16_t width_Y;
	int16_t width_C;
	int16_t height_Y;
	int16_t height_C;
	int16_t stride_Y;
	int16_t stride_C;
	int16_t stride_mb;
	uint32_t FrameId;
	uint32_t FrameId_mvc; // second view
	int16_t frame_crop_offsets[4]; // {top,right,bottom,left}, useful to derive the original frame with 16x16 macroblocks
	uintptr_t return_arg;
	int64_t display_poc; // always increasing except when flagged OUTOFORDER, lower half is PicOrderCnt
	uint32_t frame_flags; // EDGE264_FRM_* bits
} Edge264Frame;

EDGE264_API unsigned edge264_version(void);
EDGE264_API const char *edge264_version_string(void);
EDGE264_API const uint8_t *edge264_find_start_code(const uint8_t *buf, const uint8_t *end, int four_byte);
EDGE264_API int edge264_open(Edge264Decoder **pdec, const Edge264Settings *s);
EDGE264_API void edge264_close(Edge264Decoder **pdec);
EDGE264_API void edge264_end_sequence(Edge264Decoder *dec);
EDGE264_API void edge264_end_stream(Edge264Decoder *dec);
EDGE264_API void edge264_discard_frames(Edge264Decoder *dec);
EDGE264_API int edge264_decode_NAL(Edge264Decoder *dec, const uint8_t *buf, const uint8_t *end, Edge264UnrefCb unref_cb, void *unref_arg);
EDGE264_API int edge264_get_frame(Edge264Decoder *dec, Edge264Frame *out, int borrow);
EDGE264_API void edge264_return_frame(Edge264Decoder *dec, uintptr_t return_arg);

#ifdef __cplusplus
}
#endif

#endif
