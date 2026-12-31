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
#ifndef EDGE264_H
#define EDGE264_H

#include <stddef.h>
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

#define EDGE264_NOTSUP 1
#define EDGE264_BADSTREAM 2
#define EDGE264_AVAILFRAME 3
#define EDGE264_FULL 4
#define EDGE264_NOFRAME 5
#define EDGE264_WOULDBLOCK 6
#define EDGE264_BADPARAM 7
#define EDGE264_NOMEM 8

#define EDGE264_SET_NONALCOPY (1 << 0) // don't copy frame NALs when nal_cb==NULL (must thus be valid until their frame is returned)
#define EDGE264_SET_LOGRESULTS (1 << 1) // log the result of each NAL
#define EDGE264_SET_LOGSPS (1 << 2) // log SPS NALs, including VUI fields (frame rate, aspect ratio, colours...)
#define EDGE264_SET_LOGSEI (1 << 3) // log SEI messages
#define EDGE264_SET_LOGHEADERS (1 << 4) // log all NAL headers (+LOGSPS)
#define EDGE264_SET_LOGMBS (1 << 5) // log all macroblocks (+LOGHEADERS, very large)
#define EDGE264_SET_LOGTIMINGS (1 << 6) // log the decoding time and result of each slice

#define EDGE264_FMT_MVC (1 << 0) // two views, given in samples_mvc

#define EDGE264_FRM_CONCEALED (1 << 0) // some macroblocks were concealed, or a MVC view was missing
#define EDGE264_FRM_MISSINGREF (1 << 1) // decoded with a missing reference frame
#define EDGE264_FRM_OUTOFORDER (1 << 2) // output after a frame with a higher display_order
#define EDGE264_FRM_HASISLICE (1 << 3) // one of the input NALs was an I slice
#define EDGE264_FRM_HASPSLICE (1 << 4) // one of the input NALs was a P slice
#define EDGE264_FRM_HASBSLICE (1 << 5) // one of the input NALs was a B slice
#define EDGE264_FRM_INTERLACED (1 << 6) // top and bottom fields have different POCs
#define EDGE264_FRM_TOPFIELDFIRST (1 << 7) // with INTERLACED, the top field comes first

typedef struct Edge264Decoder Edge264Decoder;

typedef struct Edge264Format {
	uint8_t chroma_format_idc; // 1 (4:2:0)
	uint8_t bit_depth; // 8
	uint8_t reorder_depth; // 0..16, number of frames retained in reorder buffer before output
	uint8_t min_frame_buffers; // 1..64, allocator must allow that many to support smooth playback, and may return NULL beyond
	uint16_t width; // in pixels, after cropping
	uint16_t height;
	uint16_t stride_luma; // in bytes, for samples[0]
	uint16_t stride_chroma; // samples[1] and samples[2]
	uint32_t flags; // EDGE264_FMT_* flags
	uint16_t crop_offsets[4]; // {top,right,bottom,left}, to derive the uncropped frame
	uint32_t alloc_size; // in bytes, for each buffer requested to alloc_cb
	uint8_t reserved[20]; // 0
} Edge264Format;

typedef void (*Edge264LogCb)(void *log_ctx, const char *str);
typedef void (*Edge264NalCb)(void *nal_ctx, void *nal_ref, int ret);
typedef void (*Edge264FormatCb)(void *format_ctx, const Edge264Format *format);
typedef void *(*Edge264AllocCb)(void *alloc_ctx, size_t size, size_t align, void **alloc_ref);
typedef void (*Edge264FreeCb)(void *alloc_ctx, void *ptr, void *alloc_ref);

typedef struct Edge264Settings {
	Edge264LogCb log_cb; // receives one YAML block per NAL/SEI/macroblock/slice, selected by EDGE264_SET_LOG* flags
	void *log_ctx;
	Edge264NalCb nal_cb; // gives back each NAL consumed (NULL: internal copies when NONALCOPY is not set)
	void *nal_ctx;
	Edge264FormatCb format_cb; // called from a SPS when the format of future frames changes
	void *format_ctx;
	Edge264AllocCb alloc_cb; // allocates a samples buffer for each new frame (NULL: internal)
	Edge264FreeCb free_cb; // gets back an unused samples buffer
	void *alloc_ctx;
	uint32_t flags; // EDGE264_SET_* flags
	uint8_t n_threads; // 0: auto, 1: decode on calling thread, 2..16: on worker threads
	uint8_t max_level; // memory limit in 0..62 (see https://en.wikipedia.org/wiki/H.264#Levels), 0: none, 31: 480p, 42: 1080p, 52: 4K
	int8_t min_reorder_depth; // allow increasing reorder latency, -1: nope, 0: scale with n_threads, 1..16: fixed floor
	uint8_t reserved[65]; // 0
} Edge264Settings;

typedef struct Edge264Frame {
	uint32_t frame_flags; // EDGE264_FRM_* flags
	uint32_t decode_order; // increasing with decode_nal calls
	int64_t display_order; // increasing with get_frame except when flagged OUTOFORDER
	const uint8_t *samples[3]; // Y/Cb/Cr planes
	const uint8_t *samples_mvc[3]; // second view with EDGE264_FMT_MVC
	uint64_t frame_ref; // decode_nal arg from the frame's first accepted slice
	void *alloc_ref; // returned by alloc_cb for samples
	void *alloc_ref_mvc;
	Edge264Format fmt;
	uint8_t reserved[32]; // 0
} Edge264Frame;

EDGE264_API unsigned edge264_version(void);
EDGE264_API const char *edge264_version_string(void);
EDGE264_API size_t edge264_find_start_code(const uint8_t *buf, size_t size, int four_byte);
EDGE264_API int edge264_open(Edge264Decoder **pdec, const Edge264Settings *s);
EDGE264_API int edge264_decode_nal(Edge264Decoder *dec, const uint8_t *buf, size_t size, void *nal_ref, uint64_t frame_ref);
EDGE264_API int edge264_get_frame(Edge264Decoder *dec, Edge264Frame *out);
EDGE264_API void edge264_discard_frames(Edge264Decoder *dec);
EDGE264_API int edge264_end_access_unit(Edge264Decoder *dec);
EDGE264_API int edge264_end_sequence(Edge264Decoder *dec);
EDGE264_API int edge264_end_stream(Edge264Decoder *dec);
EDGE264_API void edge264_close(Edge264Decoder **pdec);

#ifdef __cplusplus
}
#endif

#endif
