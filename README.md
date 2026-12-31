# edge264

edge264 is an H.264/AVC cross-platform open-source decoder, focused on **speed** and **core simplicity** (so anyone can tune it to their needs).

It grew up as a research effort on new software engineering practices, and is now steadily progressing towards production-readiness, with a target 1.0 release and API-freeze on **27 January 2027** (see the [roadmap](#roadmap)).

⚠️ **The API is currently in transition to 1.0, please pin the [pre-1.0 release tag](https://github.com/tvlabs/edge264/releases/tag/pre-1.0) to keep using the old API (see [what replaces each function](#api-reference)).**

![](README-benchmark.svg)

*Single-threaded benchmark computed by a median of 5 runs of [Big Buck Bunny test video](https://test-videos.co.uk/vids/bigbuckbunny/mp4/h264/1080/Big_Buck_Bunny_1080_10s_30MB.mp4), on GitHub-hosted runners with the latest OpenH264 and LibAVC and Ubuntu's FFmpeg (see [benchmarks.yml](.github/workflows/benchmarks.yml)).*


# Why edge264

* **Fast:** portable SIMD code tuned for x86, ARM and WebAssembly, and frames decoded in parallel on all cores.
* **Small:** about 12,400 lines of C, compiled to a 180 KB library (on ARM64, without logs), no dependencies.
* **3D ready:** decodes both views of MVC streams (Stereo High profile), as used by Blu-ray 3D.
* **Easy to integrate:** one header with 11 functions, optional callbacks for memory, logs and format changes.
* **Tested:** matches the reference decoder on supported conformance streams, and checks many corner cases.
* **Constantly improving:** it experiments with new programming techniques to keep pushing performance and robustness (see [FOSDEM'24](https://fosdem.org/2024/schedule/event/fosdem-2024-2931-innovations-in-h-264-avc-software-decoding-architecture-and-optimization-of-a-block-based-video-decoder-to-reach-10-faster-speed-and-3x-code-reduction-over-the-state-of-the-art-/), [FOSDEM'25](https://fosdem.org/2025/schedule/event/fosdem-2025-5455-more-innovations-in-h-264-avc-software-decoding/) and [FOSDEM'26](https://fosdem.org/2026/schedule/event/ADXJMU-innovations-with-yaml-cabac-simd-in-h264-decoding/)).

Use a hardware decoder on your device if it already covers your needs.


# Supported streams and platforms

edge264 supports **Progressive High** and **MVC 3D** profiles, up to level 6.2. Interlaced streams, bit depths above 8 and chroma formats other than 4:2:0 are not supported yet.

Below is an overview of optional features versus Baseline (**BP**), Extended (**XP**), Main (**MP**), High (**HP**) and Stereo High (**SHP**) profiles. 💡 marks planned improvements with their target release, ✗ marks features that are not planned.

| Feature | BP | XP | MP | HP | SHP | edge264 |
| --- | --- | --- | --- | --- | --- | --- |
| Bit depth | 8 | 8 | 8 | 8 | 8 | 8 💡 1.4-1.7 |
| Chroma formats | 4:2:0 | 4:2:0 | 4:2:0 | 4:0:0<br/>4:2:0 | 4:0:0<br/>4:2:0 | 4:2:0 💡 1.3-1.7 |
| Flexible macroblock ordering | ✓ | ✓ | | | | ✗ |
| Arbitrary slice ordering | ✓ | ✓ | | | | ✓ |
| Redundant slices | ✓ | ✓ | | | | ✗ |
| Data partitioning | | ✓ | | | | ✗ |
| SI/SP slices | | ✓ | | | | ✗ |
| Interlaced coding (PAFF, MBAFF) | | ✓ | ✓ | ✓ | ✓ | 💡 1.1-1.2 |
| Constrained intra prediction | ✓ | ✓ | ✓ | ✓ | ✓ | ✓ |
| B slices | | ✓ | ✓ | ✓ | ✓ | ✓ |
| CABAC entropy coding | | | ✓ | ✓ | ✓ | ✓ |
| 8x8 IDCT transforms | | | | ✓ | ✓ | ✓ |
| Custom quantization matrices | | | | ✓ | ✓ | ✓ |
| Separate Cb/Cr QP control | | | | ✓ | ✓ | ✓ |
| Separate color planes | | | | | | 💡 1.8 |
| Lossless coding | | | | | | 💡 1.8 |
| Max. number of views | 1 | 1 | 1 | 1 | 2 | 2 |
| Multithreaded decoding | | | | | | ✓ |

It runs on **Windows**, **macOS**, **Linux** and **WebAssembly**, all covered by automated tests. It can also be compiled for Android and iOS, without tests yet. Processor support depends on the compiler used (GNU GCC or LLVM Clang). edge264 can choose among 4 backends, the last one supporting every other little-endian CPU by relying on [Clang vector extensions](https://clang.llvm.org/docs/LanguageExtensions.html#vectors-and-extended-vectors).

| Compiler | Intel x86/x64 | ARM32/64+NEON | WASM32/64 v2+ | Other ISAs |
|-|-|-|-|-|
| Clang | ✓ | ✓ | ✓ | ✓ (v15+) |
| GCC | ✓ | ✓ | | |


# Quick start

Build the library and its test program, then play a video (display requires SDL2, found at runtime):

```sh
git clone https://github.com/tvlabs/edge264.git && cd edge264
make
ffmpeg -i vid.mp4 -vcodec copy -bsf h264_mp4toannexb -an vid.264 # converts from MP4 format
./edge264_test -d vid.264 # replace -b to benchmark, or --help to list all options
```


# Building

```sh
make
make conformance # optional, download the conformance streams (~270 MB) for the tests
make check # optional, run all tests (takes a few seconds)
```

You can find lists of targets and options and what they do in the [Makefile](Makefile). To install the library and header, run `make install` (honors `PREFIX`, which defaults to `/usr/local`, and `DESTDIR`), then compile your application with:

```sh
cc main.c -ledge264 # or $(pkg-config --cflags --libs edge264) with another PREFIX
```

On Windows, use [MSYS2](https://www.msys2.org/) with the packages `make` and `mingw-w64-x86_64-gcc`. MSVC cannot compile edge264, as it lacks GNU extensions.

## CMake integration

edge264 ships a `CMakeLists.txt` that wraps its Makefile, so you can integrate it into a CMake project without writing any custom build logic. It exposes a single imported target `edge264::edge264` for use with `target_link_libraries`.

```cmake
cmake_minimum_required(VERSION 3.14)
project(my_app C)

include(FetchContent)
FetchContent_Declare(edge264
  GIT_REPOSITORY https://github.com/tvlabs/edge264.git
  GIT_TAG        <commit>
)
FetchContent_MakeAvailable(edge264)

add_executable(my_app main.c)
target_link_libraries(my_app PRIVATE edge264::edge264)
```

## Distribution packages

The `VARIANTS` option allows shipping multiple builds inside a single library file. It is intended for distribution packages that must run efficiently across a wide range of x86 CPUs: the library detects the host ISA level at runtime and dispatches to the fastest available implementation. They are *not* needed for a native single-machine build, where `-march=native` already picks the best code path at compile time. For example:

```sh
make CFLAGS="-march=x86-64" VARIANTS=x86-64-v2,x86-64-v3,logs BUILDTOOLS=no
```

## WebAssembly

```sh
emmake make # add CFLAGS=-mrelaxed-simd to target WASM v3
```

The WebAssembly library is currently built with threads, so web pages must be [cross-origin isolated](https://developer.mozilla.org/en-US/docs/Web/API/Window/crossOriginIsolated) to load it. It creates two Web Workers per logical core at startup, 16 at most (add `LIBFLAGS=-sPTHREAD_POOL_SIZE=N` to change it). Worker threads beyond this number, counting all decoders, only start once the main thread returns to its event loop.


# Example code

Here is a complete example that opens an input file in Annex B byte stream format from command line, and dumps its decoded frames in planar YUV order to standard output.

```c
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "edge264.h"

int main(int argc, char *argv[]) {
    int fd = open(argv[1], O_RDONLY);
    struct stat st;
    fstat(fd, &st);
    uint8_t *buf = mmap(NULL, st.st_size, PROT_READ, MAP_SHARED, fd, 0);
    const uint8_t *nal = buf + 3 + (buf[2] == 0); // skip the [0]001 delimiter
    const uint8_t *end = buf + st.st_size;
    size_t size = edge264_find_start_code(nal, end - nal, 0);
    Edge264Decoder *dec;
    if (edge264_open(&dec, NULL)) // default settings: multithreaded, no logs, auto allocs
        return 1;
    Edge264Frame frm;
    int res = 0;
    while (res != EDGE264_BADPARAM && res != EDGE264_NOMEM) {
        if (nal < end) {
            res = edge264_decode_nal(dec, nal, size, NULL, 0);
            if (res <= EDGE264_AVAILFRAME) { // the NAL was consumed
                nal += size + 3;
                size = nal < end ? edge264_find_start_code(nal, end - nal, 0) : 0;
            }
        } else {
            res = edge264_end_stream(dec); // returns EDGE264_AVAILFRAME until all frames are taken
            if (res == 0)
                break;
        }
        if (res == EDGE264_AVAILFRAME || res == EDGE264_FULL) {
            if (edge264_get_frame(dec, &frm) == 0) {
                if (frm.fmt.chroma_format_idc != 1 || frm.fmt.bit_depth != 8)
                    break; // later versions may support more formats
                for (int y = 0; y < frm.fmt.height; y++)
                    write(1, frm.samples[0] + y * frm.fmt.stride_luma, frm.fmt.width);
                for (int y = 0; y < frm.fmt.height / 2; y++)
                    write(1, frm.samples[1] + y * frm.fmt.stride_chroma, frm.fmt.width / 2);
                for (int y = 0; y < frm.fmt.height / 2; y++)
                    write(1, frm.samples[2] + y * frm.fmt.stride_chroma, frm.fmt.width / 2);
            }
        }
    }
    edge264_close(&dec);
    munmap(buf, st.st_size);
    close(fd);
    return 0;
}
```

The following examples are more complete, their headers explain how to test them:
* [play_mp4.c](examples/play_mp4.c) - play an MP4 file, with timestamps and seeking
* [play_m2ts.c](examples/play_m2ts.c) - play an MPEG-2 TS broadcast, joined midway and with lost packets
* [play_bluray3d.c](examples/play_bluray3d.c) - play both views of a Blu-ray 3D (`.ssif` or `.m2ts` files)
* [play_rtp.c](examples/play_rtp.c) - play a live RTP stream with the lowest latency
* [play_wasm.html](examples/play_wasm.html) - play a video in a web page with WebAssembly
* [thumbnail.c](examples/thumbnail.c) - extract an image from an MP4 file


# How-tos

**Low latency:** make sure the encoder signals `max_num_reorder_frames` or at least its `level`, set `min_reorder_depth` to -1, call `edge264_end_access_unit` after each frame sent.

**File decoding:** map local files with `mmap` and set `EDGE264_SET_NONALCOPY` to avoid copying NALs, use default settings to let `min_reorder_depth` scale with threads, main thread loops on NALs and gets one frame per `EDGE264_AVAILFRAME`, no need to split frame handling off the main thread.

**Maximum speed:** set both `n_threads` and `min_reorder_depth` to 16, at the cost of more memory.

**Transcoding:** pass timestamps in `frame_ref`, and use `frame_flags` as hints for the encoder.

**Seeking:** call `edge264_discard_frames`, restart from the last key frame before the target (no need to resend the parameter sets if unchanged), and ignore the frames returned until the one with the target timestamp in `frame_ref`.

**Previews:** set `n_threads` to 1, send a key frame with its SPS and PPS, call `edge264_end_sequence`, get the frame.

**Joining a stream midway:** send all NALs as they come (slices are rejected until the first SPS and PPS), and ignore the frames returned until one has neither `EDGE264_FRM_HASPSLICE` nor `EDGE264_FRM_HASBSLICE`, or until a timeout since streams with intra refresh have no such frame. With WebRTC, request a key frame first.

**Finding key frames:** look for NALs with `(buf[0] & 31) == 5`, or for frames without P or B slices.

**Trick play:** send parameter sets and reference frames (`(buf[0] >> 5) > 0`, faster playback), or parameter sets and key frames (fastest playback). Only with key frames, call `edge264_end_sequence` after each one to get it at once, since it drops the references that other frames need.

**Limiting memory use:** set `min_reorder_depth` to -1, set `max_level` for untrusted sources (10 times the level from [reference table](https://en.wikipedia.org/wiki/H.264#Levels)), make multiple `edge264_get_frame` calls after each input frame if you can buffer to keep a smooth playback.

**Falling behind real time:** skip NALs with `buf[0] == 1` (in 2D), or even all until the next keyframe/IDR.

**Dynamic format changes:** the SPS NAL containing the new format will drain all stored frames and return `EDGE264_FULL` until all are fetched or discarded, then when all frames are gone the `edge264_decode_nal` call consumes the SPS NAL and calls `format_cb`, then after enough buffering each output frame also reports the new format in `fmt`.

**Detecting MVC:** check `EDGE264_FMT_MVC` in the `fmt.flags` of each frame (or use `format_cb`).

**Alternating 2D and 3D (e.g. menus in Blu-ray 3D):** 3D is enabled at reception of the first Subset SPS, and reset manually with `edge264_end_stream`.

**Decoding only the base view of MVC:** do not send NALs of types 14, 15 and 20 (`buf[0] & 31`).

**Reading MP4 or MKV files:** remove the length before each NAL, and send the SPS and PPS of `avcC` first.

**Handling damaged streams:** keep sending NALs, and after a frame with `EDGE264_FRM_CONCEALED` or `EDGE264_FRM_MISSINGREF` expect visible errors until the next one without P or B slices.

**Handling unsupported streams:** set `EDGE264_SET_LOGRESULTS`, a SPS or PPS returning `EDGE264_NOTSUP` will output a text reason to `log_cb`.

**Getting the frame rate, aspect ratio or colours:** set `EDGE264_SET_LOGSPS` and look for their lines in `log_cb`, for example `sscanf(strstr(log, "time_scale:"), "time_scale: %u", &num)`. Lines are missing when the stream does not specify them. The frame rate is `time_scale / (num_units_in_tick * 2)`.

**Decoding many streams:** use one decoder for each, with `n_threads` set to 1 if they outnumber your cores.

**Chaining files:** call `edge264_end_stream` between them, `display_order` will keep increasing.


# API reference

The API may still change before the 1.0 freeze (see the [roadmap](#roadmap)). Different decoders may be used concurrently, but calls on a given decoder must not overlap. `int` functions return 0 on success, or one of the `EDGE264_*` positive codes listed in increasing order with each function.

<details>
<summary><b>Types and constants</b> - settings, callbacks, format and frame</summary>

```c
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
```

</details>

<details>
<summary><code>unsigned <b>edge264_version</b>()</code> - get the version of the library actually loaded</summary>

> The value is `EDGE264_VERSION_MAJOR << 16 | EDGE264_VERSION_MINOR << 8 | EDGE264_VERSION_PATCH`, which may differ from the macros defined in `edge264.h` when linked dynamically.

</details>

<details>
<summary><code>const char * <b>edge264_version_string</b>()</code> - get a full description of the build</summary>

> The string is static, and holds the version, commit, compiler, target triple, target cpu, SIMD backend, VARIANTS and CFLAGS.

</details>

<details>
<summary><code>size_t <b>edge264_find_start_code</b>(buf, size, four_byte)</code> - find the next (0)001 start code prefix</summary>

> Return the offset of the prefix, or `size` if not found.
> * `const uint8_t * buf` - first byte of buffer to search into
> * `size_t size` - number of bytes in the buffer
> * `int four_byte` - if 0 seek a 001 prefix, otherwise seek a 0001

</details>

<details>
<summary><code>int <b>edge264_open</b>(pdec, s)</code> - allocate and initialize a decoding context</summary>

> * `Edge264Decoder ** pdec` - receives the decoding context, or NULL on failure
> * `const Edge264Settings * s` - NULL for all defaults, otherwise an initialized settings structure (default values are always 0/NULL)

> Return codes:
> * `0` - success
> * `EDGE264_NOTSUP` - logging SPSs, SEIs, headers or macroblocks in a library built without the `logs` variant
> * `EDGE264_BADPARAM` - `pdec == NULL`, an out-of-range field, or only one of `alloc_cb` and `free_cb`
> * `EDGE264_NOMEM` - a memory allocation or thread creation failed

> Callbacks run on the thread calling the decoder, except `nal_cb` and `log_cb` which may also run on worker threads. They must not call the decoder themselves.
> * `log_cb` gets lines whose format will not change in later versions, but their order may, and new ones may appear.
> * `nal_cb` gets the final result of the NAL in `ret`, e.g. `EDGE264_BADSTREAM` for a slice first accepted then found invalid while decoding it. NALs may be given back out of order.
> * `format_cb` must not keep `format` after it returns.
> * `alloc_cb` returns a buffer of `size` bytes (always the last `alloc_size`) aligned on `align` bytes (always 16), without initialization needed, or NULL on failure. The buffer holds the Y plane, then the Cb and Cr planes with interleaved rows (`samples[2] == samples[1] + stride_chroma / 2`). The value stored in `*alloc_ref` (NULL by default) is also passed to `free_cb`.
> * `free_cb` is called once for each buffer, by the first `edge264_decode_nal` or `edge264_get_frame` after its last use, or by `edge264_close`.

</details>

<details>
<summary><code>int <b>edge264_decode_nal</b>(dec, buf, size, nal_ref, frame_ref)</code> - decode a single NAL unit of any type</summary>

> On a missing frame or view, the decoder conceals it on a best-effort basis, and may at worst fall back to a gray frame.
> * `Edge264Decoder * dec` - initialized decoding context
> * `const uint8_t * buf` - first byte of NAL unit, after the start code (containing `nal_unit_type`)
> * `size_t size` - number of bytes in the NAL unit
> * `void * nal_ref` - custom value passed to `nal_cb`
> * `uint64_t frame_ref` - custom value returned in `Edge264Frame` (e.g. a timestamp)

> Return codes (the NAL is consumed when at or below `EDGE264_AVAILFRAME`):
> * `0` - success
> * `EDGE264_NOTSUP` - the NAL was ignored for an unsupported feature or a level above `max_level`
> * `EDGE264_BADSTREAM` - the NAL was ignored for being invalid, and its frame is concealed
> * `EDGE264_AVAILFRAME` - success, and a frame is ready for output (at most once per input frame)
> * `EDGE264_FULL` - too many frames are held (or of an old format), get one then resend the NAL
> * `EDGE264_BADPARAM` - `dec == NULL`, `buf == NULL` or `size == 0`
> * `EDGE264_NOMEM` - a memory allocation failed, the call had no effect and may be retried

</details>

<details>
<summary><code>int <b>edge264_get_frame</b>(dec, out)</code> - fetch the next frame ready for output</summary>

> It waits for worker threads if they are still decoding the frame.
> * `Edge264Decoder * dec` - initialized decoding context
> * `Edge264Frame * out` - a structure filled with the frame returned. Its planes are lent until the next call on this decoder, and must not be modified since they may be used as reference for other frames.

> Return codes:
> * `0` - success
> * `EDGE264_NOFRAME` - no frame is ready for output
> * `EDGE264_BADPARAM` - `dec == NULL` or `out == NULL`

</details>

<details>
<summary><code>void <b>edge264_discard_frames</b>(dec)</code> - discard all stored and pending frames, for use when seeking</summary>

> It interrupts all background processing, and returns without waiting for worker threads, so `nal_cb` may still give back some previous slices later. Parameter sets are kept, so decoding resumes with the next key frame sent.

</details>

<details>
<summary><code>int <b>edge264_end_access_unit</b>(dec)</code> - end the current frame</summary>

> Emulates an Access Unit Delimiter NAL, so that a frame needing no reordering is output at once instead of when the next frame starts.

> Return codes:
> * `0` - success
> * `EDGE264_AVAILFRAME` - success, and a frame is ready for output
> * `EDGE264_BADPARAM` - `dec == NULL`

</details>

<details>
<summary><code>int <b>edge264_end_sequence</b>(dec)</code> - end the current frame and make all remaining frames ready for output</summary>

> Emulates an End of Sequence NAL. All parameter sets are kept, but not reference frames, so the next frame sent should be a key frame. New NALs may be sent right away, their frames come after. Calling it again returns `EDGE264_AVAILFRAME` until all frames are taken.

> Return codes:
> * `0` - success
> * `EDGE264_AVAILFRAME` - success, and a frame is ready for output
> * `EDGE264_BADPARAM` - `dec == NULL`

</details>

<details>
<summary><code>int <b>edge264_end_stream</b>(dec)</code> - same as <code>edge264_end_sequence</code>, and discard all parameter sets</summary>

> Emulates an End of Stream NAL, useful with MVC to force reverting to 2D.

> Return codes:
> * `0` - success
> * `EDGE264_AVAILFRAME` - success, and a frame is ready for output
> * `EDGE264_BADPARAM` - `dec == NULL`

</details>

<details>
<summary><code>void <b>edge264_close</b>(pdec)</code> - deallocate the decoding context, and unset the pointer</summary>

> * `Edge264Decoder ** pdec` - pointer to a decoding context, initialized or not

</details>

<details>
<summary><b>Switching from the pre-1.0 API</b> - what replaces each function and field</summary>

| Pre-1.0 API | 1.0 API |
| --- | --- |
| `edge264_find_start_code(buf, end, four_byte)` | `edge264_find_start_code(buf, size, four_byte)`, returning an offset instead of a pointer |
| `edge264_alloc(...)` | `edge264_open(&dec, &settings)`, with one field for each former argument |
| `n_threads` = 0 or -1 | `n_threads` = 1 or 0 |
| `log_cb(str, log_arg)` and `log_mbs` | `log_cb(log_ctx, str)` and `EDGE264_SET_LOGMBS` |
| `alloc_cb`, for samples and macroblocks | `alloc_cb`, for samples only, returning the buffer |
| `edge264_decode_NAL(dec, buf, end, unref_cb, unref_arg)` | `edge264_decode_nal(dec, buf, size, nal_ref, frame_ref)`, with `nal_cb` in the settings |
| `edge264_decode_NAL` with `buf >= end` | `edge264_end_stream(dec)` or `edge264_end_sequence(dec)` |
| `edge264_get_frame(dec, out, borrow)` | `edge264_get_frame(dec, out)` |
| `edge264_return_frame` | none, use `alloc_cb` and `free_cb` to keep frames longer without a copy |
| `edge264_flush` | `edge264_discard_frames` |
| `edge264_free` | `edge264_close` |
| `width_Y`, `height_Y`, `stride_Y`, `stride_C`, `frame_crop_offsets` | `width`, `height`, `stride_luma`, `stride_chroma`, `crop_offsets` in `fmt` |
| `FrameId`, `display_poc` | `decode_order`, `display_order` |
| `mb_errors` | `EDGE264_FRM_CONCEALED` in `frame_flags` |
| `ENOTSUP`, `EBADMSG`, `ENOBUFS`, `ENOMSG` or `ENODATA`, `EINVAL`, `ENOMEM` | `EDGE264_NOTSUP`, `EDGE264_BADSTREAM`, `EDGE264_FULL`, `EDGE264_NOFRAME`, `EDGE264_BADPARAM`, `EDGE264_NOMEM` |

</details>


# Roadmap

Dates are targets, not guarantees. This is a solo project, so any change to a date will be announced here.

**Road to 1.0** (the API is frozen at 1.0 and later releases only add backward-compatible features)

| Target | Milestone |
| --- | --- |
| 2026-11-06 | ✅ Correct frame output order and MVC view pairing on all conformance streams (issues #16 and #32) |
| 2026-11-20 | ✅ Fixes for wrong output on valid streams; constrained intra prediction, PPS ids ≥ 4, tolerance of common encoder defects |
| 2026-11-27 | ✅ Draft 1.0 API published for feedback |
| 2026-12-31 | ✅ Task-based multithreaded decoding, with identical output at any thread count |
| 2027-01-08 | API freeze, release candidate |
| 2027-01-22 | Error concealment and performance work merged |
| 2027-01-27 | **1.0 release** with Linux, macOS and Windows binaries, and a first draft of a GStreamer plugin |

**After 1.0**

| Target | Release | Content |
| --- | --- | --- |
| 2027-03-31 | 1.1 | Field pictures (PAFF), interlaced MVC |
| 2027-04-30 | 1.2 | MBAFF |
| 2027-05-31 | 1.3 | Monochrome (4:0:0), 4:2:2 |
| 2027-06-30 | 1.4 | 9-10 bit depth |
| 2027-08-31 | 1.5 | 9-10 bit SIMD on all backends |
| 2027-09-30 | 1.6 | AVX2 and AVX-512 kernels |
| Q4 2027 | 1.7 | 4:4:4, 11-14 bit depth |
| Q1 2028 | 1.8 | Separate color planes, lossless coding |

Not planned: flexible macroblock ordering, redundant slices, SI/SP slices, data partitioning, MFC, SVC, auxiliary pictures, and MVC with more than 2 views. Please open an issue if you depend on one of them.


# Contributing

Any help or message to give feedback on your context of use is welcome. The best way to report a bug or request a missing feature is to send a test stream, see [CONTRIBUTING.md](CONTRIBUTING.md) for this and for running the tests.


# Acknowledgements

Thanks to everyone who invested time and energy to report issues and send code, and to Jens Duttke and the contributors of [edge264-mvc](https://github.com/jens-duttke/edge264-mvc)!

Thanks to Netflix for supporting development of this work!

Thanks to Celticom / TVLabs for hosting the initial bootstrapping of this work and agreeing to open-source it!


# License

edge264 is distributed under the [BSD 3-Clause license](LICENSE_BSD.txt). It gives no rights on patents that may still apply to H.264 in your country ([patents status](https://meta.wikimedia.org/wiki/Have_the_patents_for_H.264_MPEG-4_AVC_expired_yet%3F)).
