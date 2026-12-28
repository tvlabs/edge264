# edge264

edge264 is an H.264/AVC cross-platform open-source decoder, focused on **speed** and **core simplicity** (so anyone can tune it to their needs).

It grew up as a research effort on new software engineering practices, and is now steadily progressing towards production-readiness, with a target 1.0 release and API-freeze on **29 January 2027** (see the [roadmap](#roadmap)).

⚠️ **The API is currently in transition to 1.0, please pin the [pre-1.0 release tag](https://github.com/tvlabs/edge264/releases/tag/pre-1.0) to keep using the old API.**

![](README-benchmark.svg)

*Single-threaded benchmark computed by a median of 5 runs of [Big Buck Bunny test video](https://test-videos.co.uk/vids/bigbuckbunny/mp4/h264/1080/Big_Buck_Bunny_1080_10s_30MB.mp4), on GitHub-hosted runners with the latest OpenH264 and LibAVC and Ubuntu's FFmpeg (see [benchmarks.yml](.github/workflows/benchmarks.yml)).*


# Features

edge264 supports **Progressive High** and **MVC 3D** profiles, up to level 6.2.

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
| Multithreaded decoding | | | | | | experimental 💡 1.0 |


# Roadmap

Dates are targets, not guarantees. This is a solo project, so any change to a date will be announced here.

**Road to 1.0** (the API is frozen at 1.0 and later releases only add backward-compatible features)

| Target | Milestone |
| --- | --- |
| ✓ | Correct frame output order and MVC view pairing on all conformance streams (issues #16 and #32) |
| ✓ | Fixes for wrong output on valid streams; constrained intra prediction, PPS ids ≥ 4, tolerance of common encoder defects |
| 2026-11-27 | Draft 1.0 API published for feedback |
| 2026-12-11 | GStreamer element and VLC module prototypes running on the draft API |
| 2026-12-31 | Task-based multithreaded decoding, with identical output at any thread count |
| 2027-01-08 | API freeze, release candidate |
| 2027-01-22 | Error concealment and performance work merged |
| 2027-01-29 | **1.0 release** with Linux, macOS and Windows binaries, GStreamer/VLC plugins published and submitted upstream |

**After 1.0** (each release updates the plugins with the new formats)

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


# Platforms

Target system support currently includes **Windows**, **macOS**, **Linux** and **WebAssembly**. Automated tests run on Windows, macOS, Linux and WebAssembly.

Processor support depends on the compiler used (GNU GCC or LLVM Clang). edge264 can choose among 4 backends, the last one supporting every other little-endian CPU by relying on [Clang vector extensions](https://clang.llvm.org/docs/LanguageExtensions.html#vectors-and-extended-vectors).

| Compiler | Intel x86/x64 | ARM32/64+NEON | WASM32/64 v2+ | Other ISAs |
|-|-|-|-|-|
| Clang | ✓ | ✓ | ✓ | ✓ (v15+) |
| GCC | ✓ | ✓ | | |


# Building

For native builds:

```sh
make
```

For WebAssembly builds:

```sh
emmake make # add CFLAGS=-mrelaxed-simd to target WASM v3
```

The WebAssembly library is currently built with threads, so web pages must be [cross-origin isolated](https://developer.mozilla.org/en-US/docs/Web/API/Window/crossOriginIsolated) to load it. It creates one Web Worker per logical core at startup (add `LIBFLAGS=-sPTHREAD_POOL_SIZE=N` to change it). Worker threads beyond this number, counting all decoders, only start once the main thread returns to its event loop.

You can find lists of targets and options and what they do in the [Makefile](Makefile). To install the library and header, run `make install` (honors `PREFIX`, which defaults to `/usr/local`, and `DESTDIR`).

The `VARIANTS` option allows shipping multiple builds inside a single library file. It is intended for distribution packages that must run efficiently across a wide range of x86 CPUs: the library detects the host ISA level at runtime and dispatches to the fastest available implementation. They are *not* needed for a native single-machine build, where `-march=native` already picks the best code path at compile time. For example:

```sh
make CFLAGS="-march=x86-64" VARIANTS=x86-64-v2,x86-64-v3 BUILDTOOLS=no
```

## CMake integration

edge264 ships a `CMakeLists.txt` that wraps its Makefile, so you can
integrate it into a CMake project without writing any custom build logic.
It exposes a single imported target `edge264::edge264` for use with
`target_link_libraries`.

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


# Testing

A test suite of conformance streams, non-regression streams and unit tests is included, to run it (takes a few seconds):

```sh
make conformance # optional, download the conformance bitstreams (~270 MB)
make check
make validate CBMC=/path/to/cbmc # optional, formal proofs of selected functions
```

For more advanced debugging and display, the program `edge264_test` can browse files in a given directory, decoding each `<video>.264` file and comparing its output with each sibling file `<video>.yuv` if found. To compare against the reference decoded frames of the AVCv1, FRExt and MVC [conformance bitstreams](https://www.itu.int/wftp3/av-arch/jvt-site/draft_conformance/), download their archives from ITU and extract the `.264` and `.yuv` files into a single directory (e.g. `./yuv`, then run `./edge264_test yuv`). Currently 110/224 files are decoded without errors, the rest using yet unsupported features.

```sh
make
./edge264_test --help # prints all options available
ffmpeg -i vid.mp4 -vcodec copy -bsf h264_mp4toannexb -an vid.264 # optional, converts from MP4 format
./edge264_test -d vid.264 # replace -d with -b to benchmark instead of display
```


# Example code

Here is a complete example that opens an input file in Annex B byte stream format from command line, and dumps its decoded frames in planar YUV order to standard output. See [edge264_test.c](src/edge264_test.c) for a more complete example which can also display frames.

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
	Edge264Settings s = {.n_threads = 1}; // no worker threads (multithreading is experimental), no logs, auto allocs
	Edge264Decoder *dec;
	if (edge264_open(&dec, &s))
		return 1;
	Edge264Frame frm;
	int res = 0;
	while (res < EDGE264_BADPARAM) { // skip unsupported or invalid NALs
		if (nal < end) {
			res = edge264_decode_nal(dec, nal, size, NULL, NULL);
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


# API reference

The API may still change before the 1.0 freeze (see the [roadmap](#roadmap)). Calls on a given decoder must not be made concurrently from several threads. `int` functions return 0 on success, or one of the `EDGE264_*` positive codes listed in increasing order with each function.

<code>unsigned <b>edge264_version</b>()</code>

> Return the version of the library actually loaded, as `EDGE264_VERSION_MAJOR << 16 | EDGE264_VERSION_MINOR << 8 | EDGE264_VERSION_PATCH`, which may differ from the macros defined in `edge264.h` when linked dynamically.

<code>const char * <b>edge264_version_string</b>()</code>

> Return a static string fully describing the build (version, commit, compiler, target triple, target cpu, SIMD backend, VARIANTS, CFLAGS).

<code>size_t <b>edge264_find_start_code</b>(buf, size, four_byte)</code>

> Return the offset of the next three or four byte (0)001 start code prefix, or `size` if not found.
> * `const uint8_t * buf` - first byte of buffer to search into
> * `size_t size` - number of bytes in the buffer
> * `int four_byte` - if 0 seek a 001 prefix, otherwise seek a 0001

<code>int <b>edge264_open</b>(pdec, s)</code>

> Allocate and initialize a decoding context.
> * `Edge264Decoder ** pdec` - receives the decoding context, or NULL on failure
> * `const Edge264Settings * s` - NULL for all defaults, otherwise an initialized settings structure (default values are always 0/NULL)

> Return codes:
> * `0` - success
> * `EDGE264_NOTSUP` - `log_verbosity >= 2` while the library was built without the `logs` variant
> * `EDGE264_BADPARAM` - `pdec == NULL`, an out-of-range field, or one of `alloc_cb` or `free_cb` being set without the other
> * `EDGE264_NOMEM` - the allocation of the context or the creation of worker threads failed

> ```c
> #define EDGE264_SET_NONALCOPY (1 << 0) // don't copy frame NALs when nal_cb==NULL (they should be valid until their frame is returned)
> #define EDGE264_FMT_MVC (1 << 0) // two views, given in samples_mvc
> 
> typedef struct Edge264Format {
> 	uint8_t chroma_format_idc; // 1 (4:2:0)
> 	uint8_t bit_depth; // 8
> 	uint8_t reorder_depth; // decoded frames are delayed by this before output
> 	uint8_t min_frame_buffers; // 1..64, buffers needed at least, beyond which alloc_cb may return NULL
> 	uint16_t width; // in pixels, after cropping
> 	uint16_t height;
> 	uint16_t stride_luma; // in bytes, for samples[0]
> 	uint16_t stride_chroma; // samples[1] and samples[2]
> 	uint32_t flags; // EDGE264_FMT_* flags
> 	uint16_t crop_offsets[4]; // {top,right,bottom,left}, to derive the uncropped frame
> 	uint32_t alloc_size; // in bytes, for each buffer requested to alloc_cb
> 	uint8_t reserved[20]; // 0
> } Edge264Format;
> 
> typedef void (*Edge264LogCb)(void *log_ctx, const char *str);
> typedef void (*Edge264NalCb)(void *nal_ctx, void *nal_ref, int ret);
> typedef void (*Edge264FormatCb)(void *format_ctx, const Edge264Format *format);
> typedef void *(*Edge264AllocCb)(void *alloc_ctx, size_t size, size_t align, void **alloc_ref);
> typedef void (*Edge264FreeCb)(void *alloc_ctx, void *ptr, void *alloc_ref);
> 
> typedef struct Edge264Settings {
> 	Edge264LogCb log_cb; // receives one YAML block per NAL/SEI/macroblock
> 	                     // called from main thread except slice timings and macroblocks in multithreading
> 	void *log_ctx;
> 	Edge264NalCb nal_cb; // gives back each NAL consumed, maybe from a worker thread (NULL: NALs are copied for workers)
> 	void *nal_ctx;
> 	Edge264FormatCb format_cb; // called on main thread when the format changes, before allocating frames with it
> 	void *format_ctx;
> 	Edge264AllocCb alloc_cb; // called on main thread to request a samples buffer for each frame (NULL: internal)
> 	Edge264FreeCb free_cb; // called on main thread to give back a samples buffer
> 	void *alloc_ctx;
> 	uint32_t flags; // EDGE264_SET_* flags
> 	uint8_t n_threads; // 0: auto, 1: decode on calling thread, 2..16: on worker threads
> 	uint8_t max_level; // memory limit, e.g. 31: 480p, 32: 720p, 42: 1080p, 52: 4K, 0: no limit
> 	uint8_t log_verbosity; // 0: none, 1: NAL results, 2: +SEI, 3: +NAL headers, 4: +macroblocks
> 	int8_t min_reorder_depth; // -1..16, lower bound on reorder latency, 0: n_threads, -1: none
> 	uint8_t reserved[64]; // 0
> } Edge264Settings;
> ```

> Callbacks:
> * `nal_cb` gives back each NAL consumed (i.e. when `edge264_decode_nal` returns less than `EDGE264_FULL`), with the result of its decoding in `ret`. With worker threads it may be called from any of them and out of order.
> * `format_cb` forwards the new frame format whenever it changes after parsing a SPS or Subset SPS. `EDGE264_FULL` may precede it until all frames of the previous format are taken. `format` is only valid during the call.
> * `alloc_cb` returns a buffer of `size` bytes (always the `alloc_size` of the last format) aligned on `align` bytes (always 16), without initialization needed, or NULL on failure. It may return NULL for frames exceeding `min_frame_buffers`, so a pool of this size is enough for any stream. The value it stores in `*alloc_ref` (NULL by default) is given back in `Edge264Frame` and to `free_cb`.
> * `free_cb` is called once for each buffer, by the first `edge264_decode_nal` or `edge264_get_frame` after it is no longer used by the decoder nor lent, or by `edge264_close`. To keep a frame longer without copying it, hold its buffer with a reference count of your own.

<code>int <b>edge264_decode_nal</b>(dec, buf, size, nal_ref, frame_ref)</code>

> Decode a single NAL unit of any type.
> * `Edge264Decoder * dec` - initialized decoding context
> * `const uint8_t * buf` - first byte of NAL unit, after the start code (containing `nal_unit_type`)
> * `size_t size` - number of bytes in the NAL unit
> * `void * nal_ref` - custom value that will be passed to `nal_cb`
> * `void * frame_ref` - custom value that will be returned in `Edge264Frame`, taken from the first accepted slice of each frame (e.g. to retrieve its timestamp)

> Return codes:
> * `0` - success
> * `EDGE264_NOTSUP` - the NAL uses a feature that edge264 does not support, or an effective level above `max_level`, it was ignored
> * `EDGE264_BADSTREAM` - the NAL is invalid, it was ignored and its frames are concealed
> * `EDGE264_AVAILFRAME` - success, and `edge264_get_frame` has a frame to output. It is returned at most once for each input frame
> * `EDGE264_FULL` - the decoder holds too many frames, `alloc_cb` returned NULL above `min_frame_buffers`, or a format change requires draining all frames: get a frame with `edge264_get_frame` then resend the same NAL
> * `EDGE264_BADPARAM` - `dec == NULL`, `buf == NULL` or `size == 0`
> * `EDGE264_NOMEM` - `malloc` (or `alloc_cb` at/below `min_frame_buffers`) failed, the call had no effect and may be retried

<code>int <b>edge264_get_frame</b>(dec, out)</code>

> Fetch the next frame ready for output, waiting for worker threads if they are still decoding it. A frame with a lower `display_order` than one output before (a stream deeper than its declared reordering depth) is output late with `EDGE264_FRM_OUTOFORDER`.
> * `Edge264Decoder * dec` - initialized decoding context
> * `Edge264Frame *out` - a structure that will be filled with data for the frame returned. Its planes are lent until the next call on this decoder, and must not be modified since they may be used as reference for other frames.

> Return codes:
> * `0` - success (one frame is returned)
> * `EDGE264_NOFRAME` - no frame to output now (after `edge264_end_sequence` or `edge264_end_stream`: no frame left)
> * `EDGE264_BADPARAM` - `dec == NULL` or `out == NULL`

> ```c
> #define EDGE264_FRM_CONCEALED (1 << 0) // some macroblocks were concealed, or a view was missing
> #define EDGE264_FRM_MISSINGREF (1 << 1) // a reference list held a missing frame
> #define EDGE264_FRM_OUTOFORDER (1 << 2) // output after a frame with a higher display_order
> #define EDGE264_FRM_HASISLICE (1 << 3)
> #define EDGE264_FRM_HASPSLICE (1 << 4)
> #define EDGE264_FRM_HASBSLICE (1 << 5)
> #define EDGE264_FRM_INTERLACED (1 << 6) // top and bottom fields have different POCs
> #define EDGE264_FRM_TOPFIELDFIRST (1 << 7) // with INTERLACED, the top field comes first
> 
> typedef struct Edge264Frame {
> 	uint32_t frame_flags; // EDGE264_FRM_* flags
> 	uint32_t decode_order; // increasing with decode_nal calls
> 	int64_t display_order; // increasing with get_frame except when flagged OUTOFORDER
> 	const uint8_t *samples[3]; // Y/Cb/Cr planes
> 	const uint8_t *samples_mvc[3]; // second view with EDGE264_FMT_MVC
> 	void *frame_ref; // decode_nal arg from the frame's first accepted slice
> 	void *alloc_ref; // returned by alloc_cb for samples
> 	void *alloc_ref_mvc;
> 	Edge264Format fmt;
> 	uint8_t reserved[32]; // 0
> } Edge264Frame;
> ```

<code>void <b>edge264_discard_frames</b>(dec)</code>

> For use when seeking, discard all stored and pending frames, and interrupt all background processing. It returns without waiting for worker threads, so `nal_cb` may still give back some previous slices later. Parameter sets are kept, so decoding resumes with the next NALs sent.

<code>int <b>edge264_end_access_unit</b>(dec)</code>

> Emulates an Access Unit Delimiter NAL: end the current frame, so that a frame needing no reordering is output at once instead of when the next frame starts.

> Return codes (also for the next two functions):
> * `0` - success
> * `EDGE264_AVAILFRAME` - success, and `edge264_get_frame` has a frame to output
> * `EDGE264_BADPARAM` - `dec == NULL`

<code>int <b>edge264_end_sequence</b>(dec)</code>

> Emulates an End of Sequence NAL: end the current frame and make all remaining frames ready for output. All parameter sets are kept. New NALs may be sent right away, their frames come after. Calling it again returns `EDGE264_AVAILFRAME` until all frames are taken.

<code>int <b>edge264_end_stream</b>(dec)</code>

> Emulates an End of Stream NAL: same as End of Sequence, plus discards all parameter sets (useful with MVC to force reverting to 2D).

<code>void <b>edge264_close</b>(pdec)</code>

> Deallocate the entire decoding context, and unset the pointer.
> * `Edge264Decoder ** pdec` - pointer to a decoding context, initialized or not


# Programming techniques

edge264 carries a goal of experimenting modern programming techniques, to keep pushing performance and robustness as far as possible. These techniques were presented at [FOSDEM'24](https://fosdem.org/2024/schedule/event/fosdem-2024-2931-innovations-in-h-264-avc-software-decoding-architecture-and-optimization-of-a-block-based-video-decoder-to-reach-10-faster-speed-and-3x-code-reduction-over-the-state-of-the-art-/), [FOSDEM'25](https://fosdem.org/2025/schedule/event/fosdem-2025-5455-more-innovations-in-h-264-avc-software-decoding/) and [FOSDEM'26](https://fosdem.org/2026/schedule/event/ADXJMU-innovations-with-yaml-cabac-simd-in-h264-decoding/).

1. [Single internal header file](src/edge264_internal.h) - It contains all struct definitions, common constants and enums, SIMD aliases, inline functions and macros, and exported functions for each source file. To understand the code base you should look at this file first.
2. [Code blocks instead of functions](src/edge264_slice.c) - The main decoding loop is a forward pipeline designed as a DAG loosely resembling hardware decoders, with nodes being non-inlined functions and edges being tail calls. It helps share code branches wherever possible, thus reduces code size to help fit in L1 cache.
3. [Tree branching](src/edge264_intra.c) - Directional intra modes are implemented with a jump table to the leaves of a tree then unconditional jumps down to the trunk. It allows sharing the bottom code among directional modes, to reduce code size.
4. ~~Global context register - The pointer to the main structure holding context data is assigned to a register when supported by the compiler (GCC).~~ This technique was dropped as Clang eventually reached on-par performance, so there is little incentive to maintain this hack.
5. [Default neighboring values](src/edge264_internal.h) (search `unavail_mb`) - Tests for availability of neighbors are replaced with fake neighboring macroblocks around each frame. It reduces the number of conditional tests inside the main decoding loop, thus reduces code size and branch predictor pressure.
6. [Relative neighboring offsets](src/edge264_internal.h) (look for `A4x4_int8` and related variables) - Access to left/top macroblock values is done with direct offsets in memory instead of copying their values to a buffer beforehand. It helps to reduce the reads and writes in the main decoding loop.
7. [Parsing uneven block shapes](src/edge264_slice.c) (look at function `parse_P_sub_mb`) - Each Inter macroblock partitioning specified with mb_type and sub_mb_type is first converted to a bitmask, then iterated on set bits to fetch the correct number of reference indices and motion vectors. This helps to reduce code size and number of conditional blocks.
8. [Using vector extensions](src/edge264_internal.h) - GCC and Clang vector extensions are used along vector intrinsics to write more compact code. All intrinsics from Intel are aliased with shorter names, which also provides an enumeration of all SIMD instructions used in the decoder.
9. [Register-saturating SIMD](src/edge264_deblock.c) - Some critical SIMD algorithms use more simultaneous vectors than available registers, effectively saturating the register bank and generating stack spills on purpose. In some cases this is more efficient than splitting the algorithm into smaller bits, and has the additional benefit of scaling well with later CPUs.
10. [Piston cached bitstream reader](src/edge264_bitstream.c) - The bitstream bits are read in a size_t\[2\] intermediate cache with a trailing set bit to keep track of the number of cached bits, giving access to 32/64 bits per read from the cache, and allowing wide refills from memory.
11. [On-the-fly SIMD unescaping](src/edge264_bitstream.c) - The input bitstream is unescaped on the fly using vector code, avoiding a full preprocessing pass to remove escape sequences, and thus reducing memory reads/writes.
12. [Multiarch SIMD programming](src/edge264_internal.h) - Using vector extensions along with aliased intrinsics allows supporting Intel SSE, ARM NEON and WebAssembly SIMD (plus a generic Clang fallback) with mostly common code and few #if #else blocks, while keeping state-of-the-art performance for each architecture.
13. [The Structure of Arrays pattern](src/edge264_internal.h) - The frame buffer is stored with arrays for each distinct field rather than an array of structures, to express operations on frames with bitwise and vector operators (see [AoS and SoA](https://en.wikipedia.org/wiki/AoS_and_SoA)). The task buffer for multithreading also relies on it partially.
14. [Deferred error checking](src/edge264_headers.c) - Error detection is performed once in each type of NAL unit (search for `return` statements), by clamping all input values to their expected ranges, then expecting `rbsp_trailing_bit` afterwards (with _very high_ probability of catching an error if the stream is corrupted). This design choice is detailed in [A case about parsing errors](https://traffaillac.github.io/content/parsing.html).
15. [YAML logging output](src/edge264_headers.c) - The YAML format is used for logging, which makes debugging easier, enables reencoding (used for creation of custom bitstreams) and data analysis.
16. [CABAC decoding](src/edge264_bitstream.c) - The CABAC internal state is extended to use the full bit range of CPU registers, allowing less frequent renormalization trips to memory, and the batch-decoding of *bypass* bits with a hardware division.


# Contributing

Any help or message to give feedback on your context of use is welcome. Nowadays since AI tends to lack hindsight in bug fixes, the best way to report a bug or request a missing feature is to send a test stream. A test stream is either a YAML file to input to `tests/gen_avc.py` (`!template` anchors are supported for YAML compression) or a raw `264` file. You may send a PR with the new file(s) in the `tests` directory, they will be stripped to fit under 100ko while keeping the essential failing bit.

Be aware that since it is a solo project, pull requests are reviewed on a best-effort basis and may take weeks to months! Feel free to use your favorite LLM to fix locally before I can find time to review it.

<details>
<summary>List of tests that are not yet added and pending for the test suite</summary>

| General tests | Expected | Test files |
| --- | --- | --- |
| SEI/slice referencing an uninitialized SPS/PPS | 2 OK, 3 errors | missing-ps |
| Two non-ref frames with decreasing POC | All OK, any order | non-ref-dec-poc |
| Horizontal/vertical cropping leaving zero space | All OK, 1x1 frames | zero-cropping |
| IDR slice with frame_num>0 | All OK, clamped to 0 | pos-frame-num-idr |
| Two ref frames with the same frame_num but differing POC, then a third frame referencing both |  |  |
| Gap in frame_num while gaps_in_frame_num_value_allowed_flag=0 |  |  |
| Stream starting with non-IDR I frame |  |  |
| Stream starting with P/B frame |  |  |
| Ref slice with delta_pic_order_cnt_bottom=-2**31, then a second frame referencing it |  |  |
| Two frames A/B with intersecting top/bottom POC intervals in all possible intersections |  |  |
| A 32-bit POC overflow between 2 frames |  |  |
| A B-frame referencing frames with more than 2**16 POC diff |  |  |
| num_ref_idx_active>15 in SPS then no override in slice for L0 and L1 |  |  |
| A slice with more ref_pic_list_modifications than num_ref_idx_active/16 for L0 and L1 |  |  |
| A slice with ref_pic_list_modifications duplicating a ref then referencing the second one |  |  |
| A slice with insufficient ref frames with and without override of num_ref_idx_active for L0 and L1 |  |  |
| A modification of RefPicList[0/1] to a non-existing short/long term frame, then referencing it in mb |  |  |
| 33 IDR with long_term_reference_flag=0/1 while max_num_ref_frames=0 (8.2.5.1) |  |  |
| A new reference while max_num_ref_frames are already all long-term |  |  |
| All combinations of mmco on all non-existing/short/long refs, with at least twice each mmco |  |  |
| Two fields of the same frame being assigned different long-term frame indices then referenced |  |  |
| While all max_num_ref_frames are long-term, a ref_pic_list_modification that references all of them |  |  |
| An IDR picture with POC>0 |  |  |
| A picture with mmco=5 decoded after a picture with greater POC (8.2.1) |  |  |
| A current frame mmco'ed to long-term while all max_num_ref_frames are already long-term |  |  |
| A mmco marking a non-existing picture to long-term |  |  |
| All combinations of IntraNxNPredMode with A/B/C/D unavailability with asserts for out-of-bounds reads |  |  |
| A direct Inter reference from colPic that is not present in RefPicList0 |  |  |
| A residual block with all coeffs at maximum 32-bit values |  |  |
| Two slices of the same frame separated by a currPic reset (ex. AUD) |  |  |
| Two frames with the same POC yet differing TopFieldOrderCnt/BottomFieldOrderCnt |  |  |
| Differing mmcos on two slices of the same frame |  |  |
| Sending 2 IDR, then reaching the lowest possible POC, then getting all frames |  |  |
| Two slices with mmco=5 yet frame_num>0 (to make it look like a new frame) |  |  |
| POCs spaced by more than half max bits, such that relying on a stale prevPicOrderCnt yields wrong POC |  |  |
| Filling the DPB with 16 refs then setting max_num_ref_frames=1 and adding a new ref frame |  |  |
| A mid-GOP SPS lowering max_num_ref_frames below the number of long-term refs, then a gap in frame_num |  |  |
| Adding a frame cropping after decoding a frame | Crop should not apply retroactively |  |
| Making a Direct ref_pic be used after it has been unreferenced |  |  |
| poc_type=2 and non-ref frame followed by non-ref pic, and the opposite (7.4.2.1.1) |  |  |
| direct_8x8_inference_flag=1 with frame_mbs_only_flag=0 |  |  |
| checking that a gap in frame_num with poc_type==0 does not insert refs in B slices |  |  |
| A SPS changing frame format while currPic>=0 |  |  |
| A frame allocator putting pic/mb allocs at start/end of a page boundary |  |  |
| Two escape sequences in a single refill (ex. from a Picture timing SEI message) |  |  |
| All supported NAL types with wrong omission or insertion of trailing bit |  |  |

| Parameter sets tests | Expected | Test files |
| --- | --- | --- |
| Invalid profile_idc=0/255 |  |  |
| Highest level_idc=255 |  |  |
| All unsupported values of chroma_format_idc |  |  |
| All unsupported values of bit_depth_luma/chroma |  |  |
| qpprime_y_zero_transform_bypass_flag=1 |  |  |
| All scaling lists default/fallback rules and repeated values for all indices, with residual macroblock |  |  |
| log2_max_frame_num=4 and a frame referencing another with the same frame_num%4 |  |  |
| Every unsupported feature should return EDGE264_NOTSUP and log its reason in `nal_result` |  |  |

| CAVLC tests | Expected | Test files |
| --- | --- | --- |
| All valid total_zeros=0-8-prefix+3-bit-suffix for TotalCoeffs in [0;15] for 4x4 and 2x2 |  |  |
| Invalid total_zeros=31/63/127-prefix for TotalCoeffs in [0;15] for 4x4 and 2x2 |  |  |
| All valid coeff_token=0-14-prefix+4-bit-suffix for nC=0/2/4, and valid 6-bit-values for nC=8 |  |  |
| Invalid coeff_token=31/63/127-prefix for nC=0/2/4, and invalid 6-bit-values for nC=8 |  |  |
| All valid levelCode=25-prefix+suffixLength-bit-suffix for all values of suffixLength |  |  |
| All valid run_before for all values of zerosLeft<=7 |  |  |
| Invalid run_before=31/63/127 for zerosLeft=7 |  |  |
| Macroblock of maximal size for all values of mb_type |  |  |
| mb_qp_delta=-26/25 that overflows on both sides |  |  |
| All valid inferences of nC for all values of nA/nB=unavail/other-slice/0-16 |  |  |
| All coded_block_pattern=[0;47] for I and P/B slices |  |  |
| All combinations of intra_chroma_pred_mode and Intra4x4/8x8/16x16PredMode with A/B-unavailability |  |  |
| All values of mb_type+sub_mb_types for I/P/B with ref_idx/mvds different than values from B_Direct |  |  |
| mvd=[-32768/0/32767,-32768/0/32767] in a single 16x16 macroblock |  |  |
| TotalCoeff=16 for a Intra16x16 AC block |  |  |
| A residual block with run_length=14 making zerosLeft negative |  |  |

| CABAC tests | Expected | Test files |
| --- | --- | --- |
| Mixing CAVLC and CABAC in a same frame |  |  |
| Single slice with at least 8 cabac_zero_word |  |  |

| MVC tests | Expected | Test files |
| --- | --- | --- |
| All wrong combinations of non_idr_flag with nal_unit_type=1/5 and nal_ref_idc=0/1 |  |  |
| nal_unit_type=14 then filler unit then nal_unit_type=1/5 |  |  |
| 16 ref base views while non base are non-refs |  |  |
| An SSPS with num_views=1 |  |  |
| A non-base view with weighted_bipred_idc=2 |  |  |
| A non-base view with its base in RefPicList1[0] and direct_spatial_mv_pred_flag=0 (G.7.4.3) |  |  |
| A slice with num_ref_idx_l0_active>8 |  |  |
| svc_extension_flag=1 on a MVC stream |  |  |
| SSPS with additional_extension2_flag=1 and more trailing data |  |  |
| Gap in frame_num of 16 frames on both views |  |  |
| Specifying extra_frames=1 |  |  |

| Error recovery tests | Expected | Test files |
| --- | --- | --- |
| Tests to implement |  |  |
| A complete frame received twice |  |  |
| A slice of a frame received twice |  |  |
| Frame with correct and erroneous slice |  |  |
| All combinations erroneous/correct and all interval intersections on 2 slices |  |  |
| All failures of malloc |  |  |
| All (dis-)allowed bit positions at the end without rbsp_trailing_bit |  |  |

</details>


# Acknowledgements

Thanks to everyone who invested time and energy to report issues and send code, and to Jens Duttke and the contributors of [edge264-mvc](https://github.com/jens-duttke/edge264-mvc)!

Thanks to Netflix for supporting development of this work!

Thanks to Celticom / TVLabs for hosting the initial bootstrapping of this work and agreeing to open-source it!


# License

edge264 is distributed under the [BSD 3-Clause license](LICENSE_BSD.txt).
