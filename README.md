# edge264

edge264 is an H.264/AVC cross-platform open-source decoder, focused on **speed** and **ease-of-use**.

It grew up as a research effort on new software engineering practices, most notably the use of C vector extensions to replace hand-crafted assembly. As such it is slowly but steadily progressing towards production-readiness, with a target 1.0 release and API-freeze on **29 January 2027** (see the [roadmap](#roadmap)).

![](README-benchmark.svg)

*Single-threaded benchmark computed by a median of 5 runs of [Big Buck Bunny test video](https://test-videos.co.uk/vids/bigbuckbunny/mp4/h264/1080/Big_Buck_Bunny_1080_10s_30MB.mp4), on GitHub-hosted runners with the latest OpenH264 and LibAVC and Ubuntu's FFmpeg (see [benchmarks.yml](.github/workflows/benchmarks.yml)).*


# Features

edge264 supports **Progressive High** and **MVC 3D** profiles, up to level 6.2. Until the 2026-11-20 milestone of the [roadmap](#roadmap), streams using constrained intra prediction or a `pic_parameter_set_id` above 3 are reported as unsupported.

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
| Constrained intra prediction | ✓ | ✓ | ✓ | ✓ | ✓ | 💡 1.0 |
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
| 2026-11-20 | Fixes for wrong output on valid streams; constrained intra prediction, PPS ids ≥ 4, tolerance of common encoder defects |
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

Target system support currently includes **macOS**, **Linux**, **Windows** and **WebAssembly**. Automated tests run on macOS, Linux and WebAssembly, and Windows CI is planned before 1.0.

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
./edge264_check -ky # optional, also compare frames to sibling .yuv files when present, and keep going after failures
make SANITIZE=address,undefined check # optional, with sanitizers
make validate CBMC=/path/to/cbmc # optional, formal proofs of selected functions (needs a fixed CBMC build such as https://github.com/traffaillac/cbmc)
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
	// no worker threads (multithreading is experimental), no logs, auto allocs
	Edge264Decoder *dec = edge264_alloc(0, NULL, NULL, 0, NULL, NULL, NULL);
	Edge264Frame frm;
	int res;
	do {
		const uint8_t *start_code = edge264_find_start_code(nal, end, 0);
		res = edge264_decode_NAL(dec, nal, start_code, NULL, NULL);
		while (!edge264_get_frame(dec, &frm, 0)) {
			for (int y = 0; y < frm.height_Y; y++)
				write(1, frm.samples[0] + y * frm.stride_Y, frm.width_Y);
			for (int y = 0; y < frm.height_C; y++)
				write(1, frm.samples[1] + y * frm.stride_C, frm.width_C);
			for (int y = 0; y < frm.height_C; y++)
				write(1, frm.samples[2] + y * frm.stride_C, frm.width_C);
		}
		if (res != ENOBUFS)
			nal = start_code < end ? start_code + 3 : end; // at the end, an empty NAL flushes all frames
	} while (res != ENODATA && res != EINVAL && res != ENOMEM); // skip unsupported or invalid NALs
	edge264_free(&dec);
	munmap(buf, st.st_size);
	close(fd);
	return 0;
}
```


# API reference

The API may still change before the 1.0 freeze (see the [roadmap](#roadmap)). Calls on a given decoder must not be made concurrently from several threads.

<code>const uint8_t * <b>edge264_find_start_code</b>(buf, end, four_byte)</code>

> Return a pointer to the next three or four byte (0)001 start code prefix, or `end` if not found.
> * `const uint8_t * buf` - first byte of buffer to search into
> * `const uint8_t * end` - first invalid byte past the buffer that stops the search
> * `int four_byte` - if 0 seek a 001 prefix, otherwise seek a 0001

<code>Edge264Decoder * <b>edge264_alloc</b>(n_threads, log_cb, log_arg, log_mbs, alloc_cb, free_cb, alloc_arg)</code>

> Allocate and initialize a decoding context.
> * `int n_threads` - number of background worker threads, with 0 to disable multithreading and -1 to detect the number of logical cores at runtime (multithreading is experimental until 1.0, use 0 for now)
> * `int (* log_cb)(const char * str, void * log_arg)` (`Edge264LogCb`) - if not NULL, a `fputs`-compatible function pointer that `edge264_decode_NAL` will call to log every header, SEI or macroblock (its return value is ignored), called from the same thread except for macroblocks in multithreaded decoding. It requires the library to be built with the `logs` variant, otherwise `edge264_alloc` will return NULL
> * `void * log_arg` - custom value passed to `log_cb`
> * `int log_mbs` - set to 1 to enable the logging of macroblocks
> * `void (* alloc_cb)(void ** samples, unsigned samples_size, void ** mbs, unsigned mbs_size, int errno_on_fail, void * alloc_arg)` (`Edge264AllocCb`) - if not NULL, a function pointer that `edge264_decode_NAL` will call (on the same thread) instead of malloc to request allocation of samples and macroblock buffers for a frame (`errno_on_fail` is ENOMEM for mandatory allocations, or ENOBUFS for allocations that may be skipped to save memory but reduce playback smoothness)
> * `void (* free_cb)(void * samples, void * mbs, void * alloc_arg)` (`Edge264FreeCb`) - if not NULL, a function pointer that `edge264_decode_NAL` and `edge264_free` will call (on the same thread) to free buffers allocated through `alloc_cb` (`alloc_cb` and `free_cb` are only used if both are non-NULL)
> * `void * alloc_arg` - custom value passed to `alloc_cb` and `free_cb`

<code>int <b>edge264_decode_NAL</b>(dec, buf, end, unref_cb, unref_arg)</code>

> Decode a single NAL unit of any type.
> * `Edge264Decoder * dec` - initialized decoding context
> * `const uint8_t * buf` - first byte of NAL unit (containing `nal_unit_type`)
> * `const uint8_t * end` - first byte past the buffer (passing `buf >= end` will make all buffered frames ready for output with `edge264_get_frame`)
> * `void (* unref_cb)(int ret, void * unref_arg)` (`Edge264UnrefCb`) - if not NULL, a function that may be called from another thread to signal the end of parsing and release the NAL buffer (a reference to the frame is kept only when `edge264_decode_NAL` returns `0`), with `ret` being the result after parsing the slice (`0`, or `EBADMSG` if it turned out to be invalid)
> * `void * unref_arg` - custom value that will be passed to `unref_cb`

> Return codes:
> * `0` - success
> * `ENOBUFS` - more frames should be consumed with `edge264_get_frame` before calling the function again with the same NAL
> * `ENOTSUP` - unsupported stream (decoding may proceed but could return zero frames)
> * `EBADMSG` - invalid stream (decoding may proceed but could show visual artefacts, if you can check with another decoder that the stream is actually flawless, please consider filing a bug report 🙏)
> * `EINVAL` - the function was called with `dec == NULL` or `buf == NULL`
> * `ENODATA` - the function was called with `buf >= end` and there are no frames left to output
> * `ENOMEM` - `malloc` (or `alloc_cb`) failed to allocate memory

> Note that MVC is enabled after receiving a "Subset sequence parameter set" NAL. Once enabled it can only be reverted to single-frame pictures by passing a "End of sequence" (`"\x6a"`) NAL to `edge264_decode_NAL`.

<code>int <b>edge264_get_frame</b>(dec, out, borrow)</code>

> Fetch the next frame ready for output.
> * `Edge264Decoder * dec` - initialized decoding context
> * `Edge264Frame *out` - a structure that will be filled with data for the frame returned
> * `int borrow` - if 0 the frame may be accessed until the next call to `edge264_decode_NAL`, otherwise the frame should be explicitly returned with `edge264_return_frame`. Note that access is not exclusive, it may be used concurrently as reference for other frames.

> Return codes are:
> * `0` on success (one frame is returned)
> * `EINVAL` if the function was called with `dec == NULL` or `out == NULL`
> * `ENOMSG` if there is no frame to output at the moment

> ```c
> typedef struct Edge264Frame {
> 	const uint8_t *samples[3]; // Y/Cb/Cr planes
> 	const uint8_t *samples_mvc[3]; // second view
> 	const uint8_t *mb_errors; // probabilities (0..100) for each macroblock to be erroneous, NULL if there are no errors, values are spaced by stride_mb in memory
> 	int8_t bit_depth_Y; // 8..14, samples are stored on 16 bits when above 8
> 	int8_t bit_depth_C;
> 	int16_t width_Y;
> 	int16_t width_C;
> 	int16_t height_Y;
> 	int16_t height_C;
> 	int16_t stride_Y;
> 	int16_t stride_C;
> 	int16_t stride_mb;
> 	uint32_t FrameId;
> 	uint32_t FrameId_mvc; // second view
> 	int16_t frame_crop_offsets[4]; // {top,right,bottom,left}, useful to derive the original frame with 16x16 macroblocks
> 	uintptr_t return_arg;
> 	int64_t display_poc; // monotonic display order (even across flushes), lower half is PicOrderCnt
> } Edge264Frame;
> ```

<code>void <b>edge264_return_frame</b>(dec, return_arg)</code>

> Give back ownership of the frame if it was borrowed from a previous call to `edge264_get_frame`.
> * `Edge264Decoder * dec` - initialized decoding context
> * `uintptr_t return_arg` - the value stored inside the frame to return

<code>void <b>edge264_flush</b>(dec)</code>

> For use when seeking, stop all background processing, flush all delayed frames while keeping them allocated, and clear the internal decoder state.
> * `Edge264Decoder * dec` - initialized decoding context

<code>void <b>edge264_free</b>(pdec)</code>

> Deallocate the entire decoding context, and unset the pointer.
> * `Edge264Decoder ** pdec` - pointer to a decoding context, initialized or not


# Programming techniques

I started edge264 to experiment on new programming techniques to improve performance and code size over existing decoders, and presented a few of these techniques at [FOSDEM'24](https://fosdem.org/2024/schedule/event/fosdem-2024-2931-innovations-in-h-264-avc-software-decoding-architecture-and-optimization-of-a-block-based-video-decoder-to-reach-10-faster-speed-and-3x-code-reduction-over-the-state-of-the-art-/), [FOSDEM'25](https://fosdem.org/2025/schedule/event/fosdem-2025-5455-more-innovations-in-h-264-avc-software-decoding/) and [FOSDEM'26](https://fosdem.org/2026/schedule/event/ADXJMU-innovations-with-yaml-cabac-simd-in-h264-decoding/).

1. [Single header file](src/edge264_internal.h) - It contains all struct definitions, common constants and enums, SIMD aliases, inline functions and macros, and exported functions for each source file. To understand the code base you should look at this file first.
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

Any help is welcome (bug reporting, bug fixing, new tests), although be aware that since it is a solo project, pull requests are reviewed on a best-effort basis and may take a few weeks!

Bug fixes should preferably provide test streams that can demonstrate fixing said bugs. These streams may be added to the test suite after stripping image content. Look into the [tests](tests/) directory for examples of custom bitstreams.

<details>
<summary>List of tests that I have added and plan to add to the test suite</summary>

| General tests | Expected | Test files |
| --- | --- | --- |
| All supported types of NAL units with/without logging | All OK | supp-nals |
| All unsupported types of NAL units with/without logging | All unsupp | unsupp-nals |
| Maximal header log-wise | All OK | max-logs |
| All conditions for detecting the start of a new frame or view, in any order of views but without interleaving their slices, AUDs, and access units each missing a different view (S5) | 1 error, check output order, consecutive IDR access units missing different views split only by an AUD | frame-detection |
| nal_ref_idc=0 on NAL types 5, 6, 7, 8, 9, 10, 11, 12 and 15 | All OK | nal-ref-idc-0 |
| All inference cases of scaling lists at SPS and PPS levels (Table 7-2) | All OK, check output samples | scaling-lists |
| Surrounding the CPB/frame buffers with protected memory | All OK | page-boundaries |
| SEI/slice referencing an uninitialized SPS/PPS | 1 OK, 4 errors | missing-ps |
| Two non-ref frames with decreasing POC | All OK, any order | non-ref-dec-poc |
| Horizontal/vertical cropping leaving zero space | All OK, 1x1 frames | zero-cropping |
| P/B slice with nal_unit_type=5 or max_num_ref_frames=0 | All OK, decoded as I slices (7.4.3) | no-refs-P-B-slice |
| A B slice without references after an I slice of the same frame | 1 error (the B slice is skipped), its macroblock concealed gray whatever the initial buffer contents | self-referencing-slice |
| A base-view P slice with modification_of_pic_nums_idc 5 (MVC only) after an I slice of the same frame | All OK, the idc clamped to 0, predicting from the previous frame rather than itself | reflist-view-idc-base |
| A base-view P slice moving a long-term reference while there is none, after an I slice of the same frame | All OK, falling back to the previous frame rather than itself | reflist-missing-lref |
| long_term_frame_idx=5 with max_num_ref_frames=0, then an SPS with 2 refs unmarking long_term_pic_num 0 | All OK, the index clamped to 0, check output samples | mmco-zero-max-refs |
| IDR slice with frame_num>0 | All OK, clamped to 0 | pos-frame-num-idr |
| A ref that must bump out higher POCs to enter DPB (C.4.5.2) | All OK, the late ref is dropped rather than output out of order | poc-out-of-order |
| MMCO5 in both views of an MVC stream, keeping views paired | All OK, 3 frame pairs | mvc-mmco5-pairing |
| Bumping process coverage | All OK, check output order | bumping |
| Bumping process coverage for MVC | All OK, check output order and pairing | bumping-mvc |
| Streams violating level limits (picture size, max_num_ref_frames, DPB size, reordering) | 1 unsupp, 2 errors, check output order | level-violations |
| A fuzzed stream with delta_pic_order_cnt_bottom near -2**31, a frame format change and self-referencing B frames, from edge264-mvc | 5 unsupp, 43 errors, no signed overflow nor read of uninitialized macroblocks | poc-overflow |
| A P slice with abs_diff_pic_num_minus1 = 2**31-1, from edge264-mvc | All OK, the value clamped to 0, no signed overflow | reflist-num-overflow |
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
| A P/B frame with zero references before or received with a gap in frame_num equal to max_ref_frames |  |  |
| A P/B frame referencing a non-existing/erroneous ref |  |  |
| A B frame with colPic set to a non-existing frame |  |  |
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
| An SEI message with payloadType 206, past the parsed types (logs variant) | All OK, no out-of-bounds read | sei-payloadtype-oob |
| A pic_timing SEI with a payload byte its parser does not read (logs variant) | All OK | sei-short-payload |
| Damaged NALs leaving the bit reader hundreds of MB past their end | 1 error, no overflow when counting the bits left | reader-overrun |

| Parameter sets tests | Expected | Test files |
| --- | --- | --- |
| Invalid profile_idc=0/255 |  |  |
| Highest level_idc=255 |  |  |
| All unsupported values of chroma_format_idc |  |  |
| All unsupported values of bit_depth_luma/chroma |  |  |
| qpprime_y_zero_transform_bypass_flag=1 |  |  |
| All scaling lists default/fallback rules and repeated values for all indices, with residual macroblock |  |  |
| log2_max_frame_num=4 and a frame referencing another with the same frame_num%4 |  |  |
| Every unsupported feature should return ENOTSUP and make a log containing a `# unsupported` line |  |  |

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
| An nal_unit_type=5 view paired with a non_idr_flag=0 P view, or a non_idr_flag=1 view | All OK, an IDR in either view starts a new GOP for both views, which keep pairing (E5) | bumping-mvc |
| Missing a base or non-base view | All OK, the other view is output alone (E1, E2), in POC order even when the views bump at different times (E8), and an IDR access unit missing either view keeps the next ones paired (E9a, E9b) | bumping-mvc |
| Receiving an SSPS yet only base views then |  |  |
| 16 ref base views while non base are non-refs |  |  |
| An SSPS with different pic_width_in_mbs/pic_height_in_mbs/chroma_format_idc than its SPS |  |  |
| An SSPS with num_views=1 |  |  |
| A non-base view with weighted_bipred_idc=2 |  |  |
| A non-base view with its base in RefPicList1[0] and direct_spatial_mv_pred_flag=0 (G.7.4.3) |  |  |
| A slice with num_ref_idx_l0_active>8 |  |  |
| svc_extension_flag=1 on a MVC stream |  |  |
| SSPS with additional_extension2_flag=1 and more trailing data |  |  |
| Gap in frame_num of 16 frames on both views |  |  |
| Specifying extra_frames=1 |  |  |
| Receiving a non-base view before its base | All OK, views paired (E3) | bumping-mvc |
| A stream sending non-base views after a few frames have been output | All OK, views paired once both are present (X5) | bumping-mvc |
| Two views with differing mmco5 | All OK, mmco5 applies to both views, which keep pairing (E6) | bumping-mvc |
| mmco5 in the base view with a non-reference non-base view, then an access unit missing the non-base view | All OK, check output samples | mvc-mmco5-absent-view |
| An SSPS and non-base P slices without any SPS or base view | 18 errors (P slices without references are skipped), 1 frame of a gray base view and a gray non-base view | mvc-baseless-dependent |
| 400 SSPS cut short by 3 bytes | 400 errors, without looping on the counts of the MVC extension | subset-sps-truncated |
| An SSPS with 150 operation points whose header log exceeds the log buffer (logs variant), from edge264-mvc | 1 unsupp, no write past the log buffer | long-subset-sps |
| A base view bumping 16 references at once while the non-base view keeps 16 frames unbumped | All OK, 40 pairs in POC order without livelock | mvc-unpaired-livelock |
| Both views with 16 references and a reordering depth of 16 | All OK, 54 pairs in POC order | two-view-storage |
| A GOP16 hierarchical-B pyramid signalling 16 references per view, from edge264-mvc (JMVC) | All OK, 32 pairs, references capped at 8 per view | mvc-gop16-dpb-cabac, mvc-gop16-dpb-cavlc |
| Non-base B slices in spatial direct mode with the inter-view reference in RefPicList1[0], from edge264-mvc (JMVC) | All OK, 9 pairs matching JMVC, colZeroFlag staying 0 (G.8.4) | interview-colocated |
| A non-base B slice with a single temporal reference, from edge264-mvc | All OK, 2 pairs, RefPicList1[0] staying temporal since the inter-view reference is appended after the RefPicList1 swap (G.8.2) | mvc-interview-reflist |
| Short IDR sequences with a 4-bit POC, two consecutive IDR access units having identical headers, from edge264-mvc (3D Blu-ray menu replica) | All OK, 320 pairs, the return to the base view starting the second IDR access unit (G.7.4.1.2.4) | mvc-same-poc-pairing |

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
