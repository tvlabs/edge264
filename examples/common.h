/**
 * Code shared by the examples, unrelated to the use of edge264: structures of TS
 * and MP4 files, and output of frames in Y4M format or in a window with SDL2.
 */
#define _FILE_OFFSET_BITS 64
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
	#include <winsock2.h>
	#include <windows.h>
	#include <fcntl.h>
	#include <io.h>
	#define dlopen(name, flags) (void *)LoadLibraryA(name)
	#define dlsym(lib, name) (void *)GetProcAddress((HMODULE)lib, name)
#else
	#include <dlfcn.h>
#endif
#include "../edge264.h"

static inline void die(const char *msg) {
	fprintf(stderr, "%s\n", msg);
	exit(1);
}

// log_cb printing why NALs are ignored, and with EDGE264_SET_LOGSPS filling the array {numerator, denominator} in log_ctx with the frame rate
static inline void parse_log(void *log_ctx, const char *log) {
	unsigned *fps = log_ctx;
	const char *num = strstr(log, "time_scale: ");
	const char *den = strstr(log, "num_units_in_tick: ");
	if (num && den) {
		fps[0] = strtoul(num + 12, NULL, 10);
		fps[1] = strtoul(den + 19, NULL, 10) * 2; // ticks count fields
	}
	const char *error = strstr(log, "code: NOTSUP");
	if (error)
		fprintf(stderr, "NAL ignored: {%s", error);
}

// format_cb rejecting the formats that later versions may support, but not the examples
static inline void check_format(void *format_ctx, const Edge264Format *fmt) {
	if (fmt->chroma_format_idc != 1 || fmt->bit_depth != 8)
		die("Only 4:2:0 videos of 8 bits are supported");
}



/**
 * Packet of an MPEG-2 Transport Stream (ISO/IEC 13818-1)
 */
typedef struct TsPacket {
	uint8_t sync_byte; // 0x47
	uint8_t pid_high; // error:1, payload_unit_start:1, priority:1, PID:5
	uint8_t pid_low;
	uint8_t flags; // scrambling:2, has_adaptation_field:1, has_payload:1, continuity_counter:4
	uint8_t data[184];
} TsPacket;



/**
 * Boxes of an MP4 file (ISO/IEC 14496-12)
 */
typedef struct Box {
	const uint8_t *data;
	size_t size;
} Box;

static inline uint32_t be32(const uint8_t *p) {
	uint32_t x;
	memcpy(&x, p, 4);
	return __builtin_bswap32(x);
}

// i-th 32-bit word of a box, or 0 past its end
static inline uint32_t word(Box b, size_t i) {
	return i < b.size / 4 ? be32(b.data + i * 4) : 0;
}

// next box of a given type inside another, searching from an offset
static inline Box find(Box parent, size_t offset, const char *type) {
	while (offset + 8 <= parent.size) {
		size_t size = be32(parent.data + offset);
		if (size < 8 || size > parent.size - offset)
			break;
		if (memcmp(parent.data + offset + 4, type, 4) == 0)
			return (Box){parent.data + offset + 8, size - 8};
		offset += size;
	}
	return (Box){NULL, 0};
}

// load the box describing the whole file
static inline Box read_moov(FILE *f) {
	uint8_t h[16];
	while (fread(h, 8, 1, f) == 1) {
		uint64_t size = be32(h);
		int header = 8;
		if (size == 1 && fread(h + 8, 8, 1, f) == 1) { // 64-bit size
			size = (uint64_t)be32(h + 8) << 32 | be32(h + 12);
			header = 16;
		}
		if (size < header)
			break;
		if (memcmp(h + 4, "moov", 4) == 0) {
			uint8_t *data = malloc(size - header);
			if (data == NULL || fread(data, size - header, 1, f) != 1)
				break;
			return (Box){data, size - header};
		}
		fseeko(f, size - header, SEEK_CUR);
	}
	return (Box){NULL, 0};
}



/**
 * SDL2 is loaded at runtime, so that its headers and library aren't needed to
 * compile the examples.
 */
typedef union SDL_Event {
	uint32_t type;
	struct { uint32_t _[5]; int32_t sym; } key;
	uint8_t padding[128];
} SDL_Event;
#define SDL_FUNCTIONS(F) \
	F(int, SDL_Init, (uint32_t)) \
	F(void, SDL_Quit, (void)) \
	F(uint32_t, SDL_GetTicks, (void)) \
	F(void, SDL_Delay, (uint32_t)) \
	F(int, SDL_PollEvent, (SDL_Event *)) \
	F(void *, SDL_CreateWindow, (const char *, int, int, int, int, uint32_t)) \
	F(void, SDL_SetWindowSize, (void *, int, int)) \
	F(void *, SDL_CreateRenderer, (void *, int, uint32_t)) \
	F(int, SDL_RenderSetLogicalSize, (void *, int, int)) \
	F(void *, SDL_CreateTexture, (void *, uint32_t, int, int, int)) \
	F(void, SDL_DestroyTexture, (void *)) \
	F(int, SDL_UpdateYUVTexture, (void *, void *, const uint8_t *, int, const uint8_t *, int, const uint8_t *, int)) \
	F(int, SDL_RenderClear, (void *)) \
	F(int, SDL_RenderCopy, (void *, void *, void *, void *)) \
	F(void, SDL_RenderPresent, (void *))
#define SDL_DECLARE(ret, name, args) ret (*name) args;
#define SDL_LOAD(ret, name, args) \
	if ((out->name = (ret (*) args)dlsym(lib, #name)) == NULL) \
		die("Missing function " #name " in SDL2");

typedef struct Output {
	int display; // 0: write Y4M to standard output, 1: display in a window
	unsigned fps[2]; // numerator and denominator, for Y4M
	int width; // of the last frame
	int height;
	int64_t start; // SDL time of a frame at 0 ms
	void *window;
	void *renderer;
	void *texture;
	SDL_FUNCTIONS(SDL_DECLARE)
} Output;

static inline void load_SDL2(Output *out) {
	static const char *names[] = {"SDL2.dll", "libSDL2-2.0.so.0", "libSDL2.so", "libSDL2.dylib",
		"/opt/homebrew/lib/libSDL2.dylib", "/Library/Frameworks/SDL2.framework/SDL2"};
	void *lib = NULL;
	for (int i = 0; i < 6 && lib == NULL; i++)
		lib = dlopen(names[i], RTLD_NOW);
	if (lib == NULL)
		die("SDL2 is needed for display but was not found, see https://www.libsdl.org/");
	SDL_FUNCTIONS(SDL_LOAD)
	out->SDL_Init(0x20); // SDL_INIT_VIDEO
}



static inline void write_y4m(Output *out, const uint8_t *const samples[3], const Edge264Format *fmt) {
	if (out->width == 0) {
		#ifdef _WIN32
			_setmode(_fileno(stdout), _O_BINARY);
		#endif
		out->width = fmt->width;
		out->height = fmt->height;
		printf("YUV4MPEG2 W%d H%d F%u:%u Ip C420mpeg2\n", out->width, out->height, out->fps[0] ?: 25, out->fps[1] ?: 1);
	} else if (out->width != fmt->width || out->height != fmt->height) {
		die("Y4M does not support changes of frame size");
	}
	printf("FRAME\n");
	for (int i = 0; i < 3; i++) {
		for (int y = 0; y < (i ? fmt->height / 2 : fmt->height); y++)
			fwrite(samples[i] + y * (i ? fmt->stride_chroma : fmt->stride_luma), i ? fmt->width / 2 : fmt->width, 1, stdout);
	}
}

/**
 * Writes a frame to standard output, or displays it at time ms relative to the
 * others (now if negative). Returns -1/1 if the left/right arrow was pressed,
 * and exits the program when the window is closed.
 */
static inline int output_frame(Output *out, const uint8_t *const samples[3], const Edge264Format *fmt, int64_t ms) {
	if (!out->display) {
		write_y4m(out, samples, fmt);
		return 0;
	}
	
	// create or resize the window
	if (out->width != fmt->width || out->height != fmt->height) {
		out->width = fmt->width;
		out->height = fmt->height;
		int shift = fmt->width > 1920 || fmt->height > 1080;
		int width = fmt->width >> shift, height = fmt->height >> shift;
		if (out->window == NULL) {
			load_SDL2(out);
			out->start = INT64_MIN / 2; // reset below
			out->window = out->SDL_CreateWindow("edge264", 0x2FFF0000, 0x2FFF0000, width, height, 0x20); // centered, resizable
			out->renderer = out->SDL_CreateRenderer(out->window, -1, 4); // SDL_RENDERER_PRESENTVSYNC
		} else {
			out->SDL_SetWindowSize(out->window, width, height);
			out->SDL_DestroyTexture(out->texture);
		}
		out->SDL_RenderSetLogicalSize(out->renderer, fmt->width, fmt->height);
		out->texture = out->SDL_CreateTexture(out->renderer, 0x56555949, 1, fmt->width, fmt->height); // SDL_PIXELFORMAT_IYUV, SDL_TEXTUREACCESS_STREAMING
	}
	
	// wait for the time of the frame, starting over if timestamps jumped or input was late
	if (ms >= 0) {
		int64_t wait = out->start + ms - out->SDL_GetTicks();
		if (wait < -500 || wait > 5000)
			out->start = out->SDL_GetTicks() - ms;
		else if (wait > 0)
			out->SDL_Delay(wait);
	}
	out->SDL_UpdateYUVTexture(out->texture, NULL, samples[0], fmt->stride_luma, samples[1], fmt->stride_chroma, samples[2], fmt->stride_chroma);
	out->SDL_RenderClear(out->renderer);
	out->SDL_RenderCopy(out->renderer, out->texture, NULL, NULL);
	out->SDL_RenderPresent(out->renderer);
	
	int arrow = 0;
	for (SDL_Event e; out->SDL_PollEvent(&e); ) {
		int key = e.type == 0x300 ? e.key.sym : 0; // SDL_KEYDOWN
		if (e.type == 0x100 || key == 27) { // SDL_QUIT, Escape
			out->SDL_Quit();
			exit(0);
		}
		if (key == 0x40000050 || key == 0x4000004F) { // left, right
			arrow = key == 0x4000004F ? 1 : -1;
			out->start = INT64_MIN / 2;
		}
	}
	return arrow;
}
