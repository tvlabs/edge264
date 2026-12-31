#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
	#include <windows.h>
	#include <psapi.h>
	#define dlsym (void*)GetProcAddress
#else
	#include <dlfcn.h>
	#include <fcntl.h>
	#include <sys/mman.h>
	#include <sys/resource.h>
	#include <sys/stat.h>
	#include <sys/types.h>
	#include <unistd.h>
#endif
#include "edge264_internal.h"

#define COMPLETE -1 // local results of a file, besides the codes of edge264_decode_nal
#define FLAGGED -2



/**
 * Using SDL2 without dependency on header file and development library
 */
#define SDL_INIT_VIDEO 0x20
#define SDL_INIT_EVENTS 0x4000
#define SDL_WINDOWPOS_CENTERED 0x2FFF0000
#define SDL_WINDOW_SHOWN 0x4
#define SDL_WINDOW_BORDERLESS 0x10
#define SDL_RENDERER_ACCELERATED 0x2
#define SDL_RENDERER_PRESENTVSYNC 0x4
#define SDL_PIXELFORMAT_IYUV 0x56555949
#define SDL_TEXTUREACCESS_STREAMING 1
#define SDL_BLENDMODE_BLEND 0x1
#define SDL_QUIT 0x100
#define SDL_KEYDOWN 0x300
#define SDLK_ESCAPE 27
typedef struct SDL_Window SDL_Window;
typedef struct SDL_Renderer SDL_Renderer;
typedef struct SDL_Texture SDL_Texture;
typedef union SDL_Event {
	uint32_t type;
	struct {
		uint32_t _[4];
		struct {
			int _;
			int32_t sym;
		} keysym;
	} key;
	uint8_t padding[sizeof(void *) <= 8 ? 56 : sizeof(void *) == 16 ? 64 : 3 * sizeof(void *)];
} SDL_Event;
int (*SDL_Init)(uint32_t);
SDL_Window *(*SDL_CreateWindow)(const char *, int, int, int, int, uint32_t);
SDL_Renderer *(*SDL_CreateRenderer)(SDL_Window *, int, uint32_t);
void (*SDL_SetWindowSize)(SDL_Window *, int, int);
void (*SDL_SetWindowPosition)(SDL_Window *, int, int);
void (*SDL_DestroyTexture)(SDL_Texture *);
SDL_Texture *(*SDL_CreateTexture)(SDL_Renderer *, uint32_t, int, int, int);
int (*SDL_SetTextureBlendMode)(SDL_Texture *, int);
int (*SDL_SetTextureAlphaMod)(SDL_Texture *, uint8_t);
int (*SDL_UpdateYUVTexture)(SDL_Texture *, void *, const uint8_t *, int, const uint8_t *, int, const uint8_t *, int);
int (*SDL_RenderClear)(SDL_Renderer *);
int (*SDL_RenderCopy)(SDL_Renderer *, SDL_Texture *, void *, void *);
void (*SDL_RenderPresent)(SDL_Renderer *);
int (*SDL_PollEvent)(SDL_Event *);
void (*SDL_DestroyTexture)(SDL_Texture *);
void (*SDL_DestroyRenderer)(SDL_Renderer *);
void (*SDL_DestroyWindow)(SDL_Window *);
void (*SDL_Quit)(void);
static void *sdl2;

static int load_SDL2(void) {
	const char *lib;
	#if defined(__wasm__)
		printf("This program does not yet support SDL2 with WASM\n");
		return 1;
	#elif defined(_WIN32)
		sdl2 = LoadLibraryA(lib = "SDL2.dll");
	#else
		sdl2 = dlopen(lib = "/Library/Frameworks/SDL2.framework/SDL2", RTLD_NOW | RTLD_GLOBAL) ?:
			dlopen(lib = "libSDL2.dylib", RTLD_NOW | RTLD_GLOBAL) ?:
			dlopen(lib = "/opt/homebrew/lib/libSDL2.dylib", RTLD_NOW | RTLD_GLOBAL) ?:
			dlopen(lib = "SDL2.so", RTLD_NOW | RTLD_GLOBAL) ?:
			dlopen(lib = "libSDL2.so", RTLD_NOW | RTLD_GLOBAL) ?:
			dlopen(lib = "libSDL2-2.0.so.0", RTLD_NOW | RTLD_GLOBAL);
	#endif
	if (!sdl2) {
		printf("SDL2 is needed for display but not found, please download the library file at https://www.libsdl.org/ and place it in the current folder\n");
		return 1;
	}
	static const struct { const char *name; void **ptr; } funcs[] = {
		{"SDL_Init", (void **)&SDL_Init},
		{"SDL_CreateWindow", (void **)&SDL_CreateWindow},
		{"SDL_CreateRenderer", (void **)&SDL_CreateRenderer},
		{"SDL_SetWindowSize", (void **)&SDL_SetWindowSize},
		{"SDL_SetWindowPosition", (void **)&SDL_SetWindowPosition},
		{"SDL_CreateTexture", (void **)&SDL_CreateTexture},
		{"SDL_SetTextureBlendMode", (void **)&SDL_SetTextureBlendMode},
		{"SDL_SetTextureAlphaMod", (void **)&SDL_SetTextureAlphaMod},
		{"SDL_UpdateYUVTexture", (void **)&SDL_UpdateYUVTexture},
		{"SDL_RenderClear", (void **)&SDL_RenderClear},
		{"SDL_RenderCopy", (void **)&SDL_RenderCopy},
		{"SDL_RenderPresent", (void **)&SDL_RenderPresent},
		{"SDL_PollEvent", (void **)&SDL_PollEvent},
		{"SDL_DestroyTexture", (void **)&SDL_DestroyTexture},
		{"SDL_DestroyRenderer", (void **)&SDL_DestroyRenderer},
		{"SDL_DestroyWindow", (void **)&SDL_DestroyWindow},
		{"SDL_Quit", (void **)&SDL_Quit},
	};
	for (int i = 0; i < sizeof(funcs) / sizeof(*funcs); i++) {
		*funcs[i].ptr = dlsym(sdl2, funcs[i].name);
		if (*funcs[i].ptr == NULL) {
			printf("Missing function %s in %s\n", funcs[i].name, lib);
			return 1;
		}
	}
	return 0;
}

static void unload_SDL2(void) {
	#if defined(_WIN32)
		FreeLibrary(sdl2);
	#elif !defined(__wasm__)
		dlclose(sdl2);
	#endif
}



/**
 * Static variables and helper functions
 */
#define RESET  "\e[0m"
#define BOLD   "\e[1m"
#define RED    "\e[31m"
#define GREEN  "\e[32m"
#define YELLOW "\e[33m"
#define BLUE   "\e[34m"

static int display = 0;
static int print_failed = 0;
static int print_passed = 0;
static int print_unsupported = 0;
static int enable_yuv = 1;
static const char *moveup = "";
FILE *trace_file = NULL;
static void log_trace(void *f, const char *str) { fputs(str, f); }
static Edge264Settings s = {.n_threads = 1, .flags = EDGE264_SET_NONALCOPY};
static Edge264Frame out;
static const uint8_t *conf[2];
static SDL_Window *window;
static SDL_Renderer *renderer;
static SDL_Texture *texture0, *texture1;
static int width, height, mvc_display;
static int count_pass, count_unsup, count_fail, count_flag;

static int flt(const struct dirent *a) {
	char *ext = strrchr(a->d_name, '.');
	return ext != NULL && strcmp(ext, ".264") == 0;
}
static int cmp(const struct dirent **a, const struct dirent **b) {
	return -strcasecmp((*a)->d_name, (*b)->d_name);
}

#ifdef _WIN32
	static uint8_t *map_file(const char *path, uint64_t *size_out) {
		uint8_t *ptr = NULL;
		HANDLE hFile = CreateFileA(path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, NULL);
		if (hFile != INVALID_HANDLE_VALUE) {
			HANDLE hMapping = CreateFileMappingA(hFile, NULL, PAGE_READONLY, 0, 0, NULL);
			if (GetFileSizeEx(hFile, (LARGE_INTEGER *)size_out) && hMapping != NULL)
				ptr = MapViewOfFile(hMapping, FILE_MAP_READ, 0, 0, 0);
			CloseHandle(hMapping);
		}
		CloseHandle(hFile);
		return ptr;
	}
	#define unmap_file(ptr, size) UnmapViewOfFile(ptr)
#else
	static uint8_t *map_file(const char *path, uint64_t *size_out) {
		uint8_t *ptr = NULL;
		int fd = open(path, O_RDONLY);
		if (fd >= 0) {
			struct stat st;
			if (!fstat(fd, &st)) {
				*size_out = st.st_size;
				ptr = mmap(NULL, st.st_size, PROT_READ, MAP_SHARED, fd, 0);
			}
		}
		close(fd);
		return ptr;
	}
	#define unmap_file(ptr, size) munmap(ptr, size)
#endif



static int draw_frame()
{
	// create or resize the window if necessary
	int has_second_view = out.samples_mvc[0] != NULL;
	if (width != out.fmt.width || height != out.fmt.height || mvc_display != has_second_view) {
		width = out.fmt.width;
		height = out.fmt.height;
		mvc_display = has_second_view;
		if (window == NULL) {
			SDL_Init(SDL_INIT_VIDEO | SDL_INIT_EVENTS);
			window = SDL_CreateWindow("edge264_test", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, width, height, SDL_WINDOW_SHOWN | SDL_WINDOW_BORDERLESS);
			renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
		} else {
			SDL_SetWindowSize(window, width, height);
			SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
			SDL_DestroyTexture(texture0);
			SDL_DestroyTexture(texture1);
		}
		texture0 = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_IYUV, SDL_TEXTUREACCESS_STREAMING, width, height);
		texture1 = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_IYUV, SDL_TEXTUREACCESS_STREAMING, width, height);
		SDL_SetTextureBlendMode(texture1, SDL_BLENDMODE_BLEND);
		SDL_SetTextureAlphaMod(texture1, 128);
	}
	
	// upload the image to a texture and render!
	SDL_UpdateYUVTexture(texture0, NULL, out.samples[0], out.fmt.stride_luma, out.samples[1], out.fmt.stride_chroma, out.samples[2], out.fmt.stride_chroma);
	SDL_RenderClear(renderer);
	SDL_RenderCopy(renderer, texture0, NULL, NULL);
	if (mvc_display) {
		SDL_UpdateYUVTexture(texture1, NULL, out.samples_mvc[0], out.fmt.stride_luma, out.samples_mvc[1], out.fmt.stride_chroma, out.samples_mvc[2], out.fmt.stride_chroma);
		SDL_RenderCopy(renderer, texture1, NULL, NULL);
	}
	SDL_RenderPresent(renderer);
	
	// Is user closing the window?
	SDL_Event event;
	while (SDL_PollEvent(&event)) {
		if (event.type == SDL_QUIT ||
			(event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_ESCAPE)) {
			return 1;
		}
	}
	return 0;
}



static int check_frame()
{
	// check that the number of returned views is as expected
	if ((out.samples_mvc[0] != NULL) != (conf[1] != NULL)) {
		printf("Number of returned views (%d) does not match number of YUV files found (%d)\n", (out.samples_mvc[0] != NULL) + 1, (conf[1] != NULL) + 1);
		moveup = "";
		return -2;
	}
	
	// check that each macroblock matches the conformance buffer
	int cropt = out.fmt.crop_offsets[0];
	int cropr = out.fmt.crop_offsets[1];
	int cropb = out.fmt.crop_offsets[2];
	int cropl = out.fmt.crop_offsets[3];
	int pic_width_in_mbs = (cropl + out.fmt.width + cropr) >> 4;
	int pic_height_in_mbs = (cropt + out.fmt.height + cropb) >> 4;
	int depth = out.fmt.bit_depth > 8;
	int shiftX = out.fmt.chroma_format_idc < 3, shiftY = out.fmt.chroma_format_idc < 2;
	size_t size_Y = ((size_t)out.fmt.width << depth) * out.fmt.height;
	size_t size_C = ((size_t)out.fmt.width >> shiftX << depth) * (out.fmt.height >> shiftY);
	for (int view = 0; view < 2 && conf[view] != NULL; view += 1) {
		for (int row = 0; row < pic_height_in_mbs; row += 1) {
			for (int col = 0; col < pic_width_in_mbs; col += 1) {
				for (int iYCbCr = 0; iYCbCr < 3; iYCbCr++) {
					int stride = (iYCbCr == 0) ? out.fmt.stride_luma : out.fmt.stride_chroma;
					int sh_width = iYCbCr > 0 ? shiftX : 0;
					int sh_height = iYCbCr > 0 ? shiftY : 0;
					const uint8_t *p = (view ? out.samples_mvc : out.samples)[iYCbCr];
					const uint8_t *q = conf[view] +
						(iYCbCr > 0) * size_Y + (iYCbCr > 1) * size_C;
					int xl = maxs(col * 16 - cropl, 0) >> sh_width;
					int xr = mins(col * 16 - cropl + 16, out.fmt.width) >> sh_width;
					int invalid = 0;
					for (int y = maxs(row * 16 - cropt, 0) >> sh_height; xl < xr && y < mins(row * 16 - cropt + 16, out.fmt.height) >> sh_height; y++)
						invalid |= memcmp(p + y * stride + (xl << depth), q + y * (out.fmt.width >> sh_width << depth) + (xl << depth), (xr - xl) << depth);
					if (invalid) {
						printf("Erroneous macroblock (id %u, row %d, column %d, %s plane):\n",
							out.decode_order, row, col, (iYCbCr == 0) ? "Luma" : (iYCbCr == 1) ? "Cb" : "Cr");
						for (int y = (row * 16 - cropt) >> sh_height; y < (row * 16 - cropt + 16) >> sh_height; y++) {
							for (int x = (col * 16 - cropl) >> sh_width; x < (col * 16 - cropl + 16) >> sh_width; x++) {
								// FIXME 16 bit
								printf(y < 0 || y >= out.fmt.height >> sh_height || x < 0 || x >= out.fmt.width >> sh_width ? "    " :
									p[y * stride + x] == q[y * (out.fmt.width >> sh_width) + x] ? " %3d" :
									RED " %3d" RESET, p[y * stride + x]);
							}
							printf("\n");
						}
						printf("Expected macroblock:\n");
						for (int y = (row * 16 - cropt) >> sh_height; y < (row * 16 - cropt + 16) >> sh_height; y++) {
							for (int x = (col * 16 - cropl) >> sh_width; x < (col * 16 - cropl + 16) >> sh_width; x++) {
								printf(y < 0 || y >= out.fmt.height >> sh_height || x < 0 || x >= out.fmt.width >> sh_width ? "    " :
									" %3d", q[y * (out.fmt.width >> sh_width) + x]);
							}
							printf("\n");
						}
						moveup = "";
						return -2;
					}
				}
			}
		}
		conf[view] += size_Y + size_C * 2;
	}
	return 0;
}



static int decode_file(const char *name0)
{
	// process file names
	if (trace_file)
		fprintf(trace_file, "\n--- # %s\n", name0);
	int len = strrchr(name0, '.') - name0;
	if (strcmp(name0 + len + 1, "264") != 0)
		return 0;
	char name1[len + 5], name2[len + 7];
	snprintf(name1, sizeof(name1), "%.*s.yuv", len, name0);
	snprintf(name2, sizeof(name2), "%.*s.1.yuv", len, name0);
	
	// open and memory map all input files
	conf[0] = conf[1] = NULL;
	uint64_t s0 = 0, s1 = 0, s2 = 0;
	uint8_t *v0 = map_file(name0, &s0), *v1 = NULL, *v2 = NULL;
	if (enable_yuv) {
		v1 = map_file(name1, &s1); // no comparison if missing
		v2 = map_file(name2, &s2); // may fail for non-MVC streams
	}
	int quit = v0 == NULL;
	conf[0] = v1;
	conf[1] = v2;
	const uint8_t *nal = v0;
	const uint8_t *end0 = v0 ? v0 + s0 : NULL;
	const uint8_t *end1 = v1 ? v1 + s1 : NULL;
	
	// print the success counts
	if (!quit) {
		if (count_flag > 0)
			printf("%s%d " GREEN "PASS" RESET ", %d " YELLOW "UNSUPPORTED" RESET ", %d " RED "FAIL" RESET ", %d " BLUE "FLAGGED" RESET " (%s)\n", moveup, count_pass, count_unsup, count_fail, count_flag, name0);
		else
			printf("%s%d " GREEN "PASS" RESET ", %d " YELLOW "UNSUPPORTED" RESET ", %d " RED "FAIL" RESET " (%s)\n", moveup, count_pass, count_unsup, count_fail, name0);
		moveup = "\e[A\e[K";
		
		// decode the entire file and FAIL on any error
		Edge264Decoder *d;
		if (edge264_open(&d, &s)) {
			fprintf(stderr, "cannot open decoder\n");
			exit(1);
		}
		nal += edge264_find_start_code(nal, s0, 0) + 3; // skip the [0]001 delimiter
		size_t size = nal < end0 ? edge264_find_start_code(nal, end0 - nal, 0) : 0;
		int res = 0;
		while (res == 0 || res == EDGE264_AVAILFRAME || res == EDGE264_FULL) {
			if (nal < end0) {
				// may read up to the next 16-byte boundary after the NAL, which is safe but reported by AddressSanitizer on unpadded buffers
				res = edge264_decode_nal(d, nal, size, NULL, 0);
				if (res <= EDGE264_AVAILFRAME) {
					nal += size + 3;
					size = nal < end0 ? edge264_find_start_code(nal, end0 - nal, 0) : 0;
				}
			} else {
				res = edge264_end_stream(d) ?: COMPLETE; // EDGE264_AVAILFRAME until all frames are taken
			}
			if ((res == EDGE264_AVAILFRAME || res == EDGE264_FULL) && edge264_get_frame(d, &out) == 0) {
				if (conf[0] != NULL && check_frame()) {
					res = EDGE264_BADSTREAM;
				} else if (display && draw_frame()) {
					res = COMPLETE;
					quit = 1;
				}
			}
		}
		edge264_close(&d); // also stops all threads before unmapping the files
		if (res == COMPLETE && conf[0] != NULL && conf[0] != end1)
			res = EDGE264_BADSTREAM;
		
		// print the file that was decoded
		count_pass += res == COMPLETE;
		count_unsup += res == EDGE264_NOTSUP;
		count_fail += res == EDGE264_BADSTREAM;
		count_flag += res == FLAGGED;
		if (res == COMPLETE && print_passed) {
			printf("%s%s: " GREEN "PASS" RESET "\n", moveup, name0);
			moveup = "";
		} else if (res == EDGE264_NOTSUP && print_unsupported) {
			printf("%s%s: " YELLOW "UNSUPPORTED" RESET "\n", moveup, name0);
			moveup = "";
		} else if (res == EDGE264_BADSTREAM && print_failed) {
			printf("%s%s: " RED "FAIL" RESET "\n", moveup, name0);
			moveup = "";
		} else if (res == FLAGGED) {
			printf("%s%s: " BLUE "FLAGGED" RESET "\n", moveup, name0);
			moveup = "";
		}
	}
	
	// close everything
	unmap_file(v0, s0);
	unmap_file(v1, s1);
	unmap_file(v2, s2);
	return quit;
}



int main(int argc, char *argv[])
{
	// read command-line options
	const char *file_name = "conformance";
	int benchmark = 0;
	int help = 0;
	for (int i = 1; i < argc; i++) {
		if (argv[i][0] != '-') {
			file_name = argv[i];
		} else for (int j = 1; argv[i][j]; j++) {
			switch (argv[i][j]) {
				case 'b': benchmark = 1; break;
				case 'd': display = 1; break;
				case 'f': print_failed = 1; break;
				case 'm': s.n_threads = 0; break;
				case 'p': print_passed = 1; break;
				case 'u': print_unsupported = 1; break;
				case 'v': s.flags |= EDGE264_SET_LOGSEI | EDGE264_SET_LOGHEADERS | EDGE264_SET_LOGTIMINGS; break;
				case 'V': s.flags |= EDGE264_SET_LOGSEI | EDGE264_SET_LOGMBS | EDGE264_SET_LOGTIMINGS; s.n_threads = 1; break;
				case 'y': enable_yuv = 0; break;
				default: help = 1; break;
			}
		}
	}
	
	// print help if any argument was unknown
	if (help) {
		printf("Usage: " BOLD "%s [video.264|directory] [-hbdfmpuvVy]" RESET "\n"
			"Decodes a video or all videos inside a directory (./conformance by default),\n"
			"comparing their outputs with inferred YUV pairs (.yuv and .1.yuv extensions) if present.\n"
			"-h\tprint this help and exit\n"
			"-b\tbenchmark decoding time and memory usage\n"
			"-d\tenable display of the videos (requires SDL2)\n"
			"-f\tprint names of failed files in directory\n"
			"-m\tenable multi-threading\n"
			"-p\tprint names of passed files in directory\n"
			"-u\tprint names of unsupported files in directory\n"
			"-v\tenable output of headers to file trace.yaml (large)\n"
			"-V\tadd output of macroblocks to trace.yaml (very large, implies -vs)\n"
			"-y\tdisable comparison against YUV pairs\n"
			, argv[0]);
		return 0;
	}
	
	if (s.flags & EDGE264_SET_LOGSEI) {
		trace_file = fopen("trace.yaml", "w");
		setvbuf(trace_file, NULL, _IONBF, BUFSIZ);
		s.log_cb = log_trace;
		s.log_ctx = trace_file;
	}
	
	// load SDL2 if requested
	if (display && load_SDL2())
		return 1;
	
	struct timespec t0, t1;
	clock_gettime(CLOCK_MONOTONIC, &t0);
	
	// check if input is a directory by trying to move into it
	if (chdir(file_name) < 0) {
		decode_file(file_name);
	} else {
		#ifdef _WIN32
			DIR *dp;
			struct dirent *ep;
			dp = opendir(".");
			for (ep = readdir(dp); ep != NULL && decode_file(ep->d_name) == 0; ep = readdir(dp));
			closedir(dp);
		#else
			struct dirent **entries;
			int n = scandir(".", &entries, flt, cmp);
			while (--n >= 0 && !decode_file(entries[n]->d_name))
				free(entries[n]);
			free(entries);
		#endif
	}
	
	if (count_flag > 0)
		printf("%s%d " GREEN "PASS" RESET ", %d " YELLOW "UNSUPPORTED" RESET ", %d " RED "FAIL" RESET ", %d " BLUE "FLAGGED" RESET "\n", moveup, count_pass, count_unsup, count_fail, count_flag);
	else
		printf("%s%d " GREEN "PASS" RESET ", %d " YELLOW "UNSUPPORTED" RESET ", %d " RED "FAIL" RESET "\n", moveup, count_pass, count_unsup, count_fail);
	
	// close SDL if enabled
	if (display) {
		SDL_DestroyTexture(texture0);
		SDL_DestroyTexture(texture1);
		SDL_DestroyRenderer(renderer);
		SDL_DestroyWindow(window);
		SDL_Quit();
		unload_SDL2();
	}
	
	// closing information
	if (benchmark) {
		clock_gettime(CLOCK_MONOTONIC, &t1);
		int64_t time_msec = (int64_t)(t1.tv_sec - t0.tv_sec) * 1000 + (t1.tv_nsec - t0.tv_nsec) / 1000000;
		int64_t cpu_msec = 0;
		long mem_kb = 0;
		#if defined(_WIN32)
			HANDLE p = GetCurrentProcess();
			FILETIME c, e, k, u;
			GetProcessTimes(p, &c, &e, &k, &u);
			cpu_msec = ((int64_t)u.dwHighDateTime << 32 | u.dwLowDateTime) / 10000;
			PROCESS_MEMORY_COUNTERS m;
			GetProcessMemoryInfo(p, &m, sizeof(m));
			mem_kb = m.PeakPagefileUsage / 1000;
		#elif !defined(__wasm__)
			struct rusage rusage;
			getrusage(RUSAGE_SELF, &rusage);
			cpu_msec = (int64_t)rusage.ru_utime.tv_sec * 1000 + rusage.ru_utime.tv_usec / 1000;
			mem_kb = rusage.ru_maxrss / 1000;
		#endif
		printf("time: %.3lfs\nCPU: %.3lfs\nmemory: %.3lfMB\n", (double)time_msec / 1000, (double)cpu_msec / 1000, (double)mem_kb / 1000);
	}
	if (trace_file)
		fclose(trace_file);
	return 0;
}
