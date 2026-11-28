#!/usr/bin/env python3
"""
Decoding speed benchmark of edge264 commits, to test and validate optimizations.

  bench.py corpus [--only ID,..] [--mvc FILE] [--yes]
      Download the needed source frames and encode STREAMS into bench/corpus/
      (bench/ moves with EDGE264_BENCH_DIR).
  bench.py run REV [REV ...] [--set representative|stress|all] [--streams ID,..]
                 [--minutes M] [--precision PCT] [--make-args "..."]
      Build each revision ("." for the working tree), check that outputs match, then
      time them in interleaved rounds until precise enough or out of time (default
      5 min per revision). The first revision is the baseline; a single one gives
      absolute speeds; "run HEAD HEAD" shows the noise floor.
  bench.py report RESULTS.json
      Print a saved report again.

Corpus: lossless Xiph.org sources (whose terms allow sharing, listed in ATTRIBUTION.txt)
encoded with the settings of common real-world uses of H.264, about 1 s of decoding each.
The "representative" set is weighted by estimated real-world share and drives decisions,
the "stress" set isolates one feature per stream. x264 runs single-threaded to give the
same bitstreams on any machine; VideoToolbox streams do not, so share the built corpus.

Method: each round runs every stream once per revision in random order, so that drifts
(thermal, load) hit all revisions alike. Timings are the thread CPU time inside edge264
calls (bench-harness.c, file preloaded). A change is the mean of per-round paired
log-ratios against the baseline, weighted over the representative set, with 95% bootstrap
confidence intervals over rounds.
"""
import argparse, concurrent.futures, datetime, hashlib, json, math, os, platform, random, re, shutil, subprocess, sys, time, urllib.request

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SCRIPTS)
DATA = os.environ.get("EDGE264_BENCH_DIR", os.path.join(REPO, "bench"))
CORPUS = os.path.join(DATA, "corpus")
HARNESS_CFLAGS = ["-O2", "-std=gnu11", "-flax-vector-conversions", "-Wno-override-init", "-march=native"]


BASE_URL = "https://media.xiph.org/"
TUM = "Technische Universitaet Muenchen test sequence, 'Restrictions of use: No restrictions, Copyright: No Copyright' (ReadMe_1080p.txt)"
SVT = "SVT test sequence published by VQEG, 'may be redistributed non-commercially' (media.xiph.org/svt/README.txt)"
SOURCES = {
	"tractor": {"title": "tractor (TUM)", "y4m": "video/derf/y4m/tractor_1080p25.y4m", "terms": TUM},
	"rush_hour": {"title": "rush_hour (TUM)", "y4m": "video/derf/y4m/rush_hour_1080p25.y4m", "terms": TUM},
	"riverbed": {"title": "riverbed (TUM)", "y4m": "video/derf/y4m/riverbed_1080p25.y4m", "terms": TUM},
	"crowd_run": {"title": "crowd_run (SVT)", "y4m": "video/derf/y4m/crowd_run_1080p50.y4m", "terms": SVT},
	"in_to_tree": {"title": "in_to_tree (SVT)", "y4m": "video/derf/y4m/in_to_tree_420_720p50.y4m", "terms": SVT},
	"ducks": {"title": "ducks_take_off (SVT)", "y4m": "video/derf/y4m/ducks_take_off_420_720p50.y4m", "terms": SVT},
	"old_town_4k": {"title": "old_town_cross (SVT)", "y4m": "video/derf/y4m/old_town_cross_2160p50.y4m", "terms": SVT},
	"park_joy_4k": {"title": "park_joy (SVT)", "y4m": "video/derf/y4m/park_joy_2160p50.y4m", "terms": SVT},
	"dinner": {"title": "dinner (hdgreetings.com)", "y4m": "video/derf/y4m/dinner_1080p30.y4m", "terms": "from hdgreetings.com via the Xiph.org derf collection, 'believed to be freely redistributable' (no license text found)"},
	"fourpeople": {"title": "FourPeople (Vidyo)", "y4m": "video/derf/y4m/FourPeople_1280x720_60.y4m", "terms": "labeled 'public domain' by the Xiph.org derf collection"},
	"gtav": {"title": "GTAV (Twitch)", "y4m": "video/derf/twitch/y4m/GTAV.y4m", "terms": "'These video game recordings are placed in the public domain. The recordings may contain copyrighted work which can only be used in compliance with fair use.' (video/derf/twitch/copyright.txt)"},
	"tos": {"title": "Tears of Steel", "pattern": "tearsofsteel/tearsofsteel-1080-png/graded_edit_final_%05d.png", "sums": "tearsofsteel/tearsofsteel-1080-png/SHA256SUMS.txt", "fps": "24", "terms": "(CC) Blender Foundation | mango.blender.org, Creative Commons Attribution 3.0 (https://creativecommons.org/licenses/by/3.0/)"},
	"bbb": {"title": "Big Buck Bunny", "pattern": "BBB/BBB-1080-png/big_buck_bunny_%05d.png", "sums": "BBB/BBB-1080-png/SHA256SUMS.txt", "fps": "24", "terms": "(c) copyright 2008, Blender Foundation | www.bigbuckbunny.org, Creative Commons Attribution 3.0 (https://creativecommons.org/licenses/by/3.0/)"},
}
STREAMS = [
	{"id": "vod-1080p-natural", "set": "representative", "weight": 12, "use": "VOD and web video at 1080p (streaming services, YouTube-style ladders, social media): High profile, CABAC, 3 B-frames with pyramid, weighted P, 8x8 transform, 2 s GOP, capped CRF around 5 Mbps, on live action with a moving camera", "source": "tractor", "start": 0, "frames": 240, "encoder": "x264", "args": ["--preset", "slow", "--profile", "high", "--level", "4.0", "--crf", "23", "--vbv-maxrate", "6000", "--vbv-bufsize", "12000", "--keyint", "50"]},
	{"id": "vod-1080p-film", "set": "representative", "weight": 6, "use": "Same VOD settings on a film at its 1920x800 scope size, as streaming services serve them", "source": "tos", "start": 1000, "frames": 240, "encoder": "x264", "args": ["--preset", "slow", "--profile", "high", "--level", "4.0", "--crf", "23", "--vbv-maxrate", "6000", "--vbv-bufsize", "12000", "--keyint", "48"]},
	{"id": "vod-1080p-action", "set": "representative", "weight": 7, "use": "Same VOD settings on hard content (high motion and detail), where the rate cap leaves many coefficients", "source": "crowd_run", "start": 0, "frames": 150, "encoder": "x264", "args": ["--preset", "slow", "--profile", "high", "--level", "4.2", "--crf", "23", "--vbv-maxrate", "6000", "--vbv-bufsize", "12000", "--keyint", "100"]},
	{"id": "vod-1080p-animation", "set": "representative", "weight": 10, "use": "Animation at 1080p (flat areas, many skipped blocks), VOD settings", "source": "bbb", "start": 3000, "frames": 240, "encoder": "x264", "args": ["--preset", "slow", "--profile", "high", "--level", "4.0", "--crf", "23", "--vbv-maxrate", "6000", "--vbv-bufsize", "12000", "--keyint", "48"]},
	{"id": "vod-720p", "set": "representative", "weight": 10, "use": "720p rendition of adaptive streaming ladders, around 2.5 Mbps", "source": "in_to_tree", "start": 0, "frames": 400, "encoder": "x264", "args": ["--preset", "medium", "--profile", "high", "--level", "3.2", "--crf", "23", "--vbv-maxrate", "3000", "--vbv-bufsize", "6000", "--keyint", "100"]},
	{"id": "mobile-360p", "set": "representative", "weight": 5, "use": "Low rungs of streaming ladders and mobile video: 640x360 Main profile (no 8x8 transform), under 1 Mbps, where per-macroblock and per-frame overheads dominate", "source": "ducks", "start": 0, "frames": 500, "filter": "scale=640:360:flags=lanczos", "encoder": "x264", "args": ["--preset", "medium", "--profile", "main", "--level", "3.0", "--crf", "24", "--vbv-maxrate", "800", "--vbv-bufsize", "1600", "--keyint", "100"]},
	{"id": "vod-2160p", "set": "representative", "weight": 8, "use": "4K H.264 streaming and downloads: High profile level 5.1, about 20 Mbps", "source": "old_town_4k", "start": 0, "frames": 80, "encoder": "x264", "args": ["--preset", "slow", "--profile", "high", "--level", "5.1", "--crf", "22", "--vbv-maxrate", "20000", "--vbv-bufsize", "40000", "--keyint", "100"]},
	{"id": "live-1080p60-game", "set": "representative", "weight": 10, "use": "Live streaming of games (Twitch/OBS defaults): x264 veryfast, CBR 6 Mbps, 2 B-frames, 1 reference, 2 s keyframe interval", "source": "gtav", "start": 0, "frames": 240, "encoder": "x264", "args": ["--preset", "veryfast", "--profile", "high", "--level", "4.2", "--bitrate", "6000", "--vbv-maxrate", "6000", "--vbv-bufsize", "6000", "--nal-hrd", "cbr", "--keyint", "120", "--bframes", "2"]},
	{"id": "camera-1080p30", "set": "representative", "weight": 10, "use": "Phone and camera recordings at 1080p30 (hardware encoder, High profile, no B-frames, about 17 Mbps)", "source": "dinner", "start": 0, "frames": 200, "encoder": "videotoolbox", "args": ["-profile:v", "high", "-b:v", "17M", "-bf", "0", "-g", "30"], "fallback": ["--preset", "veryfast", "--profile", "high", "--bframes", "0", "--bitrate", "17000", "--vbv-maxrate", "20000", "--vbv-bufsize", "20000", "--keyint", "30"]},
	{"id": "camera-2160p30", "set": "representative", "weight": 5, "use": "Phone and camera recordings at 4K30 (hardware encoder, High profile, no B-frames, about 45 Mbps)", "source": "park_joy_4k", "start": 0, "frames": 60, "fps": "30", "encoder": "videotoolbox", "args": ["-profile:v", "high", "-b:v", "45M", "-bf", "0", "-g", "30"], "fallback": ["--preset", "veryfast", "--profile", "high", "--bframes", "0", "--bitrate", "45000", "--vbv-maxrate", "50000", "--vbv-bufsize", "50000", "--keyint", "30"]},
	{"id": "videoconf-720p", "set": "representative", "weight": 7, "use": "Video calls (WebRTC Constrained Baseline): CAVLC, no B-frames, 1 reference, 720p30 at 1.5 Mbps", "source": "fourpeople", "start": 0, "frames": 600, "filter": "fps=30", "encoder": "x264", "args": ["--preset", "veryfast", "--tune", "zerolatency", "--profile", "baseline", "--level", "3.1", "--bitrate", "1500", "--vbv-maxrate", "1500", "--vbv-bufsize", "1500", "--keyint", "300", "--ref", "1"]},
	{"id": "surveillance-1080p", "set": "representative", "weight": 5, "use": "Security cameras: fixed camera on traffic, High profile without B-frames, 1 reference, 2 Mbps", "source": "rush_hour", "start": 0, "frames": 300, "encoder": "x264", "args": ["--preset", "faster", "--profile", "high", "--level", "4.0", "--bframes", "0", "--ref", "1", "--bitrate", "2000", "--vbv-maxrate", "2000", "--vbv-bufsize", "4000", "--keyint", "50"]},
	{"id": "bluray-1080p24", "set": "representative", "weight": 5, "use": "Blu-ray and high-quality downloads: scope film letterboxed in 1920x1080, Blu-ray compatible x264 at 25 Mbps, 4 slices, strict B-pyramid, open GOP", "source": "tos", "start": 6500, "frames": 150, "fps": "24000/1001", "filter": "pad=1920:1080:0:140", "encoder": "x264", "args": ["--preset", "slow", "--tune", "film", "--bluray-compat", "--level", "4.1", "--bitrate", "25000", "--vbv-maxrate", "40000", "--vbv-bufsize", "30000", "--keyint", "24", "--slices", "4", "--b-pyramid", "strict", "--open-gop", "--bframes", "3", "--ref", "4", "--sar", "1:1"]},
	{"id": "intra-1080p", "set": "stress", "weight": 0, "use": "Intra-only at high quality (editing, I-frame bursts): intra prediction, residuals and CABAC", "source": "crowd_run", "start": 0, "frames": 50, "encoder": "x264", "args": ["--preset", "medium", "--keyint", "1", "--crf", "16"]},
	{"id": "cavlc-1080p", "set": "stress", "weight": 0, "use": "CAVLC at 1080p with the High profile tools", "source": "tractor", "start": 0, "frames": 180, "encoder": "x264", "args": ["--preset", "medium", "--no-cabac", "--crf", "20", "--keyint", "50"]},
	{"id": "highrate-1080p", "set": "stress", "weight": 0, "use": "Very high bitrate (above 100 Mbps, 'very hard to code' riverbed): bitstream parsing and residual decoding throughput", "source": "riverbed", "start": 0, "frames": 60, "encoder": "x264", "args": ["--preset", "fast", "--crf", "10", "--keyint", "50"]},
	{"id": "fades-weighted", "set": "stress", "weight": 0, "use": "Fades with explicit weighted prediction in P and B pictures", "source": "rush_hour", "start": 300, "frames": 150, "filter": "fade=t=in:st=0:d=2,fade=t=out:st=4:d=2", "encoder": "x264", "args": ["--preset", "slow", "--weightp", "2", "--crf", "22", "--keyint", "250"]},
	{"id": "no-deblock", "set": "stress", "weight": 0, "use": "Deblocking disabled, to separate the loop filter from the rest of decoding", "source": "tractor", "start": 0, "frames": 240, "encoder": "x264", "args": ["--preset", "medium", "--no-deblock", "--crf", "23", "--keyint", "50"]},
	{"id": "refs16-temporal", "set": "stress", "weight": 0, "use": "16 references, 8 B-frames with pyramid and temporal direct prediction (reference cache pressure)", "source": "bbb", "start": 3000, "frames": 240, "encoder": "x264", "args": ["--preset", "slow", "--ref", "16", "--bframes", "8", "--b-pyramid", "normal", "--direct", "temporal", "--crf", "23", "--keyint", "250"]},
	{"id": "slices-8", "set": "stress", "weight": 0, "use": "8 slices per picture (hardware and broadcast encoders), at 720p", "source": "in_to_tree", "start": 0, "frames": 400, "encoder": "x264", "args": ["--preset", "medium", "--slices", "8", "--crf", "23", "--keyint", "100"]},
	{"id": "mvc-bluray", "set": "stress", "weight": 0, "use": "Stereo 3D Blu-ray (MVC, 2 views). No free MVC encoder exists, so this one is cut from a local capture given with --mvc, and cannot be published", "local": "mvc", "max_bytes": 20000000},
]



def sh(cmd, **kw):
	return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout.strip()


def tool_version(cmd):
	try:
		out = subprocess.run(cmd, capture_output=True, text=True)
		return (out.stdout or out.stderr).strip().split("\n")[0]
	except FileNotFoundError:
		return None


def cpu_name():
	if sys.platform == "darwin":
		return sh(["sysctl", "-n", "machdep.cpu.brand_string"])
	try:
		return next(l.split(":", 1)[1].strip() for l in open("/proc/cpuinfo") if l.startswith(("model name", "Model")))
	except (OSError, StopIteration):
		return platform.processor()



# ------------------------------------------------------------------------------
# corpus
# ------------------------------------------------------------------------------

def http_get(url, headers={}):
	req = urllib.request.Request(url, headers={"User-Agent": "edge264-bench", **headers})
	for attempt in range(4):
		try:
			with urllib.request.urlopen(req, timeout=60) as r:
				if "Range" in headers and r.status != 206:
					sys.exit(f"{url}: the server ignored a range request, refusing to download the whole file")
				return r.read()
		except OSError as e:
			if attempt == 3:
				raise
			time.sleep(2 ** attempt)


def cut_annexb(src, max_bytes, out):
	"""Copy src up to the last access unit start before max_bytes."""
	with open(src, "rb") as f:
		data = f.read(max_bytes + 4)
	cut = len(data)
	for m in re.finditer(b"\x00\x00\x01", data):
		if m.end() < len(data) and data[m.end()] & 31 in (9, 7, 5) and m.start() > 0:
			cut = m.start() - (data[m.start() - 1] == 0)
	with open(out, "wb") as f:
		f.write(data[:cut])


def y4m_frame_size(header):
	fields = dict((f[0], f[1:]) for f in header.split()[1:])
	c = fields.get("C", "420")
	if not c.startswith("420") or "p" in c:
		sys.exit(f"unsupported Y4M colorspace C{c} (8-bit 4:2:0 only)")
	return 6 + int(fields["W"]) * int(fields["H"]) * 3 // 2


def fetch_y4m(url, start, frames, out):
	"""Download frames [start, start+frames) of a remote Y4M with range requests."""
	head = http_get(url, {"Range": "bytes=0-4095"})
	header = head[:head.index(b"\n")].decode()
	fsize = y4m_frame_size(header)
	if head[len(header) + 1:len(header) + 7] != b"FRAME\n":
		sys.exit(f"{url}: unexpected frame header")
	lo = len(header) + 1 + start * fsize
	with open(out + ".part", "wb") as f:
		f.write(header.encode() + b"\n")
		chunk = max(1, (64 << 20) // fsize)
		for i in range(0, frames, chunk):
			n = min(chunk, frames - i)
			data = http_get(url, {"Range": f"bytes={lo + i * fsize}-{lo + (i + n) * fsize - 1}"})
			if len(data) != n * fsize or any(data[k * fsize:k * fsize + 6] != b"FRAME\n" for k in range(n)):
				sys.exit(f"{url}: truncated or misaligned frames (the server may ignore range requests)")
			f.write(data)
			print(f"\r  {i + n}/{frames} frames", end="", flush=True)
	print()
	os.replace(out + ".part", out)


def build_corpus(args):
	sources, base = SOURCES, BASE_URL
	streams = [s for s in STREAMS if not args.only or s["id"] in args.only.split(",")]
	for tool in ("ffmpeg", "ffprobe", "x264"):
		if not shutil.which(tool):
			sys.exit(f"{tool} not found in PATH")
	has_vt = "h264_videotoolbox" in subprocess.run(["ffmpeg", "-hide_banner", "-encoders"], capture_output=True, text=True).stdout
	
	# frame ranges over all streams, so that Y4M downloads are reused
	needed, ranges = {}, {}
	for s in STREAMS:
		if "source" in s:
			k = s["source"]
			lo, hi = ranges.get(k, (s["start"], s["start"] + s["frames"]))
			ranges[k] = (min(lo, s["start"]), max(hi, s["start"] + s["frames"]))
			if s in streams:
				needed.setdefault(k, set()).update(range(s["start"], s["start"] + s["frames"]))
	def y4m_path(k):
		return os.path.join(DATA, "sources", f"{k}@{ranges[k][0]}+{ranges[k][1] - ranges[k][0]}.y4m")
	def frame_path(k, n):
		return os.path.join(DATA, "sources", k, os.path.basename(sources[k]["pattern"] % n))
	todo_y4m = [k for k in needed if "y4m" in sources[k] and not os.path.exists(y4m_path(k))]
	todo_img = [(k, n) for k in needed if "pattern" in sources[k] for n in sorted(needed[k]) if not os.path.exists(frame_path(k, n))]
	
	# ask before downloading
	total = 0
	for k in todo_y4m:
		size = (ranges[k][1] - ranges[k][0]) * y4m_frame_size(http_get(base + sources[k]["y4m"], {"Range": "bytes=0-4095"}).split(b"\n")[0].decode())
		total += size
		print(f"  {sources[k]['title']:28s} frames {ranges[k][0]}-{ranges[k][1] - 1}, {size / 1e9:.2f} GB")
	for k in {k for k, _ in todo_img}:
		n = sum(1 for kk, _ in todo_img if kk == k)
		req = urllib.request.Request(base + sources[k]["pattern"] % min(needed[k]), method="HEAD", headers={"User-Agent": "edge264-bench"})
		size = n * int(urllib.request.urlopen(req, timeout=60).headers["Content-Length"])
		total += size
		print(f"  {sources[k]['title']:28s} {n} frames, about {size / 1e9:.2f} GB")
	if total:
		print(f"Downloading about {total / 1e9:.1f} GB from {base}, kept in {os.path.join(DATA, 'sources')} for rebuilds (deletable)")
		if not args.yes and input("Proceed? [y/N] ").strip().lower() != "y":
			sys.exit(1)
	os.makedirs(os.path.join(DATA, "sources"), exist_ok=True)
	for k in todo_y4m:
		print(sources[k]["title"])
		fetch_y4m(base + sources[k]["y4m"], ranges[k][0], ranges[k][1] - ranges[k][0], y4m_path(k))
	if todo_img:
		sums = {}
		for k in {k for k, _ in todo_img}:
			os.makedirs(os.path.join(DATA, "sources", k), exist_ok=True)
			lines = [l.split(None, 1) for l in http_get(base + sources[k]["sums"]).decode().splitlines() if l.strip()]
			sums[k] = {name.lstrip("*").strip(): h for h, name in lines}
		def fetch(item):
			k, n = item
			name = os.path.basename(sources[k]["pattern"] % n)
			data = http_get(base + sources[k]["pattern"] % n)
			h = sums[k].get(name)
			if h is None or hashlib.new("sha1" if len(h) == 40 else "sha256", data).hexdigest() != h:
				raise RuntimeError(f"checksum mismatch for {name}")
			with open(frame_path(k, n) + ".part", "wb") as f:
				f.write(data)
			os.replace(frame_path(k, n) + ".part", frame_path(k, n))
		with concurrent.futures.ThreadPoolExecutor(6) as pool:
			for i, _ in enumerate(pool.map(fetch, todo_img)):
				print(f"\r  {i + 1}/{len(todo_img)} frames", end="", flush=True)
		print()
	
	# encode
	os.makedirs(CORPUS, exist_ok=True)
	path = os.path.join(CORPUS, "manifest.json")
	built = json.load(open(path)) if os.path.exists(path) else {"streams": {}}
	built["tools"] = {"x264": tool_version(["x264", "--version"]), "ffmpeg": tool_version(["ffmpeg", "-version"]), "os": platform.platform(), "machine": cpu_name()}
	for s in streams:
		out = os.path.join(CORPUS, s["id"] + ".264")
		if "local" in s:
			if not args.mvc:
				print(f"{s['id']}: skipped (give a local MVC capture with --mvc)")
				continue
			print(f"{s['id']}: cutting {args.mvc}", flush=True)
			cut_annexb(args.mvc, s["max_bytes"], out)
			encoder, fps, src = f"cut from {os.path.basename(args.mvc)}", "24000/1001", None
		else:
			src = sources[s["source"]]
			if "y4m" in src:
				y4m = y4m_path(s["source"])
				with open(y4m, "rb") as f:
					fps = re.search(rb" F(\d+):(\d+)", f.readline()).group(0)[2:].decode().replace(":", "/")
				first = s["start"] - ranges[s["source"]][0]
				vf = f"trim=start_frame={first}:end_frame={first + s['frames']},setpts=PTS-STARTPTS"
				decode = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-i", y4m]
			else:
				fps = src["fps"]
				vf = "scale=out_color_matrix=bt709:out_range=tv"  # from RGB
				decode = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-framerate", fps, "-start_number", str(s["start"]),
					"-i", os.path.join(DATA, "sources", s["source"], os.path.basename(src["pattern"])), "-frames:v", str(s["frames"])]
			rate = []
			if "fps" in s:  # retime, without dropping frames
				fps = s["fps"]
				vf += f",setpts=N/(({fps})*TB)"
				rate = ["-r", fps]
			if "filter" in s:
				vf += "," + s["filter"]
				m = re.search(r"\bfps=([\d/.]+)", s["filter"])
				fps = m.group(1) if m else fps
			decode += ["-vf", vf + ",format=yuv420p", "-color_primaries", "bt709", "-color_trc", "bt709", "-colorspace", "bt709"] + rate
			print(f"{s['id']}: encoding", flush=True)
			if s["encoder"] == "videotoolbox" and has_vt:
				subprocess.run(decode + ["-c:v", "h264_videotoolbox"] + s["args"] + ["-f", "h264", "-y", out], check=True)
				encoder = "h264_videotoolbox " + " ".join(s["args"])
			else:
				x264 = (s["args"] if s["encoder"] == "x264" else s["fallback"]) + ["--colorprim", "bt709", "--transfer", "bt709", "--colormatrix", "bt709"]
				pipe = subprocess.Popen(decode + ["-f", "yuv4mpegpipe", "-"], stdout=subprocess.PIPE)
				subprocess.run(["x264", "--quiet", "--no-progress", "--threads", "1", "--demuxer", "y4m"] + x264 + ["-o", out, "-"], stdin=pipe.stdout, stderr=subprocess.DEVNULL, check=True)
				pipe.wait()
				encoder = "x264 " + " ".join(x264)
		info = json.loads(sh(["ffprobe", "-v", "error", "-select_streams", "v:0", "-count_packets", "-show_entries", "stream=profile,level,width,height,nb_read_packets", "-of", "json", out]))["streams"][0]
		num, _, den = fps.partition("/")
		frames = int(info.get("nb_read_packets") or 0)
		size = os.path.getsize(out)
		built["streams"][s["id"]] = {"set": s["set"], "weight": s["weight"], "use": s["use"], "encoder": encoder,
			"source": src and {"title": src["title"], "frames": f"{s['start']}-{s['start'] + s['frames'] - 1}", "terms": src["terms"]},
			"width": info.get("width"), "height": info.get("height"), "profile": info.get("profile"), "level": info.get("level"),
			"fps": fps, "frames": frames, "bytes": size, "mbps": round(size * 8 * float(num) / float(den or 1) / max(frames, 1) / 1e6, 2),
			"sha256": hashlib.sha256(open(out, "rb").read()).hexdigest()}
		print(f"  {info.get('width')}x{info.get('height')} {info.get('profile')} L{info.get('level')}, {frames} frames, {size / 1e6:.1f} MB, {built['streams'][s['id']]['mbps']} Mb/s")
	json.dump(built, open(path, "w"), indent="\t")
	
	# terms to ship alongside the streams
	with open(os.path.join(CORPUS, "ATTRIBUTION.txt"), "w") as f:
		f.write("These H.264 streams were encoded for benchmarking by misc-scripts/bench.py of edge264 (https://github.com/traffaillac/edge264),\n"
			"from lossless sources hosted by Xiph.org (https://media.xiph.org/), cropped, scaled, retimed and re-encoded as\n"
			"described for each stream in manifest.json. Sources and their terms:\n\n")
		for k, src in sources.items():
			ids = sorted(i for i, b in built["streams"].items() if b.get("source") and b["source"]["title"] == src["title"])
			if ids:
				f.write(f"{src['title']}: {src['terms']}\n  streams: {', '.join(ids)}\n")
		f.write("\nStreams cut from local captures (mvc-bluray) are not covered and must not be shared.\n")



# ------------------------------------------------------------------------------
# builds
# ------------------------------------------------------------------------------

def resolve(rev):
	if rev == ".":
		return sh(["git", "-C", REPO, "stash", "create"]) or sh(["git", "-C", REPO, "rev-parse", "HEAD"])
	return sh(["git", "-C", REPO, "rev-parse", "--verify", rev + "^{commit}"])


def build(rev, make_args):
	"""Build bench-harness for a commit, cached in bench/builds/."""
	commit = resolve(rev)
	tree = sh(["git", "-C", REPO, "rev-parse", commit + "^{tree}"])  # identical sources share a build
	key = tree[:12] + ("-" + hashlib.sha1(make_args.encode()).hexdigest()[:6] if make_args else "")
	out = os.path.join(DATA, "builds", key)
	binary = os.path.join(out, "bench-harness")
	if os.path.exists(binary):
		return {"rev": rev, "commit": commit, "binary": binary}
	src = os.path.join(DATA, "builds", key + "-src")
	shutil.rmtree(src, ignore_errors=True)
	subprocess.run(["git", "-C", REPO, "worktree", "prune"], check=True)
	sh(["git", "-C", REPO, "worktree", "add", "--detach", src, commit])
	try:
		print(f"building {rev} ({commit[:12]})", flush=True)
		r = subprocess.run(["make", "-C", src, "-j4", "STATIC=yes", "VARIANTS="] + make_args.split(), capture_output=True, text=True)
		if r.returncode:
			sys.exit(f"build of {rev} failed:\n{r.stderr[-2000:]}")
		os.makedirs(out, exist_ok=True)
		cc = os.environ.get("CC", "cc")
		r = subprocess.run([cc] + HARNESS_CFLAGS + ["-I", os.path.join(src, "src"), os.path.join(SCRIPTS, "bench-harness.c"), os.path.join(src, "libedge264.a"), "-lpthread", "-o", binary], capture_output=True, text=True)
		if r.returncode:
			sys.exit(f"bench-harness does not build against {rev}:\n{r.stderr[-2000:]}")
		return {"rev": rev, "commit": commit, "binary": binary}
	finally:
		subprocess.run(["git", "-C", REPO, "worktree", "remove", "--force", src], capture_output=True)



# ------------------------------------------------------------------------------
# measurement
# ------------------------------------------------------------------------------

def run_once(b, path, crc=False):
	r = subprocess.run([b["binary"], path] + (["-c"] if crc else []), capture_output=True, text=True)
	m = dict(kv.split("=") for kv in r.stdout.split())
	if r.returncode or "cpu_ns" not in m:
		sys.exit(f"{b['rev']} failed on {path}: {r.stdout}{r.stderr}")
	return {"cpu": int(m["cpu_ns"]) / 1e9, "wall": int(m["wall_ns"]) / 1e9, "frames": int(m["frames"]), "crc": m.get("crc"), "rss_kb": int(m["rss_kb"])}


def environment():
	env = {"cpu": cpu_name(), "os": platform.platform(), "cc": tool_version([os.environ.get("CC", "cc"), "--version"]), "python": platform.python_version(), "warnings": []}
	load = os.getloadavg()[0]
	if load > 1.5:
		env["warnings"].append(f"load average is {load:.1f}: close other programs")
	if sys.platform == "darwin":
		if "AC Power" not in subprocess.run(["pmset", "-g", "batt"], capture_output=True, text=True).stdout:
			env["warnings"].append("running on battery: plug the power adapter")
		if re.search(r"lowpowermode\s+1", subprocess.run(["pmset", "-g"], capture_output=True, text=True).stdout):
			env["warnings"].append("Low Power Mode is on")
	else:
		gov = set()
		for cpu in range(os.cpu_count() or 1):
			try:
				gov.add(open(f"/sys/devices/system/cpu/cpu{cpu}/cpufreq/scaling_governor").read().strip())
			except OSError:
				pass
		if gov and gov != {"performance"}:
			env["warnings"].append(f"CPU governor is {','.join(gov)}: prefer 'performance' (cpupower frequency-set -g performance)")
	return env


def bootstrap(rounds, stat, n=1000, seed=1):
	rng = random.Random(seed)
	vals = sorted(stat([rng.choice(rounds) for _ in rounds]) for _ in range(n))
	return vals[int(0.025 * n)], vals[int(0.975 * n) - 1]


def analyze(res):
	"""Per-stream and weighted log-times (one revision) or log-ratios vs the first, with bootstrap CIs."""
	revs, streams, samples = res["revs"], res["streams"], res["samples"]
	weights = {s: res["corpus"][s]["weight"] for s in streams}
	if not any(weights.values()):
		weights = {s: 1 for s in streams}
	wsum = sum(weights.values())
	n = min(len(samples[r][s]) for r in revs for s in streams)
	out = {}
	for r in (revs[1:] or revs):
		if r == revs[0]:  # absolute log-times
			d = [{s: math.log(samples[r][s][i]["cpu"]) for s in streams} for i in range(n)]
		else:
			d = [{s: math.log(samples[r][s][i]["cpu"] / samples[revs[0]][s][i]["cpu"]) for s in streams} for i in range(n)]
		per = {}
		for s in streams:
			mean = lambda rs, s=s: sum(x[s] for x in rs) / len(rs)
			per[s] = (mean(d),) + bootstrap(d, mean)
		agg = lambda rs: sum(weights[s] * sum(x[s] for x in rs) / len(rs) for s in streams) / wsum
		out[r] = {"streams": per, "weighted": (agg(d),) + bootstrap(d, agg)}
	return out, n


def pct(x):
	return (math.exp(x) - 1) * 100


def report(res):
	revs, streams, corpus = res["revs"], res["streams"], res["corpus"]
	an, n = analyze(res)
	print(f"\n{res['env']['cpu']}, {res['env']['os']}, {n} rounds, {res['minutes']:.1f} min")
	print("baseline: " + f"{revs[0]} ({res['commits'][revs[0]][:8]})" + "".join(f"\n  vs {r} ({res['commits'][r][:8]})" for r in revs[1:]))
	if len(revs) == 1:
		head = f"{'stream':22s} {'weight':>6s} {'size':>10s} {'Mb/s':>6s} {'ms':>8s} {'fps':>6s} {'95% CI':>15s}"
		print("\n" + head + "\n" + "-" * len(head))
		for s in streams:
			m, lo, hi = an[revs[0]]["streams"][s]
			c, frames = corpus[s], res["samples"][revs[0]][s][0]["frames"]
			print(f"{s:22s} {c['weight']:6g} {str(c['width']) + 'x' + str(c['height']):>10s} {c.get('mbps') or 0:6.1f} {math.exp(m) * 1000:8.1f} {frames / math.exp(m):6.0f} {frames / math.exp(hi):7.0f}-{frames / math.exp(lo):<7.0f}")
		m, lo, hi = an[revs[0]]["weighted"]
		print("-" * len(head) + f"\nweighted geometric mean time {math.exp(m) * 1000:.1f} ms [95% CI {math.exp(lo) * 1000:.1f}, {math.exp(hi) * 1000:.1f}] (+/-{(math.exp(hi - m) - 1) * 100:.2f}%)")
	else:
		head = f"{'stream':22s} {'weight':>6s} {'base ms':>8s} {'fps':>6s}" + "".join(f" {r[:22]:>24s}" for r in revs[1:])
		print("\n" + head + "\n" + "-" * len(head))
		for s in streams:
			med = math.exp(sum(math.log(x["cpu"]) for x in res["samples"][revs[0]][s][:n]) / n)
			frames = res["samples"][revs[0]][s][0]["frames"]
			line = f"{s:22s} {corpus[s]['weight']:6g} {med * 1000:8.1f} {frames / med:6.0f}"
			for r in revs[1:]:
				m, lo, hi = an[r]["streams"][s]
				flag = " " if lo <= 0 <= hi else ("+" if lo > 0 else "-")
				diff = "!" if res["crc"][r][s] != res["crc"][revs[0]][s] else " "
				line += f"  {pct(m):+6.2f}% [{pct(lo):+5.2f},{pct(hi):+5.2f}]{flag}{diff}"
			print(line)
		print("-" * len(head))
		for r in revs[1:]:
			m, lo, hi = an[r]["weighted"]
			verdict = "no significant change" if lo <= 0 <= hi else ("SLOWER" if lo > 0 else "FASTER")
			print(f"{r}: weighted time change {pct(m):+.2f}% [95% CI {pct(lo):+.2f}%, {pct(hi):+.2f}%] -> {verdict}")
		print("(+/- : CI excludes 0, i.e. slower/faster, expected by chance for 1 stream in 20; ! : output frames differ from the baseline)")
	for w in res["env"]["warnings"]:
		print("WARNING: " + w)


def run(args):
	if not os.path.exists(os.path.join(CORPUS, "manifest.json")):
		sys.exit("no corpus, build it first with: bench.py corpus")
	corpus = json.load(open(os.path.join(CORPUS, "manifest.json")))["streams"]
	streams = args.streams.split(",") if args.streams else [s for s, c in corpus.items() if args.set == "all" or c["set"] == args.set]
	streams = [s for s in streams if os.path.exists(os.path.join(CORPUS, s + ".264"))]
	if not streams:
		sys.exit("no stream selected")
	budget = args.minutes if args.minutes is not None else 5 * len(args.revs)
	env = environment()
	for w in env["warnings"]:
		print("WARNING: " + w)
	t0 = time.time()
	revs = []
	for r in args.revs:  # a repeated revision measures the noise floor
		revs.append(r if r not in revs else r + f"#{sum(x.split('#')[0] == r for x in revs) + 1}")
	builds = {r: build(r.split("#")[0], args.make_args) for r in revs}

	# check outputs once, also warming up
	crc = {r: {} for r in revs}
	for s in streams:
		for r in revs:
			crc[r][s] = run_once(builds[r], os.path.join(CORPUS, s + ".264"), crc=True)["crc"]
		if len({crc[r][s] for r in revs}) > 1:
			print(f"WARNING: output of {s} differs between revisions: " + ", ".join(f"{r}={crc[r][s]}" for r in revs))

	res = {"revs": revs, "commits": {r: builds[r]["commit"] for r in revs}, "streams": streams, "corpus": {s: corpus[s] for s in streams},
		"env": env, "make_args": args.make_args, "crc": crc, "samples": {r: {s: [] for s in streams} for r in revs},
		"date": datetime.datetime.now(datetime.timezone.utc).isoformat()}
	rng = random.Random()
	rounds = 0
	while True:
		t_round = time.time()
		order = streams[:]
		rng.shuffle(order)
		for s in order:
			rr = revs[:]
			rng.shuffle(rr)
			for r in rr:
				o = run_once(builds[r], os.path.join(CORPUS, s + ".264"))
				o["round"] = rounds
				res["samples"][r][s].append(o)
		rounds += 1
		res["minutes"] = (time.time() - t0) / 60
		an, _ = analyze(res)
		if len(revs) > 1:
			width = max((pct(an[r]["weighted"][2]) - pct(an[r]["weighted"][1])) / 2 for r in revs[1:])
			status = ", ".join(f"{r}: {pct(an[r]['weighted'][0]):+.2f}%" for r in revs[1:])
		else:
			width = (pct(an[revs[0]]["weighted"][2] - an[revs[0]]["weighted"][1]) / 2)
			status = f"{math.exp(an[revs[0]]['weighted'][0]) * 1000:.1f} ms"
		print(f"\rround {rounds}, {res['minutes']:.1f}/{budget:g} min, {status} (CI +/-{width:.2f}%)", end="  ", flush=True)
		next_end = res["minutes"] + (time.time() - t_round) / 60
		if (rounds >= args.min_rounds and width <= args.precision) or next_end > budget:
			break
	print()
	os.makedirs(os.path.join(DATA, "results"), exist_ok=True)
	path = os.path.join(DATA, "results", datetime.datetime.now().strftime("%Y%m%d-%H%M%S") + "-" + "-".join(builds[r]["commit"][:8] for r in revs) + ".json")
	json.dump(res, open(path, "w"), indent="\t")
	report(res)
	if rounds < args.min_rounds:
		print(f"WARNING: only {rounds} rounds fit in {budget:g} min, the confidence intervals are unreliable below {args.min_rounds}")
	print(f"results saved to {path}")


def main():
	p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	sub = p.add_subparsers(dest="cmd", required=True)
	c = sub.add_parser("corpus", help="download sources and encode the corpus")
	c.add_argument("--only", help="comma-separated stream ids")
	c.add_argument("--mvc", help="local MVC capture (Annex B) to cut the mvc-bluray stream from")
	c.add_argument("--yes", action="store_true", help="download without asking")
	r = sub.add_parser("run", help="benchmark revisions (against the first one if several)")
	r.add_argument("revs", nargs="+")
	r.add_argument("--set", default="representative", choices=["representative", "stress", "all"])
	r.add_argument("--streams", help="comma-separated stream ids (overrides --set)")
	r.add_argument("--minutes", type=float, help="time budget including builds (default 5 per revision)")
	r.add_argument("--precision", type=float, default=0.25, help="stop early when the weighted 95%% CI half-width is below this (%%, default 0.25)")
	r.add_argument("--min-rounds", type=int, default=8, help="rounds before stopping early (default 8)")
	r.add_argument("--make-args", default="", help="extra make arguments for all builds, e.g. 'CC=gcc-15'")
	q = sub.add_parser("report", help="print the report of a saved run")
	q.add_argument("results")
	args = p.parse_args()
	if args.cmd == "corpus":
		build_corpus(args)
	elif args.cmd == "run":
		run(args)
	else:
		report(json.load(open(args.results)))


if __name__ == "__main__":
	main()
