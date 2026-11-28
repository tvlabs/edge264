#!/usr/bin/env python3
"""
Decoding speed benchmark of edge264 commits, to test and validate optimizations.

  bench.py [REV ...] [--threads N,..] [--streams ID,..] [--minutes M] [--precision PCT] [--make-args "..."]

Builds each revision ("." for the working tree, the default) into bench/ (moved with
EDGE264_BENCH_DIR), checks that outputs match, then times all the streams of benchmarking/
(make benchmarking) in interleaved rounds until precise enough or out of time (default
5 min per run), and prints the results. Each revision runs with each thread count (default 0), and the first run is the
baseline; a single one gives absolute speeds; "bench.py HEAD HEAD" shows the noise floor,
"bench.py HEAD --threads 0,2,4" the speedups. Streams that a run cannot decode are skipped.

Corpus: see benchmarking/README.md. Its manifest.json gives the weight of each stream,
estimating its real-world share (0 for streams that cover code paths, parallelism or
future features rather than usage).

Method: each round runs every stream once per revision in random order, so that drifts
(thermal, load) hit all revisions alike. Single-threaded timings are the thread CPU time inside
edge264 calls (bench-harness.c, file preloaded), multithreaded ones the wall time of
decoding, with the cores busy on average (CPU time of all threads / wall time). A change is the mean of per-round paired
log-ratios against the baseline, weighted over the corpus, with 95% bootstrap confidence
intervals over rounds.
"""
import argparse, hashlib, json, math, os, platform, random, re, shutil, subprocess, sys, time

SCRIPTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(SCRIPTS)
DATA = os.environ.get("EDGE264_BENCH_DIR", os.path.join(REPO, "bench"))
CORPUS = os.path.join(REPO, "benchmarking")
HARNESS_CFLAGS = ["-O2", "-std=gnu11", "-flax-vector-conversions", "-Wno-override-init", "-march=native"]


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
	harness = open(os.path.join(SCRIPTS, "bench-harness.c"), "rb").read()
	key = tree[:12] + "-" + hashlib.sha1(harness + make_args.encode()).hexdigest()[:6]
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
	try:
		r = subprocess.run([b["binary"], path, "-t", str(b["threads"])] + (["-c"] if crc else []), capture_output=True, text=True, timeout=60)
		m = dict(kv.split("=", 1) for kv in r.stdout.split() if "=" in kv)
	except subprocess.TimeoutExpired:
		r, m = None, {}
	if r is None or r.returncode or "cpu_ns" not in m:
		if crc:  # check pass: the stream is not supported (yet) by this run
			return None
		sys.exit(f"{b['label']} failed on {path}: " + (r.stdout + r.stderr if r else "timeout"))
	wall = int(m["wall_ns"]) / 1e9
	return {"time": int(m["cpu_ns"]) / 1e9 if b["threads"] == 0 else wall, "wall": wall, "proc": int(m["proc_ns"]) / 1e9,
		"frames": int(m["frames"]), "crc": m.get("crc"), "rss_kb": int(m["rss_kb"])}


def cores(samples):
	return sum(x["proc"] for x in samples) / sum(x["wall"] for x in samples)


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
			d = [{s: math.log(samples[r][s][i]["time"]) for s in streams} for i in range(n)]
		else:
			d = [{s: math.log(samples[r][s][i]["time"] / samples[revs[0]][s][i]["time"]) for s in streams} for i in range(n)]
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
	revs, streams, corpus, runs = res["revs"], res["streams"], res["corpus"], res["runs"]
	an, n = analyze(res)
	busy = {r: f", {cores(sum(res['samples'][r].values(), [])):.1f} cores busy" if runs[r]["threads"] else "" for r in revs}
	print(f"\n{res['env']['cpu']}, {res['env']['os']}, {n} rounds, {res['minutes']:.1f} min")
	print("baseline: " + f"{revs[0]} ({runs[revs[0]]['commit'][:8]})" + "".join(f"\n  vs {r} ({runs[r]['commit'][:8]})" for r in revs[1:]))
	if len(revs) == 1:
		head = f"{'stream':22s} {'weight':>6s} {'size':>10s} {'Mb/s':>6s} {'ms':>8s} {'fps':>6s} {'95% CI':>15s}"
		print("\n" + head + "\n" + "-" * len(head))
		for s in streams:
			m, lo, hi = an[revs[0]]["streams"][s]
			c, frames = corpus[s], res["samples"][revs[0]][s][0]["frames"]
			print(f"{s:22s} {c['weight']:6g} {str(c['width']) + 'x' + str(c['height']):>10s} {c.get('mbps') or 0:6.1f} {math.exp(m) * 1000:8.1f} {frames / math.exp(m):6.0f} {frames / math.exp(hi):7.0f}-{frames / math.exp(lo):<7.0f}")
		m, lo, hi = an[revs[0]]["weighted"]
		print("-" * len(head) + f"\nweighted geometric mean time {math.exp(m) * 1000:.1f} ms [95% CI {math.exp(lo) * 1000:.1f}, {math.exp(hi) * 1000:.1f}] (+/-{(math.exp(hi - m) - 1) * 100:.2f}%){busy[revs[0]]}")
	else:
		head = f"{'stream':22s} {'weight':>6s} {'base ms':>8s} {'fps':>6s}" + "".join(f" {r[:22]:>24s}" for r in revs[1:])
		print("\n" + head + "\n" + "-" * len(head))
		for s in streams:
			med = math.exp(sum(math.log(x["time"]) for x in res["samples"][revs[0]][s][:n]) / n)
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
			speedup = f" (x{math.exp(-m):.2f}{busy[r]})" if runs[r]["threads"] != runs[revs[0]]["threads"] else ""
			print(f"{r}: weighted time change {pct(m):+.2f}% [95% CI {pct(lo):+.2f}%, {pct(hi):+.2f}%] -> {verdict}{speedup}")
		print("(+/- : CI excludes 0, i.e. slower/faster, expected by chance for 1 stream in 20; ! : output frames differ from the baseline)")
	for w in res["env"]["warnings"]:
		print("WARNING: " + w)


def run(args):
	if not os.path.exists(os.path.join(CORPUS, "manifest.json")):
		sys.exit(f"no corpus in {CORPUS}, run make benchmarking")
	corpus = json.load(open(os.path.join(CORPUS, "manifest.json")))["streams"]
	streams = args.streams.split(",") if args.streams else list(corpus)
	streams = [s for s in streams if os.path.exists(os.path.join(CORPUS, s + ".264"))]
	if not streams:
		sys.exit("no stream selected")
	env = environment()
	for w in env["warnings"]:
		print("WARNING: " + w)
	t0 = time.time()
	builds = {r: build(r, args.make_args) for r in dict.fromkeys(args.revs)}
	runs = {}
	for t in args.threads:
		for r in args.revs:  # a repeated revision measures the noise floor
			label = r + (f" -t{t}" if t else "")
			label += f"#{sum(x.split('#')[0] == label for x in runs) + 1}" if label in runs else ""
			runs[label] = dict(builds[r], threads=t, label=label)
	revs = list(runs)
	budget = args.minutes if args.minutes is not None else 5 * len(revs)

	# check outputs once, also warming up
	crc = {r: {} for r in revs}
	for s in streams[:]:
		checks = {r: run_once(runs[r], os.path.join(CORPUS, s + ".264"), crc=True) for r in revs}
		if None in checks.values():
			print(f"skipping {s}: not decoded by " + ", ".join(r for r in revs if checks[r] is None))
			streams.remove(s)
			continue
		for r in revs:
			crc[r][s] = checks[r]["crc"]
		if len({crc[r][s] for r in revs}) > 1:
			print(f"WARNING: output of {s} differs between revisions: " + ", ".join(f"{r}={crc[r][s]}" for r in revs))
	if not streams:
		sys.exit("no stream decodable by all revisions")

	res = {"revs": revs, "runs": runs, "streams": streams, "corpus": {s: corpus[s] for s in streams},
		"env": env, "crc": crc, "samples": {r: {s: [] for s in streams} for r in revs}}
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
				o = run_once(runs[r], os.path.join(CORPUS, s + ".264"))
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
	report(res)
	if rounds < args.min_rounds:
		print(f"WARNING: only {rounds} rounds fit in {budget:g} min, the confidence intervals are unreliable below {args.min_rounds}")


def main():
	p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
	p.add_argument("revs", nargs="*", default=["."], help="revisions to benchmark, the first one being the baseline (default: the working tree)")
	p.add_argument("--threads", type=lambda x: [int(t) for t in x.split(",")], default=[0], help="comma-separated thread counts given to edge264_alloc (default 0, -1 for one per CPU)")
	p.add_argument("--streams", help="comma-separated stream ids (default: all)")
	p.add_argument("--minutes", type=float, help="time budget including builds (default 5 per run)")
	p.add_argument("--precision", type=float, default=0.25, help="stop early when the weighted 95%% CI half-width is below this (%%, default 0.25)")
	p.add_argument("--min-rounds", type=int, default=8, help="rounds before stopping early (default 8)")
	p.add_argument("--make-args", default="", help="extra make arguments for all builds, e.g. 'CC=gcc-15'")
	run(p.parse_args())


if __name__ == "__main__":
	main()
