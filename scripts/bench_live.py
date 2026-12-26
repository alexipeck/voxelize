#!/usr/bin/env python3
"""Times the live scene's scan path on each engine, in turn, and records peak memory.

    scripts/bench_live.py --rounds 5 [--threads 4,8] [--scans 300] [--rays 0] \
        [--voxel 0.2] [--bin target/release/examples/bench_scan_engines] [--out DIR]

Build first with
`cargo build --release --features pipefitter --example bench_scan_engines`.
Each round runs every case once, starting with a different one, so that a change in
what else the machine is doing falls on all of them. A case is an engine (`scoped`,
`pool`, `pool-shared`) at a thread count. Every run is its own process, so its peak
resident memory is that engine's.

For each case it prints, over the timed scans of all rounds together, the median, 95th
and 99th percentile and the most of the time to count a scan, to insert it, and to
insert and publish it; the least and most of the per-run medians; and the peak memory.
It checks that every run ends with the same map (the digest the example prints) and
says so. Every run goes to `runs.csv` under --out and its scans to `scans-*.csv`.

`--rays N` keeps N rays of each scan. With as few rays as threads, the count time is
what the engine itself costs for a scan: making threads, or a round trip through the
standing pool.
"""
import argparse
import csv
import os
import re
import statistics
import subprocess
import sys
import time


def run(command):
    started = time.perf_counter()
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    stdout = process.stdout.read().decode(errors="replace")
    stderr = process.stderr.read().decode(errors="replace")
    _, status, usage = os.wait4(process.pid, 0)
    wall = time.perf_counter() - started
    if status != 0:
        sys.exit(f"{' '.join(command)}\nfailed with status {status}:\n{stderr}")
    digest = re.search(r"map: (\d+) voxels in (\d+) chunks, digest ([0-9a-f]{16})", stdout)
    if not digest:
        sys.exit(f"{' '.join(command)}\nprinted no map digest:\n{stdout}")
    return {
        "wall_s": wall,
        "cpu_s": usage.ru_utime + usage.ru_stime,
        "peak_mib": usage.ru_maxrss / 1024,
        "voxels": int(digest.group(1)),
        "digest": digest.group(3),
    }


def read_scans(path, warm_up):
    with open(path, newline="") as file:
        rows = list(csv.DictReader(file))[warm_up:]
    return {
        "count": [int(row["count_ns"]) / 1e6 for row in rows],
        "merge": [int(row["merge_ns"]) / 1e6 for row in rows],
        "insert": [int(row["insert_ns"]) / 1e6 for row in rows],
        "publish": [int(row["publish_ns"]) / 1e6 for row in rows],
        "insert+publish": [
            (int(row["insert_ns"]) + int(row["publish_ns"])) / 1e6 for row in rows
        ],
    }


def at(values, share):
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * share)]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--threads", default="4")
    parser.add_argument("--engines", default="scoped,pool,pool-shared")
    parser.add_argument("--scans", type=int, default=300)
    parser.add_argument("--warm-up", type=int, default=20)
    parser.add_argument("--rays", type=int, default=0)
    parser.add_argument("--voxel", default="0.2")
    parser.add_argument("--bin", default="target/release/examples/bench_scan_engines")
    parser.add_argument("--out", default="bench-results/live-engines")
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    common = [
        "--scans", str(args.scans), "--warm-up", str(args.warm_up),
        "--rays", str(args.rays), "--voxel", args.voxel,
    ]  # fmt: skip
    cases = [
        (f"{engine} x{threads}", engine, threads)
        for threads in args.threads.split(",")
        for engine in args.engines.split(",")
    ]

    runs = {name: [] for name, _, _ in cases}
    scans = {name: [] for name, _, _ in cases}
    with open(os.path.join(args.out, "runs.csv"), "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(
            ["round", "engine", "threads", "wall_s", "cpu_s", "peak_mib",
             "count_median_ms", "insert_median_ms", "insert_publish_median_ms",
             "insert_publish_most_ms", "voxels", "digest"]
        )  # fmt: skip
        for round_index in range(args.rounds):
            shift = round_index % len(cases)
            for name, engine, threads in cases[shift:] + cases[:shift]:
                path = os.path.join(args.out, f"scans-{engine}-x{threads}-r{round_index}.csv")
                result = run(
                    [args.bin, "--engine", engine, "--threads", threads, "--csv", path] + common
                )
                timed = read_scans(path, args.warm_up)
                runs[name].append(result)
                scans[name].append(timed)
                writer.writerow(
                    [round_index, engine, threads]
                    + [f"{result[key]:.3f}" for key in ("wall_s", "cpu_s", "peak_mib")]
                    + [f"{statistics.median(timed[key]):.4f}"
                       for key in ("count", "insert", "insert+publish")]
                    + [f"{max(timed['insert+publish']):.4f}", result["voxels"], result["digest"]]
                )  # fmt: skip
                file.flush()
                print(
                    f"round {round_index} {name:15} count {statistics.median(timed['count']):8.3f}"
                    f"  insert+publish {statistics.median(timed['insert+publish']):8.3f}"
                    f" (most {max(timed['insert+publish']):8.3f}) ms a scan"
                    f"  peak {result['peak_mib']:6.0f} MiB  {result['digest']}",
                    flush=True,
                )

    digests = {result["digest"] for results in runs.values() for result in results}
    lines = [
        f"{args.scans - args.warm_up} scans timed a run after {args.warm_up} to warm up, "
        f"{'all' if args.rays == 0 else args.rays} rays a scan, voxel {args.voxel} m, "
        f"{args.rounds} rounds, {os.cpu_count()} hardware threads",
        "",
        "Milliseconds a scan over the timed scans of all rounds: median / 95th / 99th / most. "
        "In brackets, the least and most of the per-run medians.",
        "",
        "| case | count | insert | insert + publish | peak memory MiB |",
        "|---|---|---|---|---|",
    ]

    def cell(name, key):
        every = [value for timed in scans[name] for value in timed[key]]
        medians = [statistics.median(timed[key]) for timed in scans[name]]
        return (
            f"{statistics.median(every):.3f} / {at(every, 0.95):.3f} / {at(every, 0.99):.3f} / "
            f"{max(every):.3f} ({min(medians):.3f} to {max(medians):.3f})"
        )

    for name, _, _ in cases:
        peaks = [result["peak_mib"] for result in runs[name]]
        lines.append(
            f"| {name} | {cell(name, 'count')} | {cell(name, 'insert')} | "
            f"{cell(name, 'insert+publish')} | "
            f"{statistics.median(peaks):.0f} ({min(peaks):.0f} to {max(peaks):.0f}) |"
        )
    lines.append("")
    if len(digests) == 1:
        voxels = next(iter(runs.values()))[0]["voxels"]
        lines.append(
            f"Every run ended with the same map: {voxels} voxels, digest {digests.pop()}."
        )
    else:
        lines.append(f"THE MAPS DIFFER: digests {sorted(digests)}. See runs.csv.")
    summary = "\n".join(lines) + "\n"
    with open(os.path.join(args.out, "summary.md"), "w") as file:
        file.write(summary)
    print()
    print(summary)
    if "DIFFER" in summary:
        sys.exit(1)


if __name__ == "__main__":
    main()
