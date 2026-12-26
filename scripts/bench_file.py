#!/usr/bin/env python3
"""Times the file run on each engine, in turn, and records peak memory.

    scripts/bench_file.py --input cloud.laz --voxel-size 0.05 --rounds 5 \
        [--counts] [--bin target/release/voxelize] [--baseline old/voxelize] [--out DIR]

Build first with `cargo build --release --features pipefitter`. Each round runs every
case once, so that a change in what else the machine is doing falls on all of them.
`--baseline` adds a binary built before the engine switch (it takes no --engine flag).
For each case it prints the median, least and most of the wall-clock time, the processor
time (user plus system) and the peak resident memory, and writes every run to
`runs.csv` under --out. Outputs are kept there for `compare_las`. The Pipefitter
engine's own report of where each thread spent its time (VOXELIZE_REPORT) goes to
`reports.txt`, one block per run, so that a slow run says why.
"""
import argparse
import csv
import os
import statistics
import subprocess
import sys
import time


def run(command):
    started = time.perf_counter()
    environment = dict(os.environ, VOXELIZE_REPORT="1")
    process = subprocess.Popen(command, stderr=subprocess.PIPE, env=environment)
    stderr = process.stderr.read().decode(errors="replace")
    _, status, usage = os.wait4(process.pid, 0)
    wall = time.perf_counter() - started
    if status != 0:
        sys.exit(f"{' '.join(command)}\nfailed with status {status}:\n{stderr}")
    return {
        "wall_s": wall,
        "cpu_s": usage.ru_utime + usage.ru_stime,
        "peak_mib": usage.ru_maxrss / 1024,
        "stderr": stderr,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--input", required=True)
    parser.add_argument("--voxel-size", required=True)
    parser.add_argument("--rounds", type=int, default=5)
    parser.add_argument("--counts", action="store_true")
    parser.add_argument("--bin", default="target/release/voxelize")
    parser.add_argument("--baseline")
    parser.add_argument("--out", default="bench-results/file-engines")
    parser.add_argument("--extension", default="laz", choices=["las", "laz"])
    args = parser.parse_args()

    os.makedirs(args.out, exist_ok=True)
    common = ["--input", args.input, "--voxel-size", args.voxel_size]
    if args.counts:
        common.append("--counts-as-intensity")
    cases = []
    if args.baseline:
        cases.append(("baseline", [args.baseline]))
    cases.append(("threads", [args.bin, "--engine", "threads"]))
    cases.append(("pipefitter", [args.bin, "--engine", "pipefitter"]))

    runs = {name: [] for name, _ in cases}
    with open(os.path.join(args.out, "runs.csv"), "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["round", "case", "wall_s", "cpu_s", "peak_mib"])
        for round_index in range(args.rounds):
            # Each round starts with a different case.
            shift = round_index % len(cases)
            for name, command in cases[shift:] + cases[:shift]:
                output = os.path.join(args.out, f"{name}.{args.extension}")
                result = run(command + common + ["--output", output])
                runs[name].append(result)
                if result["stderr"].strip():
                    with open(os.path.join(args.out, "reports.txt"), "a") as reports:
                        reports.write(f"round {round_index} {name}\n{result['stderr']}\n")
                writer.writerow(
                    [round_index, name]
                    + [f"{result[key]:.3f}" for key in ("wall_s", "cpu_s", "peak_mib")]
                )
                file.flush()
                print(
                    f"round {round_index} {name:10} wall {result['wall_s']:7.2f} s  "
                    f"cpu {result['cpu_s']:7.2f} s  peak {result['peak_mib']:7.0f} MiB",
                    flush=True,
                )

    def spread(values):
        return f"{statistics.median(values):.2f} ({min(values):.2f} to {max(values):.2f})"

    lines = [
        f"input {os.path.basename(args.input)}, {os.path.getsize(args.input) / 1e6:.0f} MB, "
        f"voxel {args.voxel_size} m, counts {'kept' if args.counts else 'not kept'}, "
        f"{args.rounds} rounds, {os.cpu_count()} hardware threads",
        "",
        "| case | wall s, median (least to most) | processor s | peak memory MiB |",
        "|---|---|---|---|",
    ]
    for name, _ in cases:
        results = runs[name]
        lines.append(
            f"| {name} | {spread([r['wall_s'] for r in results])} | "
            f"{spread([r['cpu_s'] for r in results])} | "
            f"{spread([r['peak_mib'] for r in results])} |"
        )
    summary = "\n".join(lines) + "\n"
    with open(os.path.join(args.out, "summary.md"), "w") as file:
        file.write(summary)
    print()
    print(summary)


if __name__ == "__main__":
    main()
