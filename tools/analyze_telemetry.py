#!/usr/bin/env python3
"""Analyze teleop-core robot_daemon CSV or binary telemetry logs."""

import argparse
import csv
import json
import struct
import sys
from pathlib import Path
from typing import Dict, List, Tuple

WATCHDOG_NAMES = {
    0: "IDLE",
    1: "ACTIVE",
    2: "FAULT_STOP",
    3: "REQUIRE_RECLUTCH",
}

# Matches TelemetryRecord in apps/robot_daemon/rt_control_loop.hpp (x86_64/arm64 LP64 layout).
BIN_STRUCT = struct.Struct("<QQQIBBBBffff3d4d7d7dB7x")


def percentile(sorted_vals: List[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = int(q * (len(sorted_vals) - 1))
    return sorted_vals[idx]


def summarize(vals: List[float]) -> Dict[str, float]:
    if not vals:
        return {"count": 0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    s = sorted(vals)
    return {
        "count": len(s),
        "p50": percentile(s, 0.50),
        "p95": percentile(s, 0.95),
        "p99": percentile(s, 0.99),
        "max": s[-1],
    }


def load_csv(path: Path) -> Tuple[List[float], List[float], List[float], List[float], Dict[str, int], int, int]:
    periods, jitters, execs, owds = [], [], [], []
    wd_counts: Dict[str, int] = {}
    clamped = 0
    damped = 0
    prev_cmd_seq = None

    with path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            periods.append(float(row["loop_period_us"]))
            jitters.append(float(row["loop_jitter_us"]))
            execs.append(float(row["exec_time_us"]))

            t_rob = int(row["robot_time_ns"])
            t_op = int(row["echoed_operator_time_ns"])
            cmd_seq = int(row["last_cmd_seq"])
            if cmd_seq != prev_cmd_seq and t_op > 0 and t_rob >= t_op:
                prev_cmd_seq = cmd_seq
                owd_ms = (t_rob - t_op) * 1e-6
                if owd_ms < 5000.0:
                    owds.append(owd_ms)

            wd = WATCHDOG_NAMES.get(int(row["watchdog_state"]), "UNKNOWN")
            wd_counts[wd] = wd_counts.get(wd, 0) + 1
            clamped += int(row["workspace_clamped"])
            damped += int(row["singularity_damped"])

    return periods, jitters, execs, owds, wd_counts, clamped, damped


def load_bin(path: Path) -> Tuple[List[float], List[float], List[float], List[float], Dict[str, int], int, int]:
    periods, jitters, execs, owds = [], [], [], []
    wd_counts: Dict[str, int] = {}
    clamped = 0
    damped = 0
    prev_cmd_seq = None

    data = path.read_bytes()
    sz = BIN_STRUCT.size
    for offset in range(0, len(data) - (len(data) % sz), sz):
        unpacked = BIN_STRUCT.unpack_from(data, offset)
        t_rob = unpacked[1]
        t_op = unpacked[2]
        cmd_seq = unpacked[3]
        wd_code = unpacked[4]
        ws_c = unpacked[6]
        sg_d = unpacked[7]
        period_us = unpacked[8]
        jitter_us = unpacked[9]
        exec_us = unpacked[10]

        periods.append(float(period_us))
        jitters.append(float(jitter_us))
        execs.append(float(exec_us))
        if cmd_seq != prev_cmd_seq and t_op > 0 and t_rob >= t_op:
            prev_cmd_seq = cmd_seq
            owd_ms = (t_rob - t_op) * 1e-6
            if owd_ms < 5000.0:
                owds.append(owd_ms)
        wd = WATCHDOG_NAMES.get(wd_code, "UNKNOWN")
        wd_counts[wd] = wd_counts.get(wd, 0) + 1
        clamped += int(ws_c)
        damped += int(sg_d)

    return periods, jitters, execs, owds, wd_counts, clamped, damped


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze teleop-core daemon telemetry logs.")
    parser.add_argument("logfile", type=Path, help="Path to CSV or binary telemetry log")
    parser.add_argument("--format", choices=["auto", "csv", "bin"], default="auto")
    parser.add_argument("--json", action="store_true", help="Emit JSON summary")
    parser.add_argument("--max-p99-jitter-us", type=float, default=0.0,
                        help="Exit non-zero if p99 jitter exceeds threshold (us)")
    args = parser.parse_args()

    if not args.logfile.exists():
        print(f"Error: file not found: {args.logfile}", file=sys.stderr)
        return 1

    fmt = args.format
    if fmt == "auto":
        fmt = "bin" if args.logfile.suffix == ".bin" else "csv"

    periods, jitters, execs, owds, wd_counts, clamped, damped = (
        load_bin(args.logfile) if fmt == "bin" else load_csv(args.logfile)
    )
    est_rtts = [2.0 * v for v in owds]

    report = {
        "samples": len(periods),
        "loop_period_us": summarize(periods),
        "loop_jitter_us": summarize(jitters),
        "exec_time_us": summarize(execs),
        "cmd_arrival_latency_ms": summarize(owds),
        "est_rtt_ms": summarize(est_rtts),
        "watchdog_states": wd_counts,
        "workspace_clamped_ticks": clamped,
        "singularity_damped_ticks": damped,
    }

    if args.json:
        print(json.dumps(report, indent=2))
    else:
        print(f"Telemetry Summary ({args.logfile.name}, {report['samples']} ticks)")
        for key, unit in [
            ("loop_period_us", "us"),
            ("loop_jitter_us", "us"),
            ("exec_time_us", "us"),
            ("cmd_arrival_latency_ms", "ms"),
            ("est_rtt_ms", "ms"),
        ]:
            s = report[key]
            print(
                f"  {key:24s}: p50={s['p50']:8.2f} {unit}  "
                f"p95={s['p95']:8.2f} {unit}  p99={s['p99']:8.2f} {unit}  max={s['max']:8.2f} {unit}"
            )
        print(f"  watchdog_states         : {wd_counts}")
        print(f"  workspace_clamped_ticks : {clamped}")
        print(f"  singularity_damped_ticks: {damped}")

    if args.max_p99_jitter_us > 0.0 and report["loop_jitter_us"]["p99"] > args.max_p99_jitter_us:
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
