#!/usr/bin/env python3
"""Post-episode telemetry & MCAP synchronization audit for rt-teleop demos."""

import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path
import struct
import sys
from typing import Dict, List, Optional, Tuple
import zlib

WATCHDOG_NAMES = {
    0: "IDLE",
    1: "ACTIVE",
    2: "FAULT_STOP",
    3: "REQUIRE_RECLUTCH",
}


def percentile(sorted_vals: List[float], q: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = int(q * (len(sorted_vals) - 1))
    return sorted_vals[idx]


def summarize(vals: List[float]) -> Dict[str, float]:
    if not vals:
        return {"count": 0, "mean": 0.0, "p50": 0.0, "p95": 0.0, "p99": 0.0, "max": 0.0}
    s = sorted(vals)
    return {
        "count": len(s),
        "mean": sum(s) / len(s),
        "p50": percentile(s, 0.50),
        "p95": percentile(s, 0.95),
        "p99": percentile(s, 0.99),
        "max": s[-1],
    }


def compute_alignment_skew_ms(
    img_stamps_ns: List[int], js_stamps_ns: List[int]
) -> Dict[str, float]:
    if not img_stamps_ns or not js_stamps_ns:
        return {"count": 0, "p50_ms": 0.0, "p95_ms": 0.0, "max_ms": 0.0}

    js_sorted = sorted(js_stamps_ns)
    skews_ms: List[float] = []
    for t_img in img_stamps_ns:
        idx = bisect_left(js_sorted, t_img)
        candidates = []
        if idx < len(js_sorted):
            candidates.append(abs(js_sorted[idx] - t_img))
        if idx > 0:
            candidates.append(abs(js_sorted[idx - 1] - t_img))
        skews_ms.append(min(candidates) * 1e-6)

    skews_ms.sort()
    n = len(skews_ms)
    return {
        "count": n,
        "p50_ms": skews_ms[int(0.50 * (n - 1))],
        "p95_ms": skews_ms[int(0.95 * (n - 1))],
        "max_ms": skews_ms[-1],
    }


def _extract_cdr_header_stamp_ns(cdr_bytes: memoryview | bytes) -> Optional[int]:
    if len(cdr_bytes) < 12:
        return None
    # ROS 2 CDR encapsulation header (4 bytes): bytes[1] bit 0 indicates little-endian (1).
    endian = "<" if (cdr_bytes[1] & 0x01) else ">"
    sec, nanosec = struct.unpack_from(f"{endian}iI", cdr_bytes, 4)
    return int(sec) * 1_000_000_000 + int(nanosec)


def _read_mcap_via_rosbag2(
    bag_dir: Path, image_topic: str, joint_topic: str, status_topic: str
) -> Optional[Tuple[List[int], List[int], int]]:
    try:
        from rclpy.serialization import deserialize_message
        import rosbag2_py
        from rosidl_runtime_py.utilities import get_message
    except ImportError:
        return None

    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="mcap")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr", output_serialization_format="cdr"
    )
    reader.open(storage_options, converter_options)

    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    img_cls = get_message(type_map[image_topic]) if image_topic in type_map else None
    js_cls = get_message(type_map[joint_topic]) if joint_topic in type_map else None

    img_stamps: List[int] = []
    js_stamps: List[int] = []
    status_count = 0

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == image_topic and img_cls is not None:
            msg = deserialize_message(data, img_cls)
            img_stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        elif topic == joint_topic and js_cls is not None:
            msg = deserialize_message(data, js_cls)
            js_stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        elif topic == status_topic:
            status_count += 1
    return img_stamps, js_stamps, status_count


def _read_mcap_via_mcap_pkg(
    mcap_files: List[Path], image_topic: str, joint_topic: str, status_topic: str
) -> Optional[Tuple[List[int], List[int], int]]:
    try:
        from mcap.reader import make_reader
    except ImportError:
        return None

    img_stamps: List[int] = []
    js_stamps: List[int] = []
    status_count = 0

    for mcap_path in mcap_files:
        with mcap_path.open("rb") as f:
            reader = make_reader(f)
            for _schema, channel, message in reader.iter_messages():
                if channel.topic == image_topic:
                    ts = _extract_cdr_header_stamp_ns(message.data)
                    if ts is not None:
                        img_stamps.append(ts)
                elif channel.topic == joint_topic:
                    ts = _extract_cdr_header_stamp_ns(message.data)
                    if ts is not None:
                        js_stamps.append(ts)
                elif channel.topic == status_topic:
                    status_count += 1
    return img_stamps, js_stamps, status_count


def _read_mcap_pure_python(
    mcap_files: List[Path], image_topic: str, joint_topic: str, status_topic: str
) -> Tuple[List[int], List[int], int, Optional[str]]:
    """Streaming, low-memory MCAP v0 record scanner (uncompressed & zlib chunks)."""
    import os

    MCAP_MAGIC = b"\x89MCAP0\r\n"
    OP_CHANNEL = 0x04
    OP_MESSAGE = 0x05
    OP_CHUNK = 0x06

    def read_str(buf: memoryview, off: int) -> Tuple[str, int]:
        (slen,) = struct.unpack_from("<I", buf, off)
        off += 4
        return bytes(buf[off : off + slen]).decode("utf-8", errors="replace"), off + slen

    def parse_chunk_records(
        buf: memoryview,
        channels: Dict[int, str],
        img_s: List[int],
        js_s: List[int],
        st_cnt: List[int],
    ) -> None:
        pos = 0
        n = len(buf)
        while pos + 9 <= n:
            op = buf[pos]
            (rec_len,) = struct.unpack_from("<Q", buf, pos + 1)
            pos += 9
            if pos + rec_len > n:
                break
            if op == OP_CHANNEL and rec_len >= 8:
                chan_id, _schema_id = struct.unpack_from("<HH", buf, pos)
                topic, _ = read_str(buf, pos + 4)
                channels[chan_id] = topic
            elif op == OP_MESSAGE and rec_len >= 22:
                chan_id, _seq, _log_t, _pub_t = struct.unpack_from("<HIQQ", buf, pos)
                topic = channels.get(chan_id, "")
                if topic == image_topic:
                    ts = _extract_cdr_header_stamp_ns(buf[pos + 22 : pos + rec_len])
                    if ts is not None:
                        img_s.append(ts)
                elif topic == joint_topic:
                    ts = _extract_cdr_header_stamp_ns(buf[pos + 22 : pos + rec_len])
                    if ts is not None:
                        js_s.append(ts)
                elif topic == status_topic:
                    st_cnt[0] += 1
            pos += rec_len

    img_stamps: List[int] = []
    js_stamps: List[int] = []
    st_cnt = [0]
    channels: Dict[int, str] = {}

    for mcap_path in mcap_files:
        file_sz = mcap_path.stat().st_size
        with mcap_path.open("rb") as f:
            hdr_magic = f.read(8)
            if hdr_magic != MCAP_MAGIC:
                return [], [], 0, f"Invalid MCAP magic in {mcap_path.name}"
            end_limit = file_sz - 8

            while f.tell() + 9 <= end_limit:
                rec_hdr = f.read(9)
                if len(rec_hdr) < 9:
                    break
                op = rec_hdr[0]
                (rec_len,) = struct.unpack("<Q", rec_hdr[1:9])
                rec_start = f.tell()
                if rec_start + rec_len > end_limit:
                    break

                if op == OP_CHANNEL and 8 <= rec_len <= 1048576:
                    payload = memoryview(f.read(rec_len))
                    chan_id, _schema_id = struct.unpack_from("<HH", payload, 0)
                    topic, _ = read_str(payload, 4)
                    channels[chan_id] = topic
                elif op == OP_MESSAGE and rec_len >= 34:
                    # Only read 34 bytes (22-byte MCAP message header + 12-byte CDR header/stamp) and seek past pixel payload.
                    head = f.read(34)
                    chan_id = struct.unpack_from("<H", head, 0)[0]
                    topic = channels.get(chan_id, "")
                    if topic == image_topic:
                        ts = _extract_cdr_header_stamp_ns(head[22:34])
                        if ts is not None:
                            img_stamps.append(ts)
                    elif topic == joint_topic:
                        ts = _extract_cdr_header_stamp_ns(head[22:34])
                        if ts is not None:
                            js_stamps.append(ts)
                    elif topic == status_topic:
                        st_cnt[0] += 1
                    f.seek(rec_len - 34, os.SEEK_CUR)
                elif op == OP_CHUNK and rec_len >= 40:
                    # MCAP v0 Chunk: start_t(8) + end_t(8) + uncomp_sz(8) + uncomp_crc(4) + comp_str(4+len) + rec_len(8)
                    prefix = f.read(32)
                    (uncomp_sz,) = struct.unpack_from("<Q", prefix, 16)
                    (comp_len,) = struct.unpack_from("<I", prefix, 28)
                    if comp_len > 64:
                        return img_stamps, js_stamps, st_cnt[0], "Invalid MCAP chunk compression name"
                    comp = f.read(comp_len).decode("utf-8", errors="replace")
                    (chunk_rec_len,) = struct.unpack("<Q", f.read(8))
                    max_chunk_bytes = 64 * 1024 * 1024
                    if chunk_rec_len > max_chunk_bytes or uncomp_sz > max_chunk_bytes:
                        return img_stamps, js_stamps, st_cnt[0], "MCAP chunk exceeds 64 MiB safety cap"
                    if comp == "":
                        chunk_buf = memoryview(f.read(chunk_rec_len))
                        parse_chunk_records(chunk_buf, channels, img_stamps, js_stamps, st_cnt)
                    elif comp == "zlib":
                        comp_buf = f.read(chunk_rec_len)
                        dobj = zlib.decompressobj()
                        decompressed = memoryview(dobj.decompress(comp_buf, max_chunk_bytes))
                        parse_chunk_records(decompressed, channels, img_stamps, js_stamps, st_cnt)
                    else:
                        return (
                            img_stamps,
                            js_stamps,
                            st_cnt[0],
                            f"MCAP chunk compression '{comp}' requires rosbag2_py or pip mcap",
                        )
                    consumed = f.tell() - rec_start
                    if consumed < rec_len:
                        f.seek(rec_len - consumed, os.SEEK_CUR)
                else:
                    f.seek(rec_len, os.SEEK_CUR)

    return img_stamps, js_stamps, st_cnt[0], None


def inspect_mcap(
    bag_dir: Path,
    image_topic: str = "/wrist_cam/image_raw",
    joint_topic: str = "/joint_states",
    status_topic: str = "/external_teleop/status_text",
) -> Dict[str, object]:
    if not bag_dir.exists():
        return {"available": False, "reason": f"Bag directory not found: {bag_dir}"}

    mcap_files = sorted(bag_dir.glob("*.mcap"))
    if not mcap_files:
        return {"available": False, "reason": f"No .mcap files in {bag_dir}"}

    res = _read_mcap_via_rosbag2(bag_dir, image_topic, joint_topic, status_topic)
    backend = "rosbag2_py"
    err_msg = None
    if res is None:
        res = _read_mcap_via_mcap_pkg(mcap_files, image_topic, joint_topic, status_topic)
        backend = "mcap"
    if res is None:
        img_s, js_s, st_cnt, err_msg = _read_mcap_pure_python(
            mcap_files, image_topic, joint_topic, status_topic
        )
        backend = "pure_python"
    else:
        img_s, js_s, st_cnt = res

    if err_msg and not img_s and not js_s:
        return {"available": False, "reason": err_msg}

    cam_hz = 0.0
    if len(img_s) >= 2:
        dur_s = (max(img_s) - min(img_s)) * 1e-9
        if dur_s > 0.0:
            cam_hz = (len(img_s) - 1) / dur_s

    js_hz = 0.0
    if len(js_s) >= 2:
        dur_s = (max(js_s) - min(js_s)) * 1e-9
        if dur_s > 0.0:
            js_hz = (len(js_s) - 1) / dur_s

    skew = compute_alignment_skew_ms(img_s, js_s)
    return {
        "available": True,
        "backend": backend,
        "files": [p.name for p in mcap_files],
        "camera_frames": len(img_s),
        "camera_hz": cam_hz,
        "joint_state_msgs": len(js_s),
        "joint_state_hz": js_hz,
        "status_text_msgs": st_cnt,
        "skew_ms": skew,
        "warning": err_msg,
    }


def analyze_csv(csv_path: Path) -> Dict[str, object]:
    periods_ms: List[float] = []
    jitters_us: List[float] = []
    execs_us: List[float] = []
    owds_ms: List[float] = []
    wd_counts: Dict[str, int] = {}

    first_t_ns: Optional[int] = None
    last_t_ns: Optional[int] = None
    prev_cmd_seq: Optional[int] = None
    first_cmd_seq: Optional[int] = None
    last_cmd_seq: Optional[int] = None
    unique_cmd_seqs = 0
    seq_gaps_small = 0
    seq_gaps_blackout = 0

    clamped_ticks = 0
    clamped_sec = 0.0
    reclutch_ticks = 0
    reclutch_sec = 0.0
    fault_events: List[Dict[str, object]] = []
    active_fault: Optional[Dict[str, object]] = None
    reclutch_recoveries = 0
    prev_wd: Optional[int] = None

    with csv_path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            tick = int(row["tick"])
            t_rob = int(row["robot_time_ns"])
            t_op = int(row["echoed_operator_time_ns"])
            cmd_seq = int(row["last_cmd_seq"])
            wd = int(row["watchdog_state"])
            ws_c = int(row["workspace_clamped"])
            period_us = float(row["loop_period_us"])
            jitter_us = float(row["loop_jitter_us"])
            exec_us = float(row["exec_time_us"])

            if first_t_ns is None:
                first_t_ns = t_rob
            last_t_ns = t_rob
            dt_s = period_us * 1e-6

            periods_ms.append(period_us * 1e-3)
            jitters_us.append(jitter_us)
            execs_us.append(exec_us)

            wd_name = WATCHDOG_NAMES.get(wd, "UNKNOWN")
            wd_counts[wd_name] = wd_counts.get(wd_name, 0) + 1

            if ws_c:
                clamped_ticks += 1
                clamped_sec += dt_s
            if wd == 3:
                reclutch_ticks += 1
                reclutch_sec += dt_s

            if wd == 2 and active_fault is None:
                active_fault = {
                    "start_tick": tick,
                    "start_t_s": (t_rob - first_t_ns) * 1e-9,
                    "end_tick": tick,
                    "end_t_s": (t_rob - first_t_ns) * 1e-9,
                }
            elif wd == 2 and active_fault is not None:
                active_fault["end_tick"] = tick
                active_fault["end_t_s"] = (t_rob - first_t_ns) * 1e-9
            elif wd != 2 and active_fault is not None:
                active_fault["duration_s"] = float(active_fault["end_t_s"]) - float(active_fault["start_t_s"])
                fault_events.append(active_fault)
                active_fault = None

            if prev_wd == 3 and wd == 0:
                reclutch_recoveries += 1
            prev_wd = wd

            if cmd_seq > 0:
                if first_cmd_seq is None:
                    first_cmd_seq = cmd_seq
                last_cmd_seq = cmd_seq
                if prev_cmd_seq is None or cmd_seq != prev_cmd_seq:
                    unique_cmd_seqs += 1
                    if prev_cmd_seq is not None and cmd_seq > prev_cmd_seq + 1:
                        gap = cmd_seq - prev_cmd_seq - 1
                        if gap <= 8:
                            seq_gaps_small += gap
                        else:
                            seq_gaps_blackout += gap
                    prev_cmd_seq = cmd_seq
                    if t_op > 0 and t_rob >= t_op:
                        owd_ms = (t_rob - t_op) * 1e-6
                        if owd_ms < 5000.0:
                            owds_ms.append(owd_ms)

    if active_fault is not None:
        active_fault["duration_s"] = float(active_fault["end_t_s"]) - float(active_fault["start_t_s"])
        fault_events.append(active_fault)

    duration_s = ((last_t_ns - first_t_ns) * 1e-9) if (first_t_ns is not None and last_t_ns is not None) else 0.0
    period_stats = summarize(periods_ms)
    p50_ms = float(period_stats["p50"])
    inferred_target_hz = 0
    if p50_ms > 0.0:
        raw_hz = 1000.0 / p50_ms
        for std_hz in (1000, 500, 250, 200, 100, 50):
            if abs(raw_hz - std_hz) / std_hz < 0.08:
                inferred_target_hz = std_hz
                break
        if inferred_target_hz == 0:
            inferred_target_hz = int(round(raw_hz))
    actual_hz = ((len(periods_ms) - 1) / duration_s) if (duration_s > 0.0 and len(periods_ms) > 1) else 0.0

    expected_pkts = (last_cmd_seq - first_cmd_seq + 1) if (first_cmd_seq is not None and last_cmd_seq is not None and last_cmd_seq >= first_cmd_seq) else 0
    est_random_drop_pct = (100.0 * seq_gaps_small / expected_pkts) if expected_pkts > 0 else 0.0
    est_total_drop_pct = (100.0 * (seq_gaps_small + seq_gaps_blackout) / expected_pkts) if expected_pkts > 0 else 0.0

    return {
        "samples": len(periods_ms),
        "duration_s": duration_s,
        "target_hz": inferred_target_hz,
        "actual_hz": actual_hz,
        "dt_ms": period_stats,
        "jitter_us": summarize(jitters_us),
        "exec_us": summarize(execs_us),
        "owd_ms": summarize(owds_ms),
        "unique_cmd_seqs": unique_cmd_seqs,
        "expected_cmd_seqs": expected_pkts,
        "seq_gaps_small": seq_gaps_small,
        "seq_gaps_blackout": seq_gaps_blackout,
        "est_random_drop_pct": est_random_drop_pct,
        "est_total_drop_pct": est_total_drop_pct,
        "watchdog_counts": wd_counts,
        "clamped_ticks": clamped_ticks,
        "clamped_sec": clamped_sec,
        "reclutch_ticks": reclutch_ticks,
        "reclutch_sec": reclutch_sec,
        "reclutch_recoveries": reclutch_recoveries,
        "fault_events": fault_events,
    }


def print_boxed_report(
    csv_path: Path,
    csv_stats: Dict[str, object],
    client_summary: Optional[Dict[str, object]],
    mcap_stats: Optional[Dict[str, object]],
) -> None:
    W = 88
    border_top = "+" + "=" * (W - 2) + "+"
    border_mid = "+" + "-" * (W - 2) + "+"

    def row(text: str = "") -> None:
        if len(text) > W - 4:
            text = text[: W - 7] + "..."
        print(f"| {text:<{W - 4}} |")

    def section(title: str) -> None:
        print(border_mid)
        row(title)

    print()
    print(border_top)
    row("RT-TELEOP POST-EPISODE DATASET & SAFETY AUDIT")
    print(border_mid)
    row(f"Telemetry Log : {csv_path}")
    row(f"Duration      : {csv_stats['duration_s']:.2f} s   |   Control Samples: {csv_stats['samples']} ticks")

    section("1. CONTROL LOOP TIMING")
    dt = csv_stats["dt_ms"]
    jit = csv_stats["jitter_us"]
    row(f"Rate (Target / Actual) : {csv_stats['target_hz']} Hz  /  {csv_stats['actual_hz']:.2f} Hz")
    row(
        f"Loop dt (ms)           : p50={dt['p50']:.3f}   p95={dt['p95']:.3f}   "
        f"p99={dt['p99']:.3f}   max={dt['max']:.3f}"
    )
    row(
        f"Loop Jitter (us)       : p50={jit['p50']:.1f}    p95={jit['p95']:.1f}    "
        f"p99={jit['p99']:.1f}    max={jit['max']:.1f}"
    )

    section("2. WAN LINK STATS")
    owd = csv_stats["owd_ms"]
    if client_summary:
        sent = int(client_summary.get("sent", 0))
        dropped = int(client_summary.get("dropped_local", 0))
        tot = sent + dropped
        loss_pct = (100.0 * dropped / tot) if tot > 0 else 0.0
        row(
            f"Client RTT (ms)        : mean={client_summary.get('rtt_mean_ms', 0.0):.2f}   "
            f"p95={client_summary.get('rtt_p95_ms', 0.0):.2f}   "
            f"max={client_summary.get('rtt_max_ms', 0.0):.2f}"
        )
        row(
            f"Client Packets         : sent={sent}   dropped_local={dropped} ({loss_pct:.2f}% incl. blackout)"
        )
    else:
        row(
            f"Cmd One-Way Delay (ms) : mean={owd['mean']:.2f}   p95={owd['p95']:.2f}   "
            f"max={owd['max']:.2f} (est RTT~{2.0 * owd['mean']:.1f}ms)"
        )
    row(
        f"Daemon Seq Gaps        : {csv_stats['est_random_drop_pct']:.2f}% (loss+reorder={csv_stats['seq_gaps_small']} pkts) | "
        f"{csv_stats['seq_gaps_blackout']} blackout pkts"
    )

    section("3. SENSOR SYNCHRONIZATION (MCAP)")
    if mcap_stats and mcap_stats.get("available"):
        sk = mcap_stats["skew_ms"]
        row(
            f"MCAP Backend / Files   : {mcap_stats['backend']} ({', '.join(mcap_stats['files'])})"
        )
        row(
            f"Wrist Camera           : {mcap_stats['camera_frames']} frames @ {mcap_stats['camera_hz']:.2f} Hz"
        )
        row(
            f"Joint States           : {mcap_stats['joint_state_msgs']} msgs @ {mcap_stats['joint_state_hz']:.2f} Hz"
        )
        row(
            f"Cam-to-Joint Skew (ms) : p50={sk['p50_ms']:.3f}   p95={sk['p95_ms']:.3f}   "
            f"max={sk['max_ms']:.3f}   (pairs={sk['count']})"
        )
        if mcap_stats.get("status_text_msgs", 0) > 0:
            row(f"Status Marker Messages : {mcap_stats['status_text_msgs']} on /external_teleop/status_text")
    else:
        reason = mcap_stats.get("reason") if mcap_stats else "No MCAP path checked"
        row(f"MCAP Status            : N/A ({reason})")

    section("4. SAFETY EVENTS & DATASET CURATION")
    row(
        f"Workspace Clamped      : {csv_stats['clamped_sec']:.2f} s ({csv_stats['clamped_ticks']} ticks)"
    )
    row(
        f"Require Re-Clutch      : {csv_stats['reclutch_sec']:.2f} s ({csv_stats['reclutch_ticks']} ticks, "
        f"clean recoveries={csv_stats['reclutch_recoveries']})"
    )
    faults: List[Dict[str, object]] = csv_stats["fault_events"]  # type: ignore[assignment]
    if not faults:
        row("FAULT_STOP Events      : 0 (episode clean)")
    else:
        row(f"FAULT_STOP Events      : {len(faults)} event(s) -> [AUTO-EXCLUDE FROM TRAINING SET]")
        for idx, ev in enumerate(faults, start=1):
            row(
                f"  #{idx}: t={ev['start_t_s']:.3f}s .. {ev['end_t_s']:.3f}s "
                f"(dur={ev['duration_s']:.3f}s, ticks {ev['start_tick']}..{ev['end_tick']}) "
                f"[AUTO-EXCLUDE]"
            )

    print(border_top)
    print()


def main() -> int:
    default_out = Path(__file__).resolve().parent / "out"
    parser = argparse.ArgumentParser(description="Audit rt-teleop demo episode CSV + MCAP.")
    parser.add_argument("--csv", type=Path, default=default_out / "latest_telemetry.csv")
    parser.add_argument("--bag", type=Path, default=default_out / "latest_episode")
    parser.add_argument("--client-json", type=Path, default=default_out / "latest_client_summary.json")
    parser.add_argument("--json", action="store_true", help="Emit JSON instead of boxed report")
    args = parser.parse_args()

    if not args.csv.exists():
        print(f"Error: telemetry CSV not found: {args.csv}", file=sys.stderr)
        return 1

    csv_stats = analyze_csv(args.csv)
    client_summary = None
    if args.client_json.exists():
        try:
            client_summary = json.loads(args.client_json.read_text(encoding="utf-8"))
        except Exception:
            client_summary = None

    mcap_stats = inspect_mcap(args.bag)

    if args.json:
        print(
            json.dumps(
                {
                    "csv": str(args.csv),
                    "telemetry": csv_stats,
                    "client_summary": client_summary,
                    "mcap": mcap_stats,
                },
                indent=2,
            )
        )
    else:
        print_boxed_report(args.csv, csv_stats, client_summary, mcap_stats)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
