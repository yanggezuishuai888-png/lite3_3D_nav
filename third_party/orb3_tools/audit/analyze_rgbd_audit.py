#!/usr/bin/env python3
"""Correlate Lite3 image audit files and optionally an existing PC rosbag."""

import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
import json
import math
import struct


COLOR, DEPTH = 8, 9
RGBD = {COLOR, DEPTH}
MS = 1_000_000
STAGES = (
    "source_stamp", "camera_dds_source", "camera_dds_receive", "camera_input", "queued", "encoded", "send_start", "sent",
    "reassembly_start", "reassembled", "publish_start", "published", "bag",
)


@dataclass(frozen=True)
class Event:
    stage: str
    mono_ns: int
    session: int
    stamp: int
    type: int
    sequence: int
    value: int
    detail: int

    @property
    def wire_key(self):
        return self.session, self.type, self.sequence


def read_audit(path):
    events, lost = [], {}
    with open(path, newline="") as stream:
        for row in csv.DictReader(stream):
            if row["kind"] == "lane":
                lost[int(row["lane"])] = int(row["detail"])
            elif row["kind"] == "event" and int(row["type"]) in RGBD:
                events.append(Event(row["stage"], int(row["mono_ns"]), int(row["session"]),
                                    int(row["source_ns"]), int(row["type"]),
                                    int(row["sequence"]), int(row["value"]), int(row["detail"])))
    return events, lost


def header_stamp(raw):
    encoding = raw[:2]
    if encoding not in (b"\x00\x00", b"\x00\x01"):
        raise ValueError(f"Unsupported CDR encapsulation {encoding.hex()}")
    seconds, nanos = struct.unpack_from("<iI" if encoding[1] else ">iI", raw, 4)
    return seconds * 1_000_000_000 + nanos


def read_bag(path, session):
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions

    topics = {
        "/lite3/camera/color/image_raw": COLOR,
        "/lite3/camera/aligned_depth_to_color/image_raw": DEPTH,
    }
    reader = SequentialReader()
    reader.open(StorageOptions(uri=path, storage_id=""), ConverterOptions("cdr", "cdr"))
    reader.set_filter(StorageFilter(topics=list(topics)))
    while reader.has_next():
        topic, raw, recorded_ns = reader.read_next()
        yield Event("bag", recorded_ns, session, header_stamp(raw), topics[topic], 0, 0, 0)


def camera_counters(path):
    if path is None:
        return None
    first = last = None
    with open(path) as stream:
        for line in stream:
            if "RGBD stage counters:" in line:
                last = dict(item.split("=", 1) for item in line.split("RGBD stage counters:", 1)[1]
                            .split() if "=" in item)
                if first is None:
                    first = last
    delta = {}
    for key in (first or {}).keys() & (last or {}).keys():
        before = [int(value) for value in first[key].split("/") if value.isdecimal()]
        after = [int(value) for value in last[key].split("/") if value.isdecimal()]
        if before and len(before) == len(after):
            delta[key] = [b - a if b >= a else None for a, b in zip(before, after)]
    return {"first": first, "last": last, "delta": delta}


def pair_times(events):
    stages = defaultdict(dict)
    for event in events:
        if event.stage not in STAGES:
            continue
        key = event.session, event.stamp
        channels = stages[event.stage].setdefault(key, {})
        channels.setdefault(event.type, event.mono_ns)
        if event.stage == "camera_input":
            stages["source_stamp"].setdefault(key, {}).setdefault(event.type, event.stamp)
            if event.value:
                stages["camera_dds_source"].setdefault(key, {}).setdefault(event.type, event.value)
            if event.detail:
                stages["camera_dds_receive"].setdefault(key, {}).setdefault(event.type, event.detail)
    return {stage: {key: max(values.values()) for key, values in pairs.items() if RGBD <= values.keys()}
            for stage, pairs in stages.items()}


def gap_summary(times, threshold_ns):
    ordered = sorted(times, key=times.get)
    gaps = [(a, b, times[b] - times[a]) for a, b in zip(ordered, ordered[1:]) if a[0] == b[0]]
    samples = sorted(gap for _, _, gap in gaps)
    return {
        "pairs": len(times),
        "p99_ms": round(samples[math.ceil(.99 * len(samples)) - 1] / MS, 3) if samples else None,
        "max_ms": round(samples[-1] / MS, 3) if samples else None,
        "over_threshold": sum(gap > threshold_ns for gap in samples),
    }, gaps


def frame_details(event):
    return {"session": event.session, "source_ns": event.stamp, "type": event.type,
            "sequence": event.sequence}


def correlate(sender, receiver, bag, threshold_ns):
    by_wire = defaultdict(list)
    for event in sender + receiver:
        if event.sequence:
            by_wire[event.wire_key].append(event)
    expired, send_failures, send_over_budget = [], [], []
    local_durations = defaultdict(list)
    for chain in by_wire.values():
        stages = {event.stage: event for event in chain}
        for before, after in (
            ("queued", "encode_start"), ("encode_start", "encoded"),
            ("encoded", "fragment_start"), ("fragment_start", "send_start"),
            ("send_start", "sent"), ("reassembly_start", "reassembled"),
            ("reassembled", "publish_start"), ("publish_start", "decoded"),
            ("decoded", "published"),
        ):
            if before in stages and after in stages:
                elapsed = stages[after].mono_ns - stages[before].mono_ns
                if elapsed >= 0:
                    local_durations[f"{before}_to_{after}"].append(elapsed)
        over_budget = stages.get("send_over_budget")
        if over_budget:
            timing = stages.get("send_over_budget_timing")
            send_over_budget.append(dict(
                frame_details(over_budget),
                elapsed_ms=round(over_budget.value / MS, 3),
                budget_ms=round(over_budget.detail / MS, 3),
                excess_ms=round((over_budget.value - over_budget.detail) / MS, 3),
                max_pacer_wait_lateness_ms=round(timing.value / MS, 3) if timing else None,
                thread_cpu_ms=round(timing.detail / MS, 3) if timing and timing.detail < 2**64 - 1
                else None,
            ))
        failure = stages.get("send_failed")
        if failure:
            retry = stages.get("send_retries")
            send_failures.append(dict(frame_details(failure), errno=failure.value,
                                      fragment_index=failure.detail,
                                      sendto_failures=retry.value if retry else None,
                                      receiver_outcome=next((stage for stage in
                                        ("published", "reassembled", "expired", "evicted")
                                        if stage in stages), None)))
        assembly = None
        old_data, old_parity = set(), set()
        for boundary in chain:
            if boundary.stage == "old_missing_fragment":
                (old_parity if boundary.detail else old_data).add(boundary.value)
            if boundary.stage in ("expired", "evicted"):
                assembly = dict(frame_details(boundary), outcome=boundary.stage,
                                missing=boundary.detail, missing_indices=[],
                                missing_indices_truncated=boundary.detail > 16,
                                old_filtered_data_indices=sorted(old_data),
                                old_filtered_parity_indices=sorted(old_parity),
                                all_missing_data_seen_in_old_filter=(
                                    boundary.detail > 0 and len(old_data) == boundary.detail
                                ),
                                sender_submitted="sent" in stages,
                                sender_errno=failure.value if failure else None)
                expired.append(assembly)
                old_data.clear()
                old_parity.clear()
            elif boundary.stage == "missing_fragment" and assembly is not None:
                assembly["missing_indices"].append(boundary.value)

    pairs = pair_times(sender + receiver + bag)
    summaries = {}
    slow_pairs = {}
    for stage in STAGES:
        times = pairs.get(stage, {})
        summaries[stage], gaps = gap_summary(times, threshold_ns)
        for before, after, gap in gaps:
            if gap <= threshold_ns:
                continue
            event = slow_pairs.setdefault((before, after), dict(
                session=after[0], previous_source_ns=before[1], source_ns=after[1],
                source_gap_ms=round((after[1] - before[1]) / MS, 3), over_threshold_at=[]))
            event["over_threshold_at"].append(stage)
    for (before, after), event in slow_pairs.items():
        event["same_pair_spacing_ms"] = {
            stage: round((times[after] - times[before]) / MS, 3)
            for stage, times in pairs.items() if before in times and after in times
        }

    duration_summary = {}
    for name, values in local_durations.items():
        values.sort()
        duration_summary[name] = {
            "samples": len(values),
            "p99_ms": round(values[math.ceil(.99 * len(values)) - 1] / MS, 3),
            "max_ms": round(values[-1] / MS, 3),
        }
    return {
        "local_duration": duration_summary, "stage_summary": summaries, "send_failures": send_failures,
        "send_over_budget": send_over_budget,
        "incomplete_assemblies": expired, "slow_pairs": list(slow_pairs.values()),
        "pair_reached": {
            f"{before}_without_{after}": len(pairs.get(before, {}).keys() - pairs.get(after, {}).keys())
            for before, after in (("camera_input", "queued"), ("queued", "sent"),
                                  ("sent", "reassembled"), ("reassembled", "published"))
        },
        "sender_events": Counter(event.stage for event in sender),
        "receiver_events": Counter(event.stage for event in receiver),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sender_csv")
    parser.add_argument("receiver_csv")
    parser.add_argument("--bag", help="Existing bag covering the same run, read offline.")
    parser.add_argument("--camera-log", help="One exported RealSense journal window for this run.")
    parser.add_argument("--threshold-ms", type=float, default=100)
    args = parser.parse_args()
    if not math.isfinite(args.threshold_ms) or args.threshold_ms <= 0:
        parser.error("--threshold-ms must be positive and finite")
    sender, send_lost = read_audit(args.sender_csv)
    receiver, receive_lost = read_audit(args.receiver_csv)
    if not sender or not receiver:
        parser.error("both audit files must contain RGB or aligned-depth events")
    sessions = {event.session for event in sender} & {event.session for event in receiver}
    if not sessions:
        parser.error("audit files have no RGB-D session in common")
    bag = []
    if args.bag:
        if len(sessions) != 1:
            parser.error("for bag correlation export a run with exactly one common session")
        bag = list(read_bag(args.bag, next(iter(sessions))))
    result = correlate(sender, receiver, bag, int(args.threshold_ms * MS))
    result["ring_overwritten_records"] = {"sender": send_lost, "receiver": receive_lost}
    result["camera_counters"] = camera_counters(args.camera_log)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
