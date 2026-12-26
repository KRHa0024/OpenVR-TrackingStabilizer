"""Pseudo-occlude a foot tracker and compare the leg model with the plain position hold.

    python compare_foot_models.py <recording> --foot <serial> --hmd <serial> [--waist <serial>] [--duration 1 3]

As compare_hand_models.py: healthy stretches are masked and replayed, and the error is the distance between
the replayed output and the recorded healthy position.
"""
from __future__ import annotations

import argparse
import bisect
import json
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from eval_body_model import distance, poses, records


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("recording", type=Path)
    ap.add_argument("--foot", required=True)
    ap.add_argument("--hmd", required=True)
    ap.add_argument("--waist")
    ap.add_argument("--duration", type=float, nargs="+", default=[1.0, 3.0])
    ap.add_argument("--replay", type=Path, default=Path("build/tools/ots-replay/Release/ots-replay.exe"))
    ap.add_argument("--out", type=Path, default=Path("build/foot-compare"))
    args = ap.parse_args()

    devices = {}
    target, spans, begin, prev = [], [], None, None
    head_good, head_t = False, -1.0
    foot = head = waist = None
    for t, qpc, kind, data in records(args.recording):
        if kind == 4:
            d = json.loads(data)
            devices[d["serial"].upper()] = d["index"]
            foot, head = devices.get(args.foot.upper()), devices.get(args.hmd.upper())
            waist = devices.get(args.waist.upper()) if args.waist else None
        if kind != 1:
            continue
        index, slot, pos, good = poses(data)
        if slot == 100:
            continue
        if index == head:
            head_good, head_t = good, t
        elif index == foot:
            good = good and head_good and 0 <= t - head_t <= .1
            target.append((t, qpc, pos, good))
            if not good or (prev is not None and t - prev > .05):
                if begin is not None:
                    spans.append((begin, prev))
                begin = None
            if good and begin is None:
                begin = t
            prev = t
    if begin is not None:
        spans.append((begin, prev))
    if foot is None or head is None:
        ap.error("no such device in the recording")

    args.out.mkdir(parents=True, exist_ok=True)

    def run(job):
        duration, name = job
        masks = []
        for b, e in spans:
            t = b + 1.5
            while t + duration < e:
                masks.append((t, t + duration))
                t += duration + 2.5
        if not masks:
            return f"  {duration:.0f} s {name}: no healthy stretch long enough"
        starts = [a for a, _ in masks]
        truth = {}
        for t, qpc, pos, good in target:
            i = bisect.bisect_right(starts, t) - 1
            if good and i >= 0 and t < masks[i][1]:
                truth[qpc] = pos
        output = args.out / f"{args.recording.stem}.{foot}.{name}.{duration:g}s.otsrec"
        command = [str(args.replay.resolve()), str(args.recording.resolve()), "-o", str(output.resolve()), "--mask-device", str(foot),
                   "--body-left-foot", str(foot), "--reference-hmd", str(head), "--set", f"bodyEnabled={int(name != 'hold')}"]
        if name == "leg+waist":
            command += ["--body-waist", str(waist)]
        for b, e in masks:
            command += ["--mask", f"{b:.9f}:{e:.9f}"]
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL)
        errors = []
        for _, qpc, kind, data in records(output):
            if kind == 1 and qpc in truth:
                index, slot, pos, _ = poses(data)
                if index == foot and slot != 100:
                    errors.append(distance(pos, truth[qpc]) * 100)
        output.unlink()
        errors.sort()
        return (f"  {duration:.0f} s x{len(masks):3} {name:10} mean {sum(errors) / len(errors):6.2f}"
                f"  p95 {errors[int(.95 * (len(errors) - 1))]:6.2f}  max {errors[-1]:6.2f} cm")

    variants = ["hold", "leg"] + (["leg+waist"] if waist is not None else [])
    print(f"{args.recording.name}: {args.foot}")
    with ThreadPoolExecutor(3) as pool:
        for line in pool.map(run, [(d, v) for d in args.duration for v in variants]):
            print(line)


if __name__ == "__main__":
    main()
