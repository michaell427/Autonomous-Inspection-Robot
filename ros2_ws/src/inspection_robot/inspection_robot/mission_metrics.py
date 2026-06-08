"""Parse mission.log and print a performance metrics report."""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional

import yaml

from inspection_robot.gauge_math import needle_angle_to_psi

TS_FMT = "%Y-%m-%d %H:%M:%S UTC"
LINE_RE = re.compile(r"^\[(?P<ts>[^\]]+)\] (?P<msg>.*)$")
GAUGE_RE = re.compile(
    r"Bay (?P<id>\d+) gauge read: (?P<psi>[\d.]+) PSI \(threshold (?P<thr>[\d.]+)\)"
)
QR_RE = re.compile(r"Bay (?P<id>\d+) QR tag confirmed")
SWITCH_RE = re.compile(r"Bay (?P<id>\d+) switch flipped")
COMPLETE = "Mission complete - all bays inspected."
START = "Mission started"


@dataclass
class MissionRun:
    started: Optional[datetime] = None
    completed: Optional[datetime] = None
    gauges: Dict[int, float] = field(default_factory=dict)
    qr_bays: List[int] = field(default_factory=list)
    switch_bays: List[int] = field(default_factory=list)
    lines: List[str] = field(default_factory=list)


def _parse_ts(text: str) -> datetime:
    return datetime.strptime(text, TS_FMT).replace(tzinfo=timezone.utc)


def _split_runs(log_text: str) -> List[MissionRun]:
    runs: List[MissionRun] = []
    current: Optional[MissionRun] = None

    for raw in log_text.splitlines():
        m = LINE_RE.match(raw.strip())
        if not m:
            continue
        ts = _parse_ts(m.group("ts"))
        msg = m.group("msg")

        if START in msg:
            current = MissionRun(started=ts, lines=[raw])
            runs.append(current)
            continue
        if current is None:
            continue

        current.lines.append(raw)
        gm = GAUGE_RE.search(msg)
        if gm:
            current.gauges[int(gm.group("id"))] = float(gm.group("psi"))
        qm = QR_RE.search(msg)
        if qm:
            current.qr_bays.append(int(qm.group("id")))
        sm = SWITCH_RE.search(msg)
        if sm:
            current.switch_bays.append(int(sm.group("id")))
        if msg == COMPLETE:
            current.completed = ts

    return runs


def _ground_truth_psi(bays_path: Path) -> Dict[int, float]:
    data = yaml.safe_load(bays_path.read_text(encoding="utf-8"))
    cal = data.get("gauge_calibration") or {}
    a_min = float(cal.get("angle_min_rad", 0.3))
    p_min = float(cal.get("psi_min", 45.0))
    a_max = float(cal.get("angle_max_rad", 1.2))
    p_max = float(cal.get("psi_max", 82.0))
    out: Dict[int, float] = {}
    for entry in data.get("bays", []):
        if "needle_angle_rad" not in entry:
            continue
        bid = int(entry["id"])
        angle = float(entry["needle_angle_rad"])
        out[bid] = needle_angle_to_psi(angle, a_min, p_min, a_max, p_max)
    return out


def _pick_run(runs: List[MissionRun], run_index: int) -> MissionRun:
    completed = [r for r in runs if r.completed is not None]
    if not completed:
        raise SystemExit("No completed mission runs found in log.")
    if run_index < 0:
        return completed[run_index]
    if run_index >= len(completed):
        raise SystemExit(f"Run index {run_index} out of range ({len(completed)} completed runs).")
    return completed[run_index]


def format_report(run: MissionRun, truth: Dict[int, float], expected_bays: int) -> str:
    lines: List[str] = []
    lines.append("Mission metrics report")
    lines.append("=" * 40)

    if run.started and run.completed:
        duration = (run.completed - run.started).total_seconds()
        lines.append(f"Mission time: {duration:.0f} s ({run.started} -> {run.completed})")
    else:
        lines.append("Mission time: incomplete run")

    bays_visited = len(run.gauges)
    lines.append(f"Bays inspected: {bays_visited}/{expected_bays}")
    lines.append(f"Patrol success: {100.0 if bays_visited >= expected_bays else bays_visited / expected_bays * 100:.0f}%")

    qr_rate = len(set(run.qr_bays)) / expected_bays * 100 if expected_bays else 0.0
    lines.append(f"QR detections: {len(set(run.qr_bays))}/{expected_bays} ({qr_rate:.0f}%)")

    expected_flips = sum(1 for bid, psi in truth.items() if psi > 60.0)
    flips = len(set(run.switch_bays))
    flip_rate = flips / expected_flips * 100 if expected_flips else 100.0
    lines.append(f"Switch flips: {flips}/{expected_flips} ({flip_rate:.0f}%)")

    lines.append("")
    lines.append("Gauge accuracy (predicted vs ground truth)")
    lines.append("-" * 40)
    errors: List[float] = []
    for bid in sorted(truth):
        if bid not in run.gauges:
            lines.append(f"  Bay {bid}: missing reading")
            continue
        pred = run.gauges[bid]
        gt = truth[bid]
        err_pct = abs(pred - gt) / gt * 100 if gt else 0.0
        errors.append(err_pct)
        lines.append(f"  Bay {bid}: {pred:.0f} vs {gt:.1f} PSI ({err_pct:.1f}% error)")

    if errors:
        avg_err = sum(errors) / len(errors)
        lines.append(f"  Mean gauge error: {avg_err:.1f}%")

    lines.append("")
    lines.append("Notes: map overlap and long-run drift require separate SLAM tests.")
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Report metrics from mission.log")
    parser.add_argument(
        "--log",
        default="logs/mission.log",
        help="Path to mission log (default: ros2_ws/logs/mission.log)",
    )
    parser.add_argument(
        "--bays",
        default="",
        help="Path to bays.yaml (default: package share config)",
    )
    parser.add_argument(
        "--run",
        type=int,
        default=-1,
        help="Completed run index (-1 = latest)",
    )
    parser.add_argument(
        "--out",
        default="",
        help="Write report to this file as well as stdout",
    )
    args = parser.parse_args(argv)

    log_path = Path(args.log)
    if not log_path.is_file():
        raise SystemExit(f"Log not found: {log_path}")

    bays_path = Path(args.bays) if args.bays else None
    if bays_path is None or not bays_path.is_file():
        try:
            from ament_index_python.packages import get_package_share_directory

            bays_path = Path(get_package_share_directory("inspection_robot")) / "config" / "bays.yaml"
        except Exception:
            bays_path = Path(__file__).resolve().parents[1] / "config" / "bays.yaml"

    if not bays_path.is_file():
        raise SystemExit(f"bays.yaml not found: {bays_path}")

    data = yaml.safe_load(bays_path.read_text(encoding="utf-8"))
    expected_bays = len(data.get("bays", []))
    truth = _ground_truth_psi(bays_path)

    runs = _split_runs(log_path.read_text(encoding="utf-8"))
    run = _pick_run(runs, args.run)
    report = format_report(run, truth, expected_bays)
    print(report)

    if args.out:
        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(report + "\n", encoding="utf-8")
        print(f"\nWrote {out_path}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
