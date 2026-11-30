#!/usr/bin/env python3
"""Find "staged braking" in rlogs: decel that lets go and bites again within a few seconds.

Run on the device from /data/openpilot (or anywhere with cereal on PYTHONPATH and the rlogs):
  python3 tools/decel_pulse_report.py                  # latest route in /data/media/0/realdata
  python3 tools/decel_pulse_report.py <route-prefix>   # e.g. 0000012a--5d1c3b9e7f
  python3 tools/decel_pulse_report.py --dir <path>     # a folder of <route>--<seg>/rlog[.zst|.bz2]

For each pulse it reports whether the planner's own target (longitudinalPlan.aTarget) pulsed too, and
whether Conditional Experimental Mode switched (starpilotPlan.experimentalMode) around it, so the cause
can be told apart: CEM handoff, planner/MPC, or the PID/actuator path.
"""
import argparse
import bz2
import re
import subprocess
import sys
from bisect import bisect_left
from pathlib import Path

from cereal import log

REALDATA = Path("/data/media/0/realdata")
SEG_RE = re.compile(r"^(?P<route>.+)--(?P<seg>\d+)$")

MIN_SPEED = 5.0         # m/s, ignore creeping in queues
DECEL_MIN = -0.3        # m/s^2, a trough must be at least this much braking
PULSE_RELEASE = 0.25    # m/s^2, how much the brake must let go between two troughs
PULSE_MAX_GAP = 4.0     # s between the two troughs
SMOOTH_S = 0.2
CEM_WINDOW = (-1.0, 0.5)  # s, a mode switch this close to the release counts as the cause


def read_events(path: Path):
  raw = path.read_bytes()
  if path.suffix == ".bz2":
    raw = bz2.decompress(raw)
  elif path.suffix == ".zst":
    try:
      import zstandard
      raw = zstandard.ZstdDecompressor().stream_reader(raw).read()
    except ImportError:
      raw = subprocess.run(["zstd", "-dc", str(path)], check=True, capture_output=True).stdout
  return log.Event.read_multiple_bytes(raw)


def segment_dirs(root: Path, route: str | None):
  segs = {}
  for d in root.iterdir():
    m = SEG_RE.match(d.name)
    if m and d.is_dir():
      segs.setdefault(m["route"], []).append((int(m["seg"]), d))
  if not segs:
    sys.exit(f"no segments in {root}")
  if route is None:
    route = max(segs, key=lambda r: max(d.stat().st_mtime for _, d in segs[r]))
  elif route not in segs:
    hits = [r for r in segs if r.startswith(route)]
    if len(hits) != 1:
      sys.exit(f"route {route!r} matches {hits or 'nothing'}")
    route = hits[0]
  return route, [d for _, d in sorted(segs[route])]


def rlog_in(seg: Path) -> Path | None:
  for name in ("rlog.zst", "rlog.bz2", "rlog"):
    if (seg / name).exists():
      return seg / name
  return None


def collect(seg_paths):
  s = {k: [] for k in ("cc", "cs", "plan", "mode", "lead")}
  for seg in seg_paths:
    path = rlog_in(seg)
    if path is None:
      print(f"  skip {seg.name}: no rlog", file=sys.stderr)
      continue
    try:
      for ev in read_events(path):
        t = ev.logMonoTime * 1e-9
        w = ev.which()
        if w == "carControl":
          a = ev.carControl.actuators
          s["cc"].append((t, a.accel, str(a.longControlState), ev.carControl.longActive))
        elif w == "carState":
          s["cs"].append((t, ev.carState.vEgo, ev.carState.aEgo))
        elif w == "longitudinalPlan":
          s["plan"].append((t, ev.longitudinalPlan.aTarget))
        elif w == "starpilotPlan":
          s["mode"].append((t, ev.starpilotPlan.experimentalMode))
        elif w == "radarState":
          lead = ev.radarState.leadOne
          s["lead"].append((t, lead.status, lead.dRel, lead.vLead))
    except Exception as e:  # a segment cut by power loss still has useful events before the cut
      print(f"  {seg.name}: read stopped early ({e})", file=sys.stderr)
  for v in s.values():
    v.sort(key=lambda x: x[0])
  return s


def at(series, t, idx=1):
  if not series:
    return None
  i = min(max(bisect_left(series, (t,)), 0), len(series) - 1)
  return series[i][idx]


def smooth(ts, xs, window):
  out, j, acc = [], 0, 0.0
  for i, t in enumerate(ts):
    acc += xs[i]
    while ts[j] < t - window:
      acc -= xs[j]
      j += 1
    out.append(acc / (i - j + 1))
  return out


def find_pulses(ts, xs, speed_of):
  """trough -> release peak -> trough, braking at both troughs, while moving."""
  ys = smooth(ts, xs, SMOOTH_S)
  ext = []  # alternating local extrema (t, value, kind)
  for i in range(1, len(ys) - 1):
    kind = "min" if ys[i] < ys[i - 1] and ys[i] <= ys[i + 1] else "max" if ys[i] > ys[i - 1] and ys[i] >= ys[i + 1] else None
    if kind is None:
      continue
    if ext and ext[-1][2] == kind:
      if (kind == "min") == (ys[i] < ext[-1][1]):
        ext[-1] = (ts[i], ys[i], kind)
      continue
    ext.append((ts[i], ys[i], kind))
  pulses = []
  for (t0, a0, k0), (t1, a1, _), (t2, a2, _) in zip(ext, ext[1:], ext[2:], strict=False):
    if k0 != "min" or t2 - t0 > PULSE_MAX_GAP or a0 > DECEL_MIN or a2 > DECEL_MIN:
      continue
    if a1 - max(a0, a2) < PULSE_RELEASE or (speed_of(t1) or 0.0) < MIN_SPEED:
      continue
    pulses.append((t0, a0, t1, a1, t2, a2))
  return pulses


def mode_switches(mode):
  return [(t, m) for (t, m), (_, prev) in zip(mode[1:], mode, strict=False) if m != prev]


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("route", nargs="?")
  ap.add_argument("--dir", type=Path, default=REALDATA)
  ap.add_argument("--top", type=int, default=12)
  args = ap.parse_args()

  route, segs = segment_dirs(args.dir, args.route)
  print(f"route {route}: {len(segs)} segments")
  s = collect(segs)
  if not s["cc"]:
    sys.exit("no carControl in these logs")

  t_start = s["cc"][0][0]
  active = [r for r in s["cc"] if r[3]]
  speed_of = lambda t: at(s["cs"], t, 1)  # noqa: E731
  cmd = find_pulses([r[0] for r in active], [r[1] for r in active], speed_of)
  felt = find_pulses([r[0] for r in s["cs"]], [r[2] for r in s["cs"]], speed_of)
  plan_ts = [r[0] for r in s["plan"]]
  plan_pulses = find_pulses(plan_ts, [r[1] for r in s["plan"]], speed_of) if plan_ts else []
  switches = mode_switches(s["mode"])

  def near(events, t, lo, hi):
    return [e for e in events if lo <= e[0] - t <= hi]

  drive_min = (s["cc"][-1][0] - t_start) / 60
  on_ratio = sum(1 for _, m in s["mode"] if m) / max(len(s["mode"]), 1)
  long_min = len(active) / 100 / 60
  print(f"drive {drive_min:.1f} min, long active {long_min:.1f} min, CEM on {on_ratio:.0%} of the time, {len(switches)} CEM switches")
  print(f"staged-braking pulses: command {len(cmd)}, felt (aEgo) {len(felt)}, planner aTarget {len(plan_pulses)}")
  if not cmd:
    return

  with_cem = with_plan = neither = 0
  rows = []
  for p in cmd:
    t0, a0, t1, a1, t2, a2 = p
    sw = near(switches, t1, *CEM_WINDOW)
    in_plan = any(q[0] <= t1 <= q[4] for q in plan_pulses)
    with_cem += bool(sw)
    with_plan += in_plan
    neither += not sw and not in_plan
    lead_status = at(s["lead"], t1, 1)
    lead = f"{at(s['lead'], t1, 2):5.1f}m {at(s['lead'], t1, 3) * 3.6:5.1f}kph" if lead_status else "  no lead    "
    cem = ",".join(f"{'ON' if m else 'off'}@{t - t1:+.1f}s" for t, m in sw) or "-"
    trace = f"{a0:+5.2f} -> {a1:+5.2f} -> {a2:+5.2f}"
    line = f"{(t1 - t_start) / 60:6.2f}  {speed_of(t1) * 3.6:5.0f}  {trace}  {t2 - t0:4.1f}s  {'yes' if in_plan else 'no ':3}   {lead}  {cem}"
    rows.append((a1 - max(a0, a2), t1, line))
  n = len(cmd)
  print(f"  around a CEM switch: {with_cem}/{n} ({with_cem / n:.0%})")
  print(f"  planner aTarget pulsed too: {with_plan}/{n} ({with_plan / n:.0%})")
  print(f"  neither (PID / actuator path): {neither}/{n}")
  print(f"\nlargest {min(args.top, n)} (min  km/h  accel trough->release->trough m/s^2  span  plan  lead  CEM switch):")
  for _, _, line in sorted(rows, reverse=True)[:args.top]:
    print("  " + line)


if __name__ == "__main__":
  main()
