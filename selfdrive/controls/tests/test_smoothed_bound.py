import pytest

from openpilot.selfdrive.controls.lib.smoothed_bound import SmoothedBound


def _run_cap(bound, raws, unbounded):
  """Simulate the planner: output = min(unbounded, cap) each update."""
  prev, outs = unbounded[0], []
  for raw, raw_out in zip(raws, unbounded, strict=True):
    cap = bound.update(raw, prev, raw_out)
    prev = raw_out if cap is None else min(raw_out, cap)
    outs.append(prev)
  return outs


def test_no_bound_is_noop():
  b = SmoothedBound(0.12, 0.08)
  assert b.update(None, 0.3, 0.3) is None
  assert not b.active


def test_cap_engages_at_bounded_rate():
  # MPC wants +0.5; the close-lead cap suddenly asks for -0.2 (the 2026-11-30 step pattern).
  outs = _run_cap(SmoothedBound(0.12, 0.08), [None] + [-0.2] * 10, [0.5] * 11)
  steps = [a - b for a, b in zip(outs[:-1], outs[1:], strict=True)]
  assert max(steps) <= 0.12 + 1e-9
  assert outs[-1] == pytest.approx(-0.2)


def test_cap_releases_at_bounded_rate():
  b = SmoothedBound(0.12, 0.08)
  outs = _run_cap(b, [-0.4] * 20 + [None] * 20, [0.3] * 40)
  rises = [b_ - a for a, b_ in zip(outs[:-1], outs[1:], strict=True)]
  assert max(rises) <= 0.08 + 1e-9
  assert outs[-1] == pytest.approx(0.3)
  assert not b.active


def test_flickering_cap_does_not_pulse():
  # On/off every update used to make the target ping-pong by ~0.25 m/s^2.
  raws = [-0.45 if i % 2 else None for i in range(40)]
  outs = _run_cap(SmoothedBound(0.12, 0.08), raws, [-0.2] * 40)
  late = outs[10:]
  assert max(late) - min(late) <= 0.12 + 1e-9


def test_urgent_cap_applies_immediately():
  b = SmoothedBound(0.12, 0.08, urgent=-0.8)
  assert b.update(-1.5, 0.4, 0.4) == pytest.approx(-1.5)
  assert b.active


def test_deeper_unbounded_output_is_not_limited():
  # The bound never makes braking weaker than what the planner already asks for.
  b = SmoothedBound(0.12, 0.08)
  assert b.update(-0.3, -1.0, -1.0) is None


def test_floor_mirrors_cap():
  f = SmoothedBound(0.08, 0.12, floor=True)
  prev, outs = -0.45, []
  for raw in [-0.2] * 10:
    floor = f.update(raw, prev, -0.45)
    prev = -0.45 if floor is None else max(-0.45, floor)
    outs.append(prev)
  rises = [b - a for a, b in zip([-0.45] + outs[:-1], outs, strict=True)]
  assert max(rises) <= 0.08 + 1e-9
  assert outs[-1] == pytest.approx(-0.2)


def test_floor_release_returns_to_braking_gradually():
  f = SmoothedBound(0.08, 0.12, floor=True)
  prev = -0.2
  f.update(-0.2, -0.45, -0.45)
  f.state = 0.2  # floor fully engaged at -0.2 (cap space is negated)
  outs = []
  for _ in range(10):
    floor = f.update(None, prev, -0.45)
    prev = -0.45 if floor is None else max(-0.45, floor)
    outs.append(prev)
  drops = [a - b for a, b in zip([-0.2] + outs[:-1], outs, strict=True)]
  assert max(drops) <= 0.12 + 1e-9
  assert outs[-1] == pytest.approx(-0.45)
  assert not f.active


def test_reset_clears_state():
  b = SmoothedBound(0.12, 0.08)
  b.update(-0.3, 0.0, 0.0)
  assert b.active
  b.reset()
  assert not b.active
