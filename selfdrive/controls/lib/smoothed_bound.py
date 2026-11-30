"""Rate-limited engage/release for planner accel caps and floors.

The longitudinal planner layers heuristic caps (min) and floors (max) on top of the MPC
target. Several of them switch on and off from one 20 Hz update to the next, so the
target jumps 0.3-0.7 m/s^2 in 50 ms, and when the condition flickers the brake pulses.
That was measured on VW ID.4 2026-11-30 (routes 00000167/00000169): about 55% of
one-update aTarget steps > 0.15 came from the close-lead brake cap switching on.

SmoothedBound keeps the bound's intent, but limits how far it may move the output per
update: it pulls away from the previous output by at most `tighten_step` and gives
back at most `relax_step`. A cap at or below `urgent` (a floor at or above it) is
applied at once, so real emergencies are not delayed.
"""
import math


class SmoothedBound:
  def __init__(self, tighten_step: float, relax_step: float, *, floor: bool = False, urgent: float | None = None):
    self.tighten_step = float(tighten_step)
    self.relax_step = float(relax_step)
    self.sign = -1.0 if floor else 1.0   # floors are handled as caps on the negated value
    self.urgent = None if urgent is None else float(urgent)
    self.state: float | None = None      # in cap space (sign * value)

  @property
  def active(self) -> bool:
    return self.state is not None

  def reset(self) -> None:
    self.state = None

  def update(self, raw: float | None, prev_output: float, unbounded_output: float) -> float | None:
    """Return the bound to apply this update (cap: use min(), floor: use max()), or None.

    raw: the bound the planner computed this update, None when it is not asking for one.
    prev_output: the planner output from the previous update.
    unbounded_output: this update's output before the bound is applied.
    """
    s = self.sign
    prev = s * float(prev_output)
    out = s * float(unbounded_output)
    raw_c = None if raw is None or not math.isfinite(raw) else s * float(raw)

    if raw_c is not None and self.urgent is not None and raw_c <= s * self.urgent:
      self.state = raw_c
      return s * raw_c

    target = math.inf if raw_c is None else max(raw_c, prev - self.tighten_step)
    if self.state is not None:
      target = min(target, self.state + self.relax_step)

    if not math.isfinite(target) or target >= out:
      self.state = None
      return None
    self.state = target
    return s * target
