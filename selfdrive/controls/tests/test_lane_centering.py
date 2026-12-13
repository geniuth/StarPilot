from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.lane_centering import LaneCenteringController, get_lane_centering_visual_direction


_V_EGO = 20.0
_XS = np.linspace(0.0, 50.0, 52)


def _path(y, y_std=0.1):
  return SimpleNamespace(
    x=_XS.copy(),
    y=np.full_like(_XS, float(y)),
    yStd=np.full_like(_XS, float(y_std)),
  )


def _model(left=-1.8, right=1.8, model_y=0.0, lane_prob=0.9, lane_std=0.1, path_std=0.1, lane_change=0):
  return SimpleNamespace(
    laneLines=[_path(0.0), _path(left), _path(right), _path(0.0)],
    laneLineProbs=[0.0, lane_prob, lane_prob, 0.0],
    laneLineStds=[0.0, lane_std, lane_std, 0.0],
    position=_path(model_y, path_std),
    meta=SimpleNamespace(laneChangeState=lane_change),
  )


def _update(controller, model, *, offset=0.0, authority=1.0, enabled=True, active=True, valid=True, speed=_V_EGO,
            pause_on_signal=False, turn_signal_active=False, driver_override=False):
  return controller.update(0.0, model, speed, enabled, offset, authority, active, valid,
                           pause_on_signal, turn_signal_active, driver_override)


def _converge(model, *, offset=0.0, authority=1.0):
  controller = LaneCenteringController()
  output = 0.0
  for _ in range(300):
    output = _update(controller, model, offset=offset, authority=authority)
  return controller, output


@pytest.mark.parametrize(
  "kwargs",
  [
    {"enabled": False},
    {"active": False},
    {"valid": False},
    {"speed": 4.9},
  ],
)
def test_hard_gates_are_noop(kwargs):
  assert _update(LaneCenteringController(), _model(left=-1.5, right=2.1), **kwargs) == 0.0


def test_lane_change_is_noop():
  assert _update(LaneCenteringController(), _model(left=-1.5, right=2.1, lane_change=1)) == 0.0


def test_turn_signal_fades_lane_centering_correction():
  model = _model(left=-1.5, right=2.1)
  controller, centered = _converge(model, authority=0.0)
  fading = _update(controller, model, authority=0.0, pause_on_signal=True, turn_signal_active=True)
  assert 0.0 < fading < centered

  for _ in range(300):
    fading = _update(controller, model, authority=0.0, pause_on_signal=True, turn_signal_active=True)
  assert abs(fading) < 1e-6


def test_turn_signal_pause_can_be_disabled():
  model = _model(left=-1.5, right=2.1)
  _, output = _converge(model, authority=0.0)
  controller, _ = _converge(model, authority=0.0)
  signaled = _update(controller, model, authority=0.0, turn_signal_active=True)
  assert signaled == pytest.approx(output, abs=1e-7)


def test_driver_override_clears_filtered_correction():
  model = _model(left=-1.5, right=2.1)
  controller, centered = _converge(model, authority=0.0)
  assert centered > 0.0

  overridden = _update(controller, model, authority=0.0, driver_override=True)
  assert overridden == 0.0

  reacquired = _update(controller, model, authority=0.0)
  assert 0.0 < reacquired < centered


@pytest.mark.parametrize(
  "field,value",
  [
    ("prob", np.nan),
    ("prob", 1.1),
    ("std", np.nan),
    ("std", -0.1),
  ],
)
def test_invalid_lane_confidence_is_rejected(field, value):
  model = _model(left=-1.5, right=2.1)
  values = model.laneLineProbs if field == "prob" else model.laneLineStds
  values[1] = value
  assert _update(LaneCenteringController(), model) == 0.0


def test_input_must_cover_lookahead():
  model = _model(left=-1.5, right=2.1)
  model.laneLines[1].x = model.laneLines[1].x[:10]
  model.laneLines[1].y = model.laneLines[1].y[:10]
  assert _update(LaneCenteringController(), model) == 0.0


def test_lane_center_error_steers_toward_center():
  _, right = _converge(_model(left=-1.5, right=2.1), authority=0.0)
  _, left = _converge(_model(left=-2.1, right=1.5), authority=0.0)
  assert right > 0.0
  assert left < 0.0


def test_small_center_error_does_not_chatter():
  _, output = _converge(_model(left=-1.75, right=1.85), authority=0.0)
  assert output == 0.0


def test_offset_direction():
  _, right = _converge(_model(), offset=0.2, authority=0.0)
  _, left = _converge(_model(), offset=-0.2, authority=0.0)
  assert right > 0.0
  assert left < 0.0


def test_offset_is_reduced_in_narrow_lane():
  narrow = _model(left=-1.3, right=1.3)
  _, at_safe_limit = _converge(narrow, offset=0.2, authority=0.0)
  _, above_safe_limit = _converge(narrow, offset=0.3, authority=0.0)
  assert np.isclose(at_safe_limit, above_safe_limit)


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_confident_e2e_path_retains_bounded_lane_correction(direction):
  model = _model(left=-2.4, right=2.4, model_y=direction * 0.6, path_std=0.1)
  _, lane_authority = _converge(model, authority=0.0)
  _, e2e_authority = _converge(model, authority=1.0)
  assert lane_authority * direction < 0.0
  assert e2e_authority == pytest.approx(0.2 * lane_authority)


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_e2e_retains_more_lane_correction_near_boundary(direction):
  model = _model(model_y=direction * 0.8, path_std=0.1)
  _, lane_authority = _converge(model, authority=0.0)
  _, e2e_authority = _converge(model, authority=1.0)
  assert e2e_authority == pytest.approx(0.5 * lane_authority)


def test_e2e_boundary_authority_blends_continuously():
  fractions = []
  for clearance in np.linspace(1.55, 1.05, 101):
    model = _model(left=-2.4, right=2.4, model_y=-2.4 + clearance)
    lane_valid, lane_authority = LaneCenteringController._raw_correction(model, _V_EGO, 0.0, 0.0)
    e2e_valid, e2e_authority = LaneCenteringController._raw_correction(model, _V_EGO, 0.0, 1.0)
    assert lane_valid and e2e_valid
    fractions.append(e2e_authority / lane_authority)
  assert fractions[0] == pytest.approx(0.2)
  assert fractions[-1] == pytest.approx(0.5)
  assert np.all(np.diff(fractions) >= -1e-9)
  assert np.max(np.diff(fractions)) < 0.004


@pytest.mark.parametrize("line", [1, 2])
def test_e2e_boundary_correction_requires_both_lane_lines(line):
  model = _model(model_y=-0.8)
  assert _update(LaneCenteringController(), model) > 0.0
  model.laneLineProbs[line] = 0.59
  assert _update(LaneCenteringController(), model) == 0.0


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_e2e_boundary_correction_remains_capped_and_yields_to_driver(direction):
  model = _model(model_y=direction * 2.0)
  controller, output = _converge(model)
  assert output * direction < 0.0
  assert abs(output) <= 0.004 * 0.30
  assert _update(controller, model, driver_override=True) == 0.0


def test_uncertain_e2e_path_does_not_break_in():
  model = _model(left=-1.0, right=2.6, model_y=0.0, path_std=0.6)
  _, lane_only = _converge(model, authority=0.0)
  _, output = _converge(model, authority=1.0)
  assert output == pytest.approx(lane_only)


def test_e2e_authority_blends_lane_correction():
  model = _model(left=-1.2, right=2.4, model_y=0.0, path_std=0.1)
  _, lane_only = _converge(model, authority=0.0)
  _, blended = _converge(model, authority=0.5)
  _, e2e = _converge(model, authority=1.0)
  assert lane_only > blended > e2e >= 0.0


def test_confident_e2e_authority_starts_before_large_offset():
  model = _model(left=-1.7, right=2.1, model_y=0.0, path_std=0.1)
  _, lane_only = _converge(model, authority=0.0)
  _, e2e = _converge(model, authority=1.0)
  assert lane_only > e2e > 0.0


def test_confidence_loss_drops_filtered_correction():
  controller, output = _converge(_model(left=-1.5, right=2.1), authority=0.0)
  assert output > 0.0
  fading = _update(controller, _model(left=-1.5, right=2.1, lane_prob=0.2), authority=0.0)
  assert 0.0 < fading < output

  for _ in range(300):
    fading = _update(controller, _model(left=-1.5, right=2.1, lane_prob=0.2), authority=0.0)
  assert abs(fading) < 1e-6


def test_correction_is_smoothed_and_capped():
  controller = LaneCenteringController()
  model = _model(left=0.0, right=3.0, path_std=0.6)
  first = _update(controller, model, authority=0.0)
  _, steady = _converge(model, authority=0.0)
  assert 0.0 < first < steady
  assert np.isclose(steady, 0.004 * 0.30, atol=1e-6)


def test_visual_direction_matches_curvature_sign():
  # Positive curvature is right in this tree's convention.
  assert get_lane_centering_visual_direction(_model(left=-1.5, right=2.1), _V_EGO, 0.0, 0.0, True, True) == 1
  assert get_lane_centering_visual_direction(_model(left=-2.1, right=1.5), _V_EGO, 0.0, 0.0, True, True) == -1


def test_visual_direction_requires_both_primary_lane_lines():
  model = _model(left=-1.5, right=2.1)
  model.laneLineProbs[2] = 0.2
  assert get_lane_centering_visual_direction(model, _V_EGO, 0.0, 0.0, True, True) == 0


def test_visual_direction_uses_filtered_correction_in_deadband():
  model = _model()
  assert get_lane_centering_visual_direction(model, _V_EGO, 0.0, 0.0, True, True, applied_correction=0.001) == 1


def test_visual_direction_follows_applied_correction():
  model = _model(left=-1.5, right=2.1)
  assert get_lane_centering_visual_direction(model, _V_EGO, 0.0, 0.0, True, True, applied_correction=-0.001) == -1


# Low-speed lane-line centering (below 5 m/s)

_LOW_V = 2.5
_LOW_CAP = 0.004 * 0.30


def _low(controller, model, *, speed=_LOW_V, model_curvature=0.0, enabled=False, active=True, valid=True,
         turn_signal_active=False, driver_override=False):
  return controller.update(model_curvature, model, speed, enabled, 0.0, 1.0, active, valid,
                           True, turn_signal_active, driver_override, low_speed_enabled=True) - model_curvature


def _low_converge(model, controller=None, n=1000, **kwargs):
  controller = controller or LaneCenteringController()
  output = 0.0
  for _ in range(n):
    output = _low(controller, model, **kwargs)
  return controller, output


def test_low_speed_is_off_unless_requested():
  model = _model(left=-1.2, right=1.9)
  controller = LaneCenteringController()
  for _ in range(300):
    assert _update(controller, model, speed=_LOW_V) == 0.0


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_low_speed_steers_toward_lane_center_without_toggle(direction):
  # Lane center 0.35 m to one side; the LaneCentering toggle is off (enabled=False).
  model = _model(left=-1.55 + direction * 0.35, right=1.55 + direction * 0.35)
  _, output = _low_converge(model)
  assert output * direction > 0.0
  assert abs(output) <= _LOW_CAP + 1e-9


def test_low_speed_ignores_model_path():
  # At crawl speed behind a close lead the model path is a few metres long; only lane lines count.
  lane = dict(left=-1.2, right=1.9)
  _, straight = _low_converge(_model(**lane, model_y=0.0))
  _, offset_path = _low_converge(_model(**lane, model_y=1.5, path_std=0.1))
  assert straight == pytest.approx(offset_path)


def test_low_speed_small_error_is_deadbanded():
  _, output = _low_converge(_model(left=-1.5, right=1.68))
  assert output == 0.0


def test_low_speed_leaves_comfortable_offset_alone():
  # 3.4 m lane, 0.35 m left of centre (e.g. keeping off trucks): nearest line still 1.35 m away.
  _, output = _low_converge(_model(left=-1.35, right=2.05))
  assert output == 0.0


def test_low_speed_corrects_same_offset_in_narrow_lane():
  # 2.9 m lane, 0.35 m right of centre: the right line is 1.10 m from the car centre.
  _, output = _low_converge(_model(left=-1.8, right=1.1))
  assert output < 0.0


def test_low_speed_tunnel_scene_steers_left():
  # Route 00000169 seg 23 at t=43.6 s: lane L -2.10 / R +0.96 (car 0.57 m right of centre).
  _, output = _low_converge(_model(left=-2.10, right=0.96))
  assert output == pytest.approx(-_LOW_CAP, abs=1e-6)


def test_low_speed_is_capped():
  _, output = _low_converge(_model(left=-0.5, right=2.6))
  assert output == pytest.approx(_LOW_CAP, abs=1e-6)


@pytest.mark.parametrize("speed,expected", [(0.3, 0.0), (1.0, 0.5), (3.0, 1.0), (4.75, 0.5)])
def test_low_speed_fades_with_speed(speed, expected):
  model = _model(left=-0.5, right=2.6)
  _, output = _low_converge(model, speed=speed)
  assert output == pytest.approx(expected * _LOW_CAP, abs=1e-6)


def test_low_speed_hands_off_at_normal_speed_without_step():
  model = _model(left=-0.5, right=2.6)
  controller, _ = _low_converge(model, speed=3.0)
  near = _low(controller, model, speed=4.999)
  assert abs(near) < 1e-5
  # Above the window the normal mode applies; with the toggle off it is a no-op.
  assert _low(controller, model, speed=5.0) == 0.0


def test_low_speed_hands_off_to_enabled_normal_mode_from_zero():
  model = _model(left=-0.5, right=2.6, path_std=0.6)
  controller, _ = _low_converge(model, speed=3.0)
  first = _low(controller, model, speed=5.0, enabled=True)
  _, steady = _low_converge(model, speed=5.0, enabled=True)
  assert 0.0 < first < steady


@pytest.mark.parametrize("gate", [
  {"turn_signal_active": True},
  {"model_curvature": 0.005},
])
def test_low_speed_fades_out_when_turning(gate):
  model = _model(left=-0.5, right=2.6)
  controller, centered = _low_converge(model)
  assert centered > 0.0
  fading = _low(controller, model, **gate)
  assert 0.0 < fading < centered
  _, faded = _low_converge(model, controller=controller, **gate)
  assert abs(faded) < 1e-6


@pytest.mark.parametrize("gate", [{"driver_override": True}, {"active": False}, {"valid": False}])
def test_low_speed_hard_gates_reset(gate):
  model = _model(left=-0.5, right=2.6)
  controller, centered = _low_converge(model)
  assert centered > 0.0
  assert _low(controller, model, **gate) == 0.0
  assert 0.0 < _low(controller, model) < centered


def test_low_speed_lane_change_resets():
  controller, centered = _low_converge(_model(left=-0.5, right=2.6))
  assert centered > 0.0
  assert _low(controller, _model(left=-0.5, right=2.6, lane_change=1)) == 0.0


@pytest.mark.parametrize("model_kwargs", [
  {"left": -0.5, "right": 2.6, "lane_prob": 0.75},   # not confident enough for low speed
  {"left": -1.8, "right": 2.6},                      # 4.4 m: fork, merge or turn pocket
  {"left": -0.5, "right": 2.6, "lane_std": 0.4},
])
def test_low_speed_requires_clear_lane(model_kwargs):
  _, output = _low_converge(_model(**model_kwargs))
  assert output == 0.0


def test_low_speed_lane_lines_must_reach_lookahead():
  model = _model(left=-0.5, right=2.6)
  short = _XS < 7.0
  model.laneLines[2].x = model.laneLines[2].x[short]
  model.laneLines[2].y = model.laneLines[2].y[short]
  _, output = _low_converge(model)
  assert output == 0.0


def test_low_speed_lane_clearance_is_vw_meb_only():
  from opendbc.car.volkswagen.values import VolkswagenFlags
  from openpilot.selfdrive.controls.lib.latcontrol_vehicle_tunes import uses_low_speed_lane_clearance
  assert uses_low_speed_lane_clearance(SimpleNamespace(brand="volkswagen", flags=int(VolkswagenFlags.MEB.value)))
  assert not uses_low_speed_lane_clearance(SimpleNamespace(brand="volkswagen", flags=0))
  assert not uses_low_speed_lane_clearance(SimpleNamespace(brand="hyundai", flags=int(VolkswagenFlags.MEB.value)))
