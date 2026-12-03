"""VW MEB soft hold (selfdrive/car/soft_hold.py) and its pieces in the car interface and longcontrol."""
from types import SimpleNamespace

import pytest

from cereal import car
from opendbc.car import ButtonType, gen_empty_fingerprint, get_safety_config, structs
from opendbc.car.volkswagen.interface import CarInterface as VolkswagenCarInterface
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.soft_hold import (
  SOFT_HOLD_ARM_TIME,
  SOFT_HOLD_DRIVE_SETTLE_TIME,
  SOFT_HOLD_ENGAGE_TIMEOUT,
  SoftHold,
  soft_hold_available,
)
from openpilot.selfdrive.controls.lib.longcontrol import LongControl, LongCtrlState

GearShifter = structs.CarState.GearShifter
SAFETY_FLAGS = int(VolkswagenSafetyFlags.LONG_CONTROL | VolkswagenSafetyFlags.MEB_SOFT_HOLD)


def meb_cp(safety_flags=SAFETY_FLAGS, long=True, flags=int(VolkswagenFlags.MEB)):
  CP = structs.CarParams()
  CP.brand = "volkswagen"
  CP.flags = flags
  CP.openpilotLongitudinalControl = long
  CP.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.volkswagenMeb, safety_flags)]
  return CP


def car_state(*, brake=False, gas=False, v=0.0, gear=GearShifter.drive, main=True, parking_brake=False, buttons=()):
  CS = structs.CarState()
  CS.brakePressed = brake
  CS.gasPressed = gas
  CS.vEgo = v
  CS.vEgoRaw = v
  CS.standstill = v == 0.0
  CS.gearShifter = gear
  CS.cruiseState.available = main
  CS.parkingBrake = parking_brake
  CS.buttonEvents = [structs.CarState.ButtonEvent(pressed=pressed, type=t) for t, pressed in buttons]
  return CS


def frames(seconds):
  return int(round(seconds / DT_CTRL))


def settled(hold=None):
  """A SoftHold that has been in D long enough to arm."""
  hold = hold or SoftHold(meb_cp())
  for _ in range(frames(SOFT_HOLD_DRIVE_SETTLE_TIME) + 1):
    hold.update(car_state(v=5.0), False)
  return hold


def hold_brake(hold, seconds, enabled=False, **kw):
  out = []
  for _ in range(frames(seconds)):
    out.append(hold.update(car_state(brake=True, **kw), enabled))
  return out


def engage(hold):
  hold_brake(hold, SOFT_HOLD_ARM_TIME + 0.05)
  request_enable, request_cancel = hold.update(car_state(), False)
  assert request_enable and not request_cancel and hold.active
  hold.update(car_state(), True)  # selfdrived engaged
  return hold


def test_only_meb_openpilot_long_with_the_panda_flag():
  assert soft_hold_available(meb_cp())
  assert not soft_hold_available(meb_cp(safety_flags=int(VolkswagenSafetyFlags.LONG_CONTROL)))
  assert not soft_hold_available(meb_cp(long=False))
  assert not soft_hold_available(meb_cp(flags=0))
  other = meb_cp()
  other.brand = "hyundai"
  assert not soft_hold_available(other)
  assert SoftHold(meb_cp(safety_flags=int(VolkswagenSafetyFlags.LONG_CONTROL))).update(car_state(), False) == (False, False)


def test_held_stop_then_release_asks_to_engage_and_holds():
  hold = settled()
  assert not any(req for req, _ in hold_brake(hold, SOFT_HOLD_ARM_TIME + 0.05))
  assert hold.update(car_state(), False) == (True, False)
  assert hold.active
  for _ in range(100):
    assert hold.update(car_state(), True) == (False, False)
  assert hold.active


def test_short_press_does_not_arm():
  hold = settled()
  hold_brake(hold, SOFT_HOLD_ARM_TIME - 0.1)
  assert hold.update(car_state(), False) == (False, False)
  assert not hold.active


def test_moving_or_engaged_press_does_not_arm():
  hold = settled()
  hold_brake(hold, 2.0, v=1.0)
  assert hold.update(car_state(v=1.0), False) == (False, False)
  hold_brake(hold, 2.0, enabled=True)
  assert hold.update(car_state(), True) == (False, False)


def test_not_right_after_shifting_into_drive():
  hold = SoftHold(meb_cp())
  hold.update(car_state(gear=GearShifter.park), False)
  hold_brake(hold, SOFT_HOLD_DRIVE_SETTLE_TIME - 1.0)
  assert hold.update(car_state(), False) == (False, False)
  hold_brake(hold, 2.0)
  assert hold.update(car_state(), False) == (True, False)


@pytest.mark.parametrize("button", [ButtonType.resumeCruise, ButtonType.accelCruise])
def test_res_or_plus_releases_and_is_swallowed(button):
  hold = engage(settled())
  CS = car_state(buttons=[(button, True)])
  assert hold.update(CS, True) == (False, False)
  assert not hold.active
  assert len(CS.buttonEvents) == 0
  CS = car_state(buttons=[(button, False)])
  hold.update(CS, True)
  assert len(CS.buttonEvents) == 0          # its release is swallowed too, so the set speed is untouched
  CS = car_state(buttons=[(button, True)])
  hold.update(CS, True)
  assert len(CS.buttonEvents) == 1          # once soft hold is over, buttons pass through again


@pytest.mark.parametrize("button", [ButtonType.setCruise, ButtonType.decelCruise])
def test_set_or_minus_cancels(button):
  hold = engage(settled())
  CS = car_state(buttons=[(button, True), (button, False)])
  assert hold.update(CS, True) == (False, True)
  assert not hold.active
  assert len(CS.buttonEvents) == 0


def test_gas_brake_or_disengagement_end_it():
  for step in (lambda h: h.update(car_state(gas=True), True),
               lambda h: h.update(car_state(brake=True), True),
               lambda h: h.update(car_state(), False)):
    hold = engage(settled())
    step(hold)
    assert not hold.active


def test_gives_up_if_openpilot_never_engages():
  hold = settled()
  hold_brake(hold, SOFT_HOLD_ARM_TIME + 0.05)
  assert hold.update(car_state(), False)[0]
  for _ in range(frames(SOFT_HOLD_ENGAGE_TIMEOUT) + 1):
    hold.update(car_state(), False)
  assert not hold.active


@pytest.mark.parametrize("kw", [dict(main=False), dict(parking_brake=True), dict(gear=GearShifter.park)])
def test_interlocks_clear_it(kw):
  hold = engage(settled())
  hold.update(car_state(**kw), True)
  assert not hold.active
  hold = settled()
  hold_brake(hold, SOFT_HOLD_ARM_TIME + 0.05, **kw)
  assert hold.update(car_state(**kw), False) == (False, False)


def _id4_params(soft_hold_toggle):
  fingerprint = gen_empty_fingerprint()
  fingerprint[1][0x86] = 8   # gateway harness
  toggles = SimpleNamespace(meb_soft_hold=soft_hold_toggle)
  return VolkswagenCarInterface.get_params(CAR.VOLKSWAGEN_ID4_MK1, fingerprint, [], True, False, False, toggles)


def test_interface_sets_panda_flag_only_with_the_toggle_and_openpilot_long():
  with_toggle = _id4_params(True)
  assert with_toggle.openpilotLongitudinalControl
  assert soft_hold_available(with_toggle)
  assert not soft_hold_available(_id4_params(False))
  stock_long = VolkswagenCarInterface.get_params(CAR.VOLKSWAGEN_ID4_MK1, gen_empty_fingerprint(), [], False, False, False,
                                                 SimpleNamespace(meb_soft_hold=True))
  assert not any(c.safetyParam & VolkswagenSafetyFlags.MEB_SOFT_HOLD for c in stock_long.safetyConfigs)


def test_longcontrol_holds_while_soft_hold_is_on():
  CP = car.CarParams.new_message()
  CP.longitudinalTuning.kpBP = [0.0]
  CP.longitudinalTuning.kpV = [0.0]
  CP.longitudinalTuning.kiBP = [0.0]
  CP.longitudinalTuning.kiV = [0.0]
  toggles = SimpleNamespace(custom_accel_profile=False, startAccel=1.5, stopAccel=-0.55, stoppingDecelRate=0.8,
                            vEgoStarting=0.1, vEgoStopping=0.5)
  lc = LongControl(CP)
  CS = car.CarState.new_message(vEgo=0.0, aEgo=0.0, standstill=True)
  for _ in range(50):
    out = lc.update(True, CS, 1.0, False, (-3.5, 2.0), toggles, soft_hold=True)   # the planner wants to go
    assert lc.long_control_state == LongCtrlState.stopping
    assert out == pytest.approx(-0.55)
  # after RES the normal stop-release rules let it go once the planner keeps asking to move
  for _ in range(100):
    lc.update(True, CS, 1.0, False, (-3.5, 2.0), toggles, soft_hold=False)
  assert lc.long_control_state != LongCtrlState.stopping


def test_enabled_unless_the_config_file_turns_it_off(tmp_path):
  from openpilot.starpilot.common.starpilot_variables import meb_soft_hold_enabled
  path = tmp_path / "meb_soft_hold.json"
  assert meb_soft_hold_enabled(str(path))                 # no file: on
  path.write_text('{"enabled": false}')
  assert not meb_soft_hold_enabled(str(path))
  path.write_text('{"enabled": true}')
  assert meb_soft_hold_enabled(str(path))
  path.write_text("{broken")
  assert meb_soft_hold_enabled(str(path))
