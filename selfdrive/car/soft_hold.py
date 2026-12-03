"""Soft hold for VW MEB (ID.4) with openpilot longitudinal, ported from carrot nmirror-bridge (cruise.py).

Stopped in traffic, hold the brake for a moment and let go: openpilot engages and keeps the car held
(longcontrol stays in `stopping`, so the MEB carcontroller keeps requesting HALTEN from the ESP).

  RES or +   -> leave soft hold and stay engaged, the planner drives off when it wants to
  SET or -   -> leave soft hold and disengage
  gas        -> leave soft hold (normal gas override / disengage rules apply)
  brake      -> openpilot disengages as usual; holding it again re-arms soft hold

The engagement comes from the brake pedal instead of Set/Resume, so the panda has to allow it too:
VolkswagenSafetyFlags.MEB_SOFT_HOLD makes volkswagen_meb.h grant controls on the release of a brake press
of at least 0.6 s at a standstill with the main switch on. SOFT_HOLD_ARM_TIME is longer than that, so by
the time openpilot asks to engage the panda has always armed.
"""
from cereal import car
from openpilot.common.realtime import DT_CTRL
from opendbc.car import structs
from opendbc.car.volkswagen.values import VolkswagenFlags, VolkswagenSafetyFlags

ButtonType = car.CarState.ButtonEvent.Type
GearShifter = car.CarState.GearShifter

SOFT_HOLD_ARM_TIME = 0.8            # s of braking at a standstill (panda: 0.6 s)
SOFT_HOLD_DRIVE_SETTLE_TIME = 20.0  # s after shifting into D before soft hold arms (carrot)
SOFT_HOLD_ENGAGE_TIMEOUT = 1.0      # s to see openpilot engaged after asking; otherwise give up
RELEASE_BUTTONS = (int(ButtonType.accelCruise), int(ButtonType.resumeCruise))
CANCEL_BUTTONS = (int(ButtonType.decelCruise), int(ButtonType.setCruise))


def _button_type(button_event) -> int:
  # capnp enums from carState do not hash like ints; compare raw values (as starpilot_card does)
  button_type = button_event.type
  return int(getattr(button_type, "raw", button_type))


def soft_hold_available(CP) -> bool:
  if getattr(CP, "brand", "") != "volkswagen" or not (CP.flags & VolkswagenFlags.MEB) or not CP.openpilotLongitudinalControl:
    return False
  return any(config.safetyModel == structs.CarParams.SafetyModel.volkswagenMeb and
             config.safetyParam & VolkswagenSafetyFlags.MEB_SOFT_HOLD.value for config in CP.safetyConfigs)


class SoftHold:
  def __init__(self, CP):
    self.available = soft_hold_available(CP)
    self.active = False
    self._armed = False
    self._brake_frames = 0
    self._arm_frames = int(round(SOFT_HOLD_ARM_TIME / DT_CTRL))
    self._settle_frames = int(round(SOFT_HOLD_DRIVE_SETTLE_TIME / DT_CTRL))
    self._drive_settle = self._settle_frames
    self._engage_wait = 0
    self._seen_enabled = False
    self._consumed: set[int] = set()  # raw button types swallowed until their release

  def _clear(self) -> None:
    self.active = False
    self._armed = False
    self._brake_frames = 0

  def _take_buttons(self, CS) -> tuple[bool, bool]:
    """While holding, RES/+ and SET/- belong to soft hold: drop their press and release from CS.buttonEvents
    so they do not also change the set speed. Returns (release, cancel)."""
    release = cancel = False
    kept = []
    for be in CS.buttonEvents:
      button = _button_type(be)
      if button in self._consumed:
        if not be.pressed:
          self._consumed.discard(button)
        continue
      if self.active and be.pressed and button in RELEASE_BUTTONS:
        release = True
        self._consumed.add(button)
        continue
      if self.active and be.pressed and button in CANCEL_BUTTONS:
        cancel = True
        self._consumed.add(button)
        continue
      kept.append(be)
    if len(kept) != len(CS.buttonEvents):
      CS.buttonEvents = kept
    return release, cancel

  def update(self, CS, enabled: bool) -> tuple[bool, bool]:
    """Step at the carState rate. Returns (request_enable, request_cancel)."""
    if not self.available:
      return False, False

    release, cancel = self._take_buttons(CS)

    in_drive = CS.gearShifter == GearShifter.drive
    self._drive_settle = max(self._drive_settle - 1, 0) if in_drive else self._settle_frames
    if not CS.cruiseState.available or CS.parkingBrake or CS.brakeHoldActive or not in_drive:
      self._clear()
      return False, cancel

    if release or cancel or CS.gasPressed:
      self.active = False

    request_enable = False
    if CS.brakePressed:
      self.active = False  # the brake disengages openpilot; soft hold starts over
      can_arm = not enabled and CS.standstill and self._drive_settle == 0
      self._brake_frames = self._brake_frames + 1 if can_arm else 0
      self._armed = self._brake_frames >= self._arm_frames
    else:
      if self._armed and not enabled and CS.standstill:
        request_enable = True
        self.active = True
        self._engage_wait = int(round(SOFT_HOLD_ENGAGE_TIMEOUT / DT_CTRL))
        self._seen_enabled = False
      self._armed = False
      self._brake_frames = 0

    if self.active and not request_enable:
      if enabled:
        self._seen_enabled = True
      elif self._seen_enabled:
        self.active = False  # disengaged by anything else
      else:
        self._engage_wait -= 1
        if self._engage_wait <= 0:
          self.active = False  # openpilot did not engage (no-entry condition)

    return request_enable, cancel
