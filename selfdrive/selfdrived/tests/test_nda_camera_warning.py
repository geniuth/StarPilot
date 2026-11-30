from types import SimpleNamespace

from cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Priority, get_nda_camera_warning_policy
from openpilot.selfdrive.selfdrived.helpers import NdaCameraWarningCadence

AudibleAlert = log.SelfdriveState.AudibleAlert
EventName = log.OnroadEvent.EventName


def _beeps(cadence, seconds, interval, duration):
  """Count rising edges of the sound flag, sampled at the selfdrived rate."""
  beeps, prev = 0, False
  for i in range(round(seconds / DT_CTRL)):
    on = cadence.update(i * DT_CTRL, interval, duration)
    beeps += on and not prev
    prev = on
  return beeps


def test_beeps_on_every_third_tick():
  _, interval, duration, _ = get_nda_camera_warning_policy(110.0, 100.0)
  ticks = round(30.0 / interval)
  beeps = _beeps(NdaCameraWarningCadence(), 30.0, interval, duration)
  assert beeps == -(-ticks // 3)  # first tick beeps, then one in three


def test_first_warning_beeps_immediately():
  cadence = NdaCameraWarningCadence()
  assert cadence.update(0.0, 1.2, 0.48)
  assert cadence.update(0.4, 1.2, 0.48)
  assert not cadence.update(0.5, 1.2, 0.48)


def test_reset_starts_a_new_approach_with_a_beep():
  cadence = NdaCameraWarningCadence()
  cadence.update(0.0, 1.0, 0.4)
  cadence.update(1.0, 1.0, 0.4)  # silent 2nd tick
  cadence.reset()
  assert cadence.update(1.5, 1.0, 0.4)


def test_sound_every_one_keeps_old_behaviour():
  _, interval, duration, _ = get_nda_camera_warning_policy(110.0, 100.0)
  ticks = round(30.0 / interval)
  assert _beeps(NdaCameraWarningCadence(sound_every=1), 30.0, interval, duration) == ticks


class _NaviSM:
  def __init__(self, navi):
    self.data = {'naviData': navi}

  def __getitem__(self, key):
    return self.data[key]


def _camera_alert(speed_kph=110.0, limit_kph=100.0, distance_m=400.0):
  navi = SimpleNamespace(isHighway=True, camType=1, camLimitSpeed=limit_kph, camLimitSpeedLeftDist=distance_m,
                         sectionLimitSpeed=0, sectionLeftDist=0, camRearPassed=False)
  CS = car.CarState.new_message(vEgo=speed_kph / 3.6)
  alert_fn = EVENTS[EventName.ndaCameraWarn][ET.WARNING]
  alert = alert_fn(car.CarParams.new_message(), CS, _NaviSM(navi), True, 0, log.LongitudinalPersonality.standard,
                   SimpleNamespace())
  alert.alert_type = "ndaCameraWarn/warning"
  alert.event_type = ET.WARNING
  return alert


def test_camera_warning_never_masks_driver_monitoring():
  cam = _camera_alert()
  assert cam.audible_alert == AudibleAlert.speedDown
  for name in (EventName.driverDistracted1, EventName.driverDistracted2, EventName.driverDistracted3,
               EventName.driverUnresponsive1, EventName.driverUnresponsive2, EventName.driverUnresponsive3):
    dm = EVENTS[name][ET.PERMANENT]
    assert dm.priority > cam.priority, name

    # DM alert already up, camera warning shows up later and stays: DM must still be the current alert.
    am = AlertManager()
    dm.alert_type, dm.event_type = f"{name}/permanent", ET.PERMANENT
    for frame in range(300):
      alerts = [dm] + ([_camera_alert()] if frame >= 50 else [])
      am.add_many(frame, alerts)
      am.process_alerts(frame, set())
    assert am.current_alert is dm


def test_camera_warning_stays_up_continuously():
  am = AlertManager()
  shown = 0
  for frame in range(500):
    am.add_many(frame, [_camera_alert()])
    am.process_alerts(frame, set())
    shown += am.current_alert.alert_type == "ndaCameraWarn/warning"
  assert shown == 500
  assert _camera_alert().priority == Priority.LOWER
