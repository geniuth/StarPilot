"""NDA speed camera / road limit on the VW MEB cluster (ACC_19)."""
from opendbc.can import CANPacker, CANParser
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.nda_cluster import (BANNER_FRAMES, LEAD_DEBOUNCE_FRAMES, ACC_EVENT_SIGN_AHEAD,
                                               ACC_EVENT_SIGN_RECOGNIZED, STATUS_ICON_KMH, NdaClusterDisplay)


def test_camera_shows_sign_ahead_and_wins_over_road_limit():
  d = NdaClusterDisplay()
  assert d.update(60, 80, True, False) == (ACC_EVENT_SIGN_AHEAD, 60, 0)


def test_road_limit_banner_then_badge_and_no_replay_for_same_limit():
  d = NdaClusterDisplay()
  frames = [d.update(0, 50, True, False) for _ in range(BANNER_FRAMES + 3)]
  assert frames[:BANNER_FRAMES] == [(ACC_EVENT_SIGN_RECOGNIZED, 50, 0)] * BANNER_FRAMES
  assert frames[BANNER_FRAMES:] == [(0, 0, STATUS_ICON_KMH)] * 3
  d.update(0, 0, True, False)                       # value drops out briefly
  assert d.update(0, 50, True, False) == (0, 0, STATUS_ICON_KMH)
  assert d.update(0, 70, True, False) == (ACC_EVENT_SIGN_RECOGNIZED, 70, 0)  # a new limit banners again


def test_badge_yields_to_lead_after_debounce():
  d = NdaClusterDisplay()
  for _ in range(BANNER_FRAMES):
    d.update(0, 50, True, False)
  out = [d.update(0, 50, True, True)[2] for _ in range(LEAD_DEBOUNCE_FRAMES + 1)]
  assert out[0] == STATUS_ICON_KMH and out[-1] == 0


def test_nothing_when_not_engaged():
  d = NdaClusterDisplay()
  assert d.update(60, 80, False, False) == (0, 0, 0)


def test_tempolimit_codes():
  assert [mebcan.acc_tempolimit_code(k) for k in (0, 4, 5, 30, 52, 60, 100, 105, 110, 200, 250)] == \
         [0, 0, 1, 7, 11, 13, 21, 21, 22, 28, 30]


def test_acc_19_carries_sign_event_and_badge():
  dbc = "vw_meb_generated"
  packer = CANPacker(dbc)
  addr, dat, bus = mebcan.create_acc_hud_control(packer, 0, mebcan.ACC_HUD_ACTIVE, 90, True, 2, True, 8, False,
                                                 ACC_EVENT_SIGN_AHEAD, 60, STATUS_ICON_KMH)
  parser = CANParser(dbc, [("ACC_19", 0)], 0)
  parser.update([(0, [(addr, dat, bus)])])
  vl = parser.vl["ACC_19"]
  assert (vl["ACC_Tempolimit"], vl["ACC_Events"], vl["Lead_Brightness"]) == (13, ACC_EVENT_SIGN_AHEAD, STATUS_ICON_KMH)
  # Not engaged: no navigation display even if asked.
  addr, dat, bus = mebcan.create_acc_hud_control(packer, 0, mebcan.ACC_HUD_ENABLED, 90, True, 2, True, 8, False,
                                                 ACC_EVENT_SIGN_AHEAD, 60, STATUS_ICON_KMH)
  parser.update([(1, [(addr, dat, bus)])])
  vl = parser.vl["ACC_19"]
  assert (vl["ACC_Tempolimit"], vl["ACC_Events"], vl["Lead_Brightness"]) == (0, 0, 0)
