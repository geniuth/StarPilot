"""What the VW MEB cluster shows for phone-navigation (NDA) speed limits under openpilot longitudinal.

Ported from geniuth/openpilot feature/nmirror-bridge (carrot), whose ACC_19 codes were checked on an
ID.4 MK1:
  ACC_Events 4      speed limit sign + "ahead"       -> speed camera / section enforcement
  ACC_Events 5      speed limit sign + "recognized"  -> road limit changed (shown as a ~1.2 s banner)
  Lead_Brightness 4 small km/h badge                  -> road limit known, after the banner

Lead_Brightness is a single field: 3 lights up the lead car, 4 is the km/h badge. The badge only shows
while no lead car is displayed, and the lead state must hold for ~2 s before the cluster switches, so
stop-and-go traffic does not make it flicker.
"""

ACC_EVENT_SIGN_AHEAD = 4
ACC_EVENT_SIGN_RECOGNIZED = 5
STATUS_ICON_KMH = 4
BANNER_FRAMES = 20        # the ACC HUD message runs at ~16 Hz: ~1.2 s
LEAD_DEBOUNCE_FRAMES = 32  # ~2 s


class NdaClusterDisplay:
  def __init__(self):
    self.road_limit_last = 0
    self.road_banner_frames = 0
    self.lead_shown = False
    self.lead_count = 0

  def _debounced_lead(self, lead_visible: bool) -> bool:
    if lead_visible != self.lead_shown:
      self.lead_count += 1
      if self.lead_count >= LEAD_DEBOUNCE_FRAMES:
        self.lead_shown = lead_visible
        self.lead_count = 0
    else:
      self.lead_count = 0
    return self.lead_shown

  def update(self, enforcement_kph: int, road_limit_kph: int, active: bool, lead_visible: bool) -> tuple[int, int, int]:
    """Called once per ACC HUD frame. Returns (acc_event, speed_limit_kph, status_icon)."""
    lead_shown = self._debounced_lead(lead_visible)
    if not active:
      self.road_banner_frames = 0
      return 0, 0, 0

    if enforcement_kph > 0:
      return ACC_EVENT_SIGN_AHEAD, int(enforcement_kph), 0

    if road_limit_kph > 0:
      # Banner only when the limit actually changes; a short dropout of the value does not replay it.
      if road_limit_kph != self.road_limit_last:
        self.road_banner_frames = BANNER_FRAMES
      self.road_limit_last = road_limit_kph
      if self.road_banner_frames > 0:
        self.road_banner_frames -= 1
        return ACC_EVENT_SIGN_RECOGNIZED, int(road_limit_kph), 0
      return 0, 0, 0 if lead_shown else STATUS_ICON_KMH

    self.road_banner_frames = 0
    return 0, 0, 0
