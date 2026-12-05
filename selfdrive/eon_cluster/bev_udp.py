"""ID.4 BEV app (kr.geniu.id4bev) live feed over UDP.

Each new modelV2 frame (20 Hz) is sent as one datagram: b"B1" + zlib(JSON), the same JSON line the
replay files hold (id4-bev README, protocol v1), so the app draws live data and recordings alike.

Runs inside navdy_hud, which already reads carState and the other busy services: msgq evicts every
subscriber of a service once more than 15 readers attach, and carState is near that limit onroad,
so this must not open its own carState reader. The only reader it adds is raw CAN, for the rear corner
radar object list (MEB_Side_Assist_02, 0x24D, bus 2) that carState does not carry.

Where to send:
- the Wi-Fi default gateway: with the comma on the phone's hotspot, that is the phone;
- every address on the Wi-Fi subnet that sent b"ID4BEV-HELLO" to the port in the last 10 s
  (the app broadcasts it every 2 s, which covers phone and comma on the same router);
- "targets" in /data/bev_udp.json.
Hellos from outside the Wi-Fi subnet (the LTE modem) are ignored.

Settings in /data/bev_udp.json (optional): {"enabled": true, "port": 5770, "targets": []}

Test without driving: python bev_udp.py --file replay.jsonl.gz [--seek 900] [--fake-nav]
  (sends a recording at 20 Hz; --fake-nav adds a simulated camera, section and red light)

Phone navigation (naviData from road_speed_limiter: road limit, cameras, section, traffic light, road name)
is sent as "nav" while it is fresh.
"""
import fcntl
import gzip
import json
import math
import os
import socket
import struct
import sys
import time
import zlib

CONFIG_PATH = os.getenv("BEV_UDP_CONFIG", "/data/bev_udp.json")
DEFAULT_PORT = 5770
MAGIC = b"B1"
HELLO = b"ID4BEV-HELLO"
HELLO_TTL_S = 10.0
NET_REFRESH_S = 5.0
CONFIG_REFRESH_S = 5.0
SIDE_STALE_S = 0.5
WIFI_IFACE = "wlan0"

# MEB_Side_Assist_02 (0x24D = 589, bus 2): 6 slots of 8 bytes at 16/24 (left lane), 32/40 (own), 48/56 (right).
# All 0xFF = empty. b1 bit7 valid, b2 unknown, b3 existence (max ~201), b4 hi nibble lane,
# b5 | (b6 & 1) << 8 longitudinal position (0.25 m/unit, 418 = target rear end level with own rear bumper),
# b7 lateral (128 = centre). Sent per object as [lane, b2, b7 - 128, b3, position raw].
SIDE_ADDR = 589
SIDE_BUS = 2
SIDE_SLOTS = ((16, "L"), (24, "L"), (32, "E"), (40, "E"), (48, "R"), (56, "R"))

GEARS = {"park": "P", "reverse": "R", "neutral": "N", "drive": "D", "sport": "D", "low": "D",
         "eco": "D", "manumatic": "D", "brake": "B"}


def side_objects(dat):
  out = []
  if len(dat) < 64:
    return out
  for off, lane in SIDE_SLOTS:
    b = dat[off:off + 8]
    if all(x == 255 for x in b) or not (b[1] & 0x80):
      continue
    out.append([lane, b[2] - 256 if b[2] >= 128 else b[2], b[7] - 128, b[3], b[5] | (b[6] & 1) << 8])
  return out


def _f(value, default=0.0):
  try:
    value = float(value)
  except (TypeError, ValueError):
    return default
  return value if math.isfinite(value) else default


def _r2(value):
  return round(_f(value), 2)


def _get(obj, name, default=None):
  try:
    value = getattr(obj, name)
  except Exception:
    return default
  return default if value is None else value


def _pts(line, step=2, n=33):
  xs = list(_get(line, "x", []) or [])
  ys = list(_get(line, "y", []) or [])
  k = min(len(xs), len(ys), n)
  return [[_r2(xs[i]), _r2(ys[i])] for i in range(0, k, step)]


def build_frame(msgs, t, side):
  """msgs: service name -> message (carState, selfdriveState, modelV2, radarState, starpilotCarState,
  starpilotRadarState). t: frame time [s]. side: rear radar objects."""
  cs = msgs["carState"]
  md = msgs["modelV2"]
  ss = msgs.get("selfdriveState")
  vc = _f(_get(cs, "vCruiseCluster", 0.0)) or _f(_get(cs, "vCruise", 0.0))
  ego = {
    "spd": _r2(_get(cs, "vEgo", 0.0)), "acc": _r2(_get(cs, "aEgo", 0.0)), "str": _r2(_get(cs, "steeringAngleDeg", 0.0)),
    "gear": GEARS.get(str(_get(cs, "gearShifter", "unknown")), "U"),
    "brk": int(bool(_get(cs, "brakePressed", False))), "gas": int(bool(_get(cs, "gasPressed", False))),
    "bl": int(bool(_get(cs, "leftBlinker", False))), "br": int(bool(_get(cs, "rightBlinker", False))),
    "bsdL": int(bool(_get(cs, "leftBlindspot", False))), "bsdR": int(bool(_get(cs, "rightBlindspot", False))),
    "set": int(round(vc)) if 0 < vc < 250 else 0,
  }
  sp = msgs.get("starpilotCarState")
  aol = bool(_get(sp, "alwaysOnLateralEnabled", False)) if sp is not None else False
  if ss is not None:
    enabled = bool(_get(ss, "enabled", False))
    ego["eng"] = int(enabled)
    ego["lon"] = int(enabled)   # VW MEB 는 openpilot 이 종방향을 맡으므로 작동 = 롱컨 작동
    ego["lat"] = int(bool(_get(ss, "active", False)) or aol)
  ego["aol"] = int(aol)
  f = {"t": round(t, 3), "ego": ego}
  lines = list(_get(md, "laneLines", []) or [])
  probs = list(_get(md, "laneLineProbs", []) or [])
  f["lanes"] = [{"c": _r2(probs[i]) if i < len(probs) else 0, "p": _pts(lines[i])} for i in range(len(lines))]
  edges = list(_get(md, "roadEdges", []) or [])
  stds = list(_get(md, "roadEdgeStds", []) or [])
  f["edges"] = [{"s": _r2(stds[i]) if i < len(stds) else 0, "p": _pts(edges[i])} for i in range(len(edges))]
  f["path"] = _pts(_get(md, "position", None))
  vis = []
  for lead in list(_get(md, "leadsV3", []) or []):
    xs = list(_get(lead, "x", []) or [])
    if xs and _f(_get(lead, "prob", 0.0)) > 0.3:
      vis.append([_r2(xs[0]), _r2(list(lead.y)[0]), _r2(list(lead.v)[0]), _r2(lead.prob)])
  f["vis"] = vis
  if sp is not None:
    f["laneT"] = [int(_f(_get(sp, "laneLineLeftType", 0))), int(_f(_get(sp, "laneLineRightType", 0)))]
    f["leadK"] = [int(_f(_get(sp, "leadObjectType", 0))), _r2(_get(sp, "leadObjectDistance", 0.0))]
  leads = []
  radar = msgs.get("radarState")
  if radar is not None:
    for lead in (_get(radar, "leadOne"), _get(radar, "leadTwo")):
      if lead is not None and bool(_get(lead, "status", False)):
        leads.append({"d": _r2(lead.dRel), "y": _r2(-_f(lead.yRel)), "v": _r2(lead.vRel), "a": _r2(_get(lead, "aLeadK", 0.0)),
                      "r": int(bool(_get(lead, "radar", True)))})
  f["leads"] = leads
  tracks = []
  spr = msgs.get("starpilotRadarState")
  if spr is not None:
    for tr in list(_get(spr, "tracks", []) or []):
      if bool(_get(tr, "status", True)):
        tracks.append([-1, _r2(tr.dRel), _r2(-_f(tr.yRel)), _r2(tr.vRel)])
  f["tracks"] = tracks
  f["side"] = side
  nav = nav_fields(msgs.get("naviData"))
  if nav:
    f["nav"] = nav
  return f


SPEED_BUMP_CAM_TYPE = 22
TS_LAMPS = (("red", "isRedLightOn", "redLightRemainTime"),
            ("left", "isLeftLightOn", "leftLightRemainTime"),
            ("green", "isGreenLightOn", "greenLightRemainTime"))


def nav_fields(navi):
  """naviData (phone navigation through road_speed_limiter) -> compact dict, or None.
  lim road limit, hw highway, road name, cam [type, limit, dist m], bump dist m,
  sec [limit, left dist m, avg speed, left time s], ts [lamp red|left|green, remain s, dist m]."""
  if navi is None or not int(_f(_get(navi, "active", 0))):
    return None
  out = {"lim": int(_f(_get(navi, "roadLimitSpeed", 0))), "hw": int(bool(_get(navi, "isHighway", False)))}
  road = str(_get(navi, "currentRoadName", "") or "")
  if road:
    out["road"] = road
  cam_type = int(_f(_get(navi, "camType", 0)))
  cam_limit = int(_f(_get(navi, "camLimitSpeed", 0)))
  cam_dist = int(_f(_get(navi, "camLimitSpeedLeftDist", 0)))
  if cam_type == SPEED_BUMP_CAM_TYPE and cam_dist > 0:
    out["bump"] = cam_dist
  elif cam_limit > 0 and cam_dist > 0:
    out["cam"] = [cam_type, cam_limit, cam_dist]
  sec_limit = int(_f(_get(navi, "sectionLimitSpeed", 0)))
  sec_dist = int(_f(_get(navi, "sectionLeftDist", 0)))
  if sec_limit > 0 and sec_dist > 0:
    out["sec"] = [sec_limit, sec_dist, int(_f(_get(navi, "sectionAvgSpeed", 0))), int(_f(_get(navi, "sectionLeftTime", 0)))]
  ts = _get(navi, "ts", None)
  if ts is not None:
    for lamp, on_key, remain_key in TS_LAMPS:
      remain = int(_f(_get(ts, remain_key, 0)))
      if bool(_get(ts, on_key, False)) and remain > 0:
        out["ts"] = [lamp, remain, int(_f(_get(ts, "distance", 0)))]
        break
  return out


class FakeNav:
  """Test only (--fake-nav): a speed camera every ~900 m, a section, and a red light, driven by the frame speed."""

  def __init__(self):
    self.cam = 900.0
    self.n = 0
    self.ts = 0.0

  def step(self, frame, dt):
    v = float(frame.get("ego", {}).get("spd", 0.0))
    self.cam -= v * dt
    if self.cam < -30:
      self.cam = 900.0
      self.n += 1
    self.ts = (self.ts + dt) % 40.0
    nav = {"lim": 100, "hw": 1, "road": "영동 고속도로"}
    if self.cam > 0:
      if self.n % 2 == 0:
        nav["cam"] = [1, 80, int(self.cam)]
      else:
        nav["sec"] = [80, int(self.cam) + 1500, 78, int((self.cam + 1500) / max(v, 1))]
    if self.ts < 12:
      nav["ts"] = ["red", int(12 - self.ts), max(0, int(110 - self.ts * 8))]
    frame["nav"] = nav


def encode(frame):
  return MAGIC + zlib.compress(json.dumps(frame, separators=(",", ":")).encode(), 1)


def read_config(path=CONFIG_PATH):
  config = {"enabled": True, "port": DEFAULT_PORT, "targets": []}
  try:
    with open(path, encoding="utf-8") as fh:
      loaded = json.load(fh)
    if isinstance(loaded, dict):
      config["enabled"] = bool(loaded.get("enabled", True))
      config["port"] = int(loaded.get("port", DEFAULT_PORT))
      config["targets"] = [str(x) for x in loaded.get("targets", []) if x]
  except (OSError, ValueError, TypeError):
    pass
  return config


def wifi_gateway(iface=WIFI_IFACE):
  """Default gateway of the Wi-Fi interface from /proc/net/route, or None."""
  try:
    with open("/proc/net/route") as fh:
      for line in fh.readlines()[1:]:
        cols = line.split()
        if len(cols) >= 4 and cols[0] == iface and cols[1] == "00000000" and int(cols[3], 16) & 2:
          return socket.inet_ntoa(struct.pack("<L", int(cols[2], 16)))
  except (OSError, ValueError):
    pass
  return None


def wifi_net(iface=WIFI_IFACE):
  """(address, netmask) of the Wi-Fi interface as ints, or None."""
  try:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      req = struct.pack("256s", iface.encode()[:15])
      addr = fcntl.ioctl(s.fileno(), 0x8915, req)[20:24]   # SIOCGIFADDR
      mask = fcntl.ioctl(s.fileno(), 0x891b, req)[20:24]   # SIOCGIFNETMASK
    finally:
      s.close()
    return struct.unpack("!L", addr)[0], struct.unpack("!L", mask)[0]
  except OSError:
    return None


def _ip_int(ip):
  return struct.unpack("!L", socket.inet_aton(ip))[0]


class BevUdp:
  """Owned by navdy_hud's loop: step() every loop tick, send_frame() for each new modelV2 frame."""

  def __init__(self):
    self.config = read_config()
    self.next_config = time.monotonic() + CONFIG_REFRESH_S
    self.sock = None
    self.port = None
    self.can_sock = None
    self.side = []
    self.side_time = 0.0
    self.clients = {}
    self.gateway = None
    self.net = None
    self.next_net = 0.0
    self.sent = 0
    self._open()

  @property
  def enabled(self):
    return self.config["enabled"]

  def _open(self):
    if self.sock is not None and self.port == self.config["port"]:
      return
    if self.sock is not None:
      self.sock.close()
    self.port = self.config["port"]
    self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    self.sock.bind(("0.0.0.0", self.port))
    self.sock.setblocking(False)

  def _refresh(self, now):
    if now >= self.next_config:
      self.config = read_config()
      self.next_config = now + CONFIG_REFRESH_S
      self._open()
    if now >= self.next_net:
      self.gateway = wifi_gateway()
      self.net = wifi_net()
      self.next_net = now + NET_REFRESH_S

  def _on_wifi(self, ip):
    if self.net is None:
      return False
    addr, mask = self.net
    try:
      return (_ip_int(ip) & mask) == (addr & mask)
    except OSError:
      return False

  def _recv_hellos(self, now):
    for _ in range(32):
      try:
        data, (ip, _port) = self.sock.recvfrom(256)
      except (BlockingIOError, InterruptedError):
        break
      except OSError:
        break
      if data.startswith(HELLO) and self._on_wifi(ip):
        self.clients[ip] = now
    for ip in [ip for ip, seen in self.clients.items() if now - seen > HELLO_TTL_S]:
      del self.clients[ip]

  def _poll_can(self, now):
    if self.can_sock is None:
      from cereal import messaging
      self.can_sock = messaging.sub_sock("can", conflate=False, timeout=0)
    from cereal import messaging
    from openpilot.selfdrive.pandad import can_capnp_to_list
    strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=False)
    if not strs:
      return
    for _nanos, frames in can_capnp_to_list(strs):
      for fr in frames:
        if fr[0] == SIDE_ADDR and fr[2] == SIDE_BUS:
          self.side = side_objects(bytes(fr[1]))
          self.side_time = now

  def targets(self, now):
    out = set(self.config["targets"]) | set(self.clients)
    if self.gateway:
      out.add(self.gateway)
    return out

  def step(self, now, active):
    """Every loop tick: settings, network, hellos, and (onroad) the rear radar CAN."""
    self._refresh(now)
    self._recv_hellos(now)
    if active and self.enabled:
      self._poll_can(now)

  def send_frame(self, msgs, t, now):
    side = self.side if now - self.side_time < SIDE_STALE_S else []
    self.send_payload(encode(build_frame(msgs, t, side)), now)

  def send_payload(self, payload, now):
    for ip in self.targets(now):
      try:
        self.sock.sendto(payload, (ip, self.port))
      except OSError:
        pass
    self.sent += 1

  def close(self):
    if self.sock is not None:
      self.sock.close()
      self.sock = None


def _replay(path, seek=0.0, fake_nav=False):
  """Send a recorded replay file at its own pace (test without driving)."""
  bev = BevUdp()
  fake = FakeNav() if fake_nav else None
  prev_t = None
  t0 = None
  start = time.monotonic()
  last_log = 0.0
  with gzip.open(path, "rt", encoding="utf-8") as fh:
    for line in fh:
      frame = json.loads(line)
      if t0 is None:
        t0 = frame["t"]
      rel = frame["t"] - t0 - seek
      if rel < 0:
        continue
      while True:
        now = time.monotonic()
        bev.step(now, False)
        wait = rel - (now - start)
        if wait <= 0:
          break
        time.sleep(min(wait, 0.02))
      if fake is not None:
        fake.step(frame, 0.05 if prev_t is None else max(0.0, frame["t"] - prev_t))
        prev_t = frame["t"]
      bev.send_payload(encode(frame), now)
      if now - last_log > 5:
        print(f"{rel:7.1f}s sent {bev.sent} -> {sorted(bev.targets(now))}", flush=True)
        last_log = now


if __name__ == "__main__":
  args = sys.argv[1:]
  if len(args) >= 2 and args[0] == "--file":
    seek = float(args[args.index("--seek") + 1]) if "--seek" in args else 0.0
    _replay(args[1], seek, "--fake-nav" in args)
  else:
    print(__doc__)
