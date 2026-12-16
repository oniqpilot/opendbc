import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# CAN-FD front radar object list (Ioniq 9): 32 slots, 24 bytes each, on A-CAN
CANFD_FRONT_RADAR_DBC = 'hyundai_canfd_front_radar_generated'
RADAR_CANFD_START_ADDR = 0x3A5
RADAR_CANFD_MSG_COUNT = 32
# a slot is reported once the radar has kept the object for more than this many cycles (VALID_CNT is its age)
CANFD_TRACK_MIN_AGE = 10

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def is_canfd_front_radar(CP) -> bool:
  return DBC[CP.carFingerprint].get(Bus.radar) == CANFD_FRONT_RADAR_DBC


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  if is_canfd_front_radar(CP):
    messages = [(f"RADAR_TRACK_{addr:x}", 20) for addr in range(RADAR_CANFD_START_ADDR, RADAR_CANFD_START_ADDR + RADAR_CANFD_MSG_COUNT)]
    return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, CanBus(CP).ACAN)

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.canfd = is_canfd_front_radar(CP)
    self.start_addr = RADAR_CANFD_START_ADDR if self.canfd else RADAR_START_ADDR
    self.msg_count = RADAR_CANFD_MSG_COUNT if self.canfd else RADAR_MSG_COUNT
    self.trigger_msg = self.start_addr + self.msg_count - 1

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.canfd:
      self._update_canfd(rcp)
      ret.points = list(self.pts.values())
      return ret

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret

  def _update_canfd(self, rcp):
    # a slot that drops out and comes back gets a new trackId, so radard never joins two objects
    for addr in range(RADAR_CANFD_START_ADDR, RADAR_CANFD_START_ADDR + RADAR_CANFD_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]
      if msg['VALID_CNT'] <= CANFD_TRACK_MIN_AGE:
        self.pts.pop(addr, None)
        continue

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      # LAT_DIST is positive to the left, as radard expects. REL_ACCEL / LAT_SPEED have no RadarPoint field in v1.0.
      pt = self.pts[addr]
      pt.dRel = msg['LONG_DIST']
      pt.yRel = msg['LAT_DIST']
      pt.vRel = msg['REL_SPEED']
