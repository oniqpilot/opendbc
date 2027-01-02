import numpy as np
from opendbc.car import CanBusBase
from opendbc.car.can_definitions import CanData
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.hyundai.values import HyundaiFlags

MDPS_LEN = 24  # 0xEA DBC length; the parser can accept a shorter payload whose checksum/counter pass, which we must not mirror


class CanBus(CanBusBase):
  def __init__(self, CP, fingerprint=None, lka_steering=None) -> None:
    super().__init__(CP, fingerprint)

    if lka_steering is None:
      lka_steering = CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG.value if CP is not None else False

    # On the CAN-FD platforms, the LKAS camera is on both A-CAN and E-CAN. LKA steering cars
    # have a different harness than the LFA steering variants in order to split
    # a different bus, since the steering is done by different ECUs.
    self._a, self._e = 1, 0
    if lka_steering:
      self._a, self._e = 0, 1

    self._a += self.offset
    self._e += self.offset
    self._cam = 2 + self.offset

  @property
  def ECAN(self):
    return self._e

  @property
  def ACAN(self):
    return self._a

  @property
  def CAM(self):
    return self._cam


def create_steering_messages(packer, CP, CAN, enabled, lat_active, apply_torque):
  values = {
    "LKA_OptUsmSta": 2,
    "LKA_SysIndReq": 2 if enabled else 1,
    "StrTqReqVal": apply_torque,
    "LKA_SysWrn": 0,
    "ActToiSta": 1 if lat_active else 0,
    "LKA_UsmMod": 0,  # hide LKAS settings
    "LKA_RcgSta": 0,
    "Damping_Gain": 100,  # can potentially tuned for better perf [3, 200]
  }

  ret = []
  if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
    lkas_msg = "LKAS_ALT" if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG_ALT else "LKAS"
    if CP.openpilotLongitudinalControl:
      ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))
    ret.append(packer.make_can_msg(lkas_msg, CAN.ACAN, values))
  else:
    ret.append(packer.make_can_msg("LFA", CAN.ECAN, values))

  return ret


def create_angle_steering(packer, CAN, lat_active, apply_angle, gain):
  # LFA_ALT (0xCB) to the MDPS, which steers to the angle. Not steering: level 1, the measured angle, no gain.
  # ADAS_ActvACISta, FCA_ESA_ActvSta and FCA_ESA_TqBstGainVal stay 0 (the panda refuses them); counter and checksum by the packer.
  values = {
    "ADAS_ActvACILvl2Sta": 2 if lat_active else 1,
    "ADAS_StrAnglReqVal": apply_angle,
    "ADAS_ACIAnglTqRedcGainVal": gain if lat_active else 0,
  }
  return packer.make_can_msg("LFA_ALT", CAN.ECAN, values)


def create_mdps_copy(CAN, mdps_dat: bytes, camera_lv2: int) -> CanData:
  # MDPS (0xEA) to the camera, which reads the MDPS from openpilot while the panda blocks the real one: the real frame,
  # unrepacked, with only MDPS_ADASAciActvSta_Lv2 (byte 18 bits 0-3) set to the camera's own LFA_ALT request. The counter
  # (byte 2) is left as the real frame's own, so the camera's 0xEA counter is the real MDPS counter whether it reads a copy
  # or (once the copies stop and the panda un-blocks) the real frame itself. Seeing the MDPS report angle control it did not
  # request (openpilot's), the camera latched FCA, LCA and DAS faults (2026-12-17).
  dat = bytearray(mdps_dat)
  dat[18] = (dat[18] & 0xF0) | (camera_lv2 & 0xF)
  dat[0:2] = hkg_can_fd_checksum(0xEA, None, dat).to_bytes(2, "little")
  return CanData(0xEA, bytes(dat), CAN.CAM)


CLUSTER_LEN = 32  # CCNC_0x161
CLUSTER_STANDBY = 1  # SETSPEED / SETSPEED_HUD / LFA_ICON GRAY
CLUSTER_ENGAGED = 3  # SETSPEED / SETSPEED_HUD WHITE
CLUSTER_LFA_ACTIVE = 2  # LFA_ICON GREEN
CLUSTER_LFA_ACTIVE_CAMERA = (2, 5)  # LFA_ICON GREEN, CYAN: the camera claims a steering it does not do
# CCNC_0x161 prompt fields (DBC start bit, length) and the values a copy may hide
CLUSTER_ALERTS_1 = (128, 6)
CLUSTER_ALERTS_2 = (134, 5)
CLUSTER_ALERTS_3 = (139, 5)
CLUSTER_ALERTS_4 = (144, 8)
CLUSTER_ALERTS_5 = (152, 5)
CLUSTER_SOUNDS_1 = (160, 4)
CLUSTER_SOUNDS_2 = (164, 4)
CLUSTER_SOUNDS_3 = (168, 4)
CLUSTER_COLLISION_FIELDS = ((24, 3), (27, 3), (42, 3), (51, 3), (54, 3), (57, 3), (60, 3))
CLUSTER_FORWARD_FIELDS = ((24, 3), (27, 3), (42, 3), CLUSTER_ALERTS_1)  # FCA_ICON, FCA_ALT_ICON, FCA_IMAGE, the collision alerts
CLUSTER_SOUNDS_4 = (172, 3)
CLUSTER_WARNING_FIELDS = (*CLUSTER_COLLISION_FIELDS, CLUSTER_ALERTS_1, CLUSTER_ALERTS_3, CLUSTER_ALERTS_4, CLUSTER_SOUNDS_1, CLUSTER_SOUNDS_2,
                          CLUSTER_SOUNDS_3, CLUSTER_SOUNDS_4, (240, 3))  # FCA, BCA, the LCA arrows, the alerts, every sound, DAW
CLUSTER_CARS_VIBRATE = (52, 3)
CLUSTER_CARS_FAULTS = (CLUSTER_CARS_VIBRATE, (213, 39))  # CCNC_0x162 VIBRATE, FAULT_FSS - FAULT_ESS
CLUSTER_DISTANCE_LEAD = (184, 5)
CLUSTER_DISTANCE_CAR = (189, 3)
CLUSTER_LCA_ICONS = ((228, 3), (232, 3))  # LCA_LEFT_ICON, LCA_RIGHT_ICON
CLUSTER_LCA_GRAY, CLUSTER_LCA_GREEN = 1, 2
CLUSTER_HANDS_OFF = (1, 2)  # ALERTS_2 KEEP_HANDS_ON_STEERING_WHEEL, red
CLUSTER_GAP_POPUP = (11, 12, 13, 14)  # ALERTS_3: the camera's gap 1-4, for 4 s when its SCC comes on or the gap changes. Silent
CLUSTER_LFA_CANCEL = 3  # ALERTS_2 LANE_FOLLOWING_ASSIST_DEACTIVATED
CLUSTER_HDA_OFF = 4  # HIGHWAY_DRIVING_ASSIST_DEACTIVATED, with the same beep
CLUSTER_PRESS_OK = 6  # PRESS_OK_BUTTON_TO_ENABLE_LANE_CHANGE_ASSIST, silent
CLUSTER_LFA_CANCEL_BEEP = 6  # SOUNDS_2 FAST BEEP
CLUSTER_HANDS_OFF_CHIME = 2  # SOUNDS_4 DOUBLE CHIME
CLUSTER_LKA_ICON = (30, 3)
CLUSTER_LKA_GRAY = 3  # green from the first frame of a lane departure's double chime, 0.1 - 0.2 s before the line turns orange
CLUSTER_LANELINES = ((80, 4), (90, 4))  # LANELINE_LEFT, LANELINE_RIGHT
CLUSTER_LANE_DEPARTURE = 4  # orange
CLUSTER_NO_GRASP_PROMPT = 1  # ALERTS_5 DRIVERS_GRASP_NOT_DETECTED_DRIVING_SPEED_WILL_BE_LIMITED
CLUSTER_SCC_REFUSED_PROMPT = 4  # ALERTS_5 SMART_CRUISE_CONTROL_CONDITIONS_NOT_MET
CLUSTER_SCC_HOLD_PROMPT = 5  # ALERTS_5 USE_SWITCH_OR_PEDAL_TO_ACCELERATE


def _field(dat, field: tuple[int, int]) -> int:
  start, length = field
  return (int.from_bytes(dat, "little") >> start) & ((1 << length) - 1)


def _set_field(dat: bytearray, field: tuple[int, int], value: int) -> None:
  start, length = field
  v = int.from_bytes(dat, "little") & ~(((1 << length) - 1) << start) | (value << start)
  dat[:] = v.to_bytes(len(dat), "little")


def _other_warning(cluster_dat) -> bool:
  """CCNC_0x161 carries a warning, chime or message outside ALERTS_5, other than the hands-off prompt and the gap pop-up"""
  return _field(cluster_dat, CLUSTER_ALERTS_2) not in (0, *CLUSTER_HANDS_OFF) or \
    any(_field(cluster_dat, f) for f in CLUSTER_WARNING_FIELDS
        if not (f == CLUSTER_ALERTS_3 and _field(cluster_dat, f) in CLUSTER_GAP_POPUP))


def cluster_cars_fault(cars_dat) -> bool:
  """CCNC_0x162 is missing, shakes the wheel or reports a fault"""
  return len(cars_dat) != CLUSTER_LEN or any(_field(cars_dat, f) for f in CLUSTER_CARS_FAULTS)


def forward_warning(cluster_dat) -> bool:
  """CCNC_0x161 shows the car's own collision warning or emergency braking (or its FCA lamp, also when that is off). By the DBC: in our
  recordings these fields were always 0, so what they show in an emergency was never seen on the Ioniq 9. Good for a doubt, not for an alert."""
  return any(_field(cluster_dat, f) for f in CLUSTER_FORWARD_FIELDS)


def double_chime_warns(cluster_dat) -> bool:
  """The double chime SOUNDS_4 2 of this CCNC_0x161 may belong to a lane departure or a collision warning. The camera's pausing LFA, the
  one it is hidden for, plays it with LKA_ICON gray, no orange line and no collision icon (every frame of the recorded ones)"""
  return _field(cluster_dat, CLUSTER_LKA_ICON) != CLUSTER_LKA_GRAY or \
    any(_field(cluster_dat, f) == CLUSTER_LANE_DEPARTURE for f in CLUSTER_LANELINES) or any(_field(cluster_dat, f) for f in CLUSTER_COLLISION_FIELDS)


def cluster_says(cluster_dat, text: int) -> bool:
  """CCNC_0x161 carries this ALERTS_2, whatever stands beside it"""
  return len(cluster_dat) == CLUSTER_LEN and _field(cluster_dat, CLUSTER_ALERTS_2) == text


def lfa_cancelled(cluster_dat) -> bool:
  """CCNC_0x161 says that the camera cancelled its own LFA (ALERTS_2 3)"""
  return cluster_says(cluster_dat, CLUSTER_LFA_CANCEL)


def lfa_cancel_alone(cluster_dat, cars_dat, scc_hold: bool, keep_double_chime: bool = False, text: int = CLUSTER_LFA_CANCEL) -> bool:
  """The camera cancelled its own LFA (ALERTS_2 3 with its beep) and says nothing else: no other alert, sound or collision icon in
  CCNC_0x161 (a SCC hold prompt that is hidden too does not count), no double chime that has to sound, no fault in the latest CCNC_0x162.
  The same for another text, but never with a double chime: CLUSTER_HDA_OFF with that beep, CLUSTER_PRESS_OK without any sound.
  CLUSTER_NO_GRASP_PROMPT comes 0.2 s after CLUSTER_HDA_OFF each time: it does not count beside it, and stays"""
  beep = 0 if text == CLUSTER_PRESS_OK else CLUSTER_LFA_CANCEL_BEEP
  return cluster_says(cluster_dat, text) and _field(cluster_dat, CLUSTER_SOUNDS_2) == beep and \
    (_field(cluster_dat, CLUSTER_SOUNDS_4) == 0 or (text == CLUSTER_LFA_CANCEL and not keep_double_chime and
     _field(cluster_dat, CLUSTER_SOUNDS_4) == CLUSTER_HANDS_OFF_CHIME and not double_chime_warns(cluster_dat))) and \
    not any(_field(cluster_dat, f) for f in (*CLUSTER_COLLISION_FIELDS, CLUSTER_ALERTS_1, CLUSTER_ALERTS_3, CLUSTER_ALERTS_4,
                                             CLUSTER_SOUNDS_1, CLUSTER_SOUNDS_3)) and \
    (_field(cluster_dat, CLUSTER_ALERTS_5) == 0 or (scc_hold and _field(cluster_dat, CLUSTER_ALERTS_5) == CLUSTER_SCC_HOLD_PROMPT) or
     (text == CLUSTER_HDA_OFF and _field(cluster_dat, CLUSTER_ALERTS_5) == CLUSTER_NO_GRASP_PROMPT)) and \
    not cluster_cars_fault(cars_dat)


def hide_cluster_prompts(dat: bytearray, hands_off: bool, scc_hold: bool, scc_refused: bool = False, lfa_cancel: bool = False,
                         chime: bool = False, keep_double_chime: bool = False) -> None:
  """In place, the camera's prompts about the LFA and SCC openpilot replaces, as the panda allows (hyundai_canfd.h):
    - hands_off: ALERTS_2 1/2 (keep hands on the steering wheel) and the double chime SOUNDS_4 2, the chime only in a frame
      with no other alert (ALERTS_1, 3, 4, 5 0, ALERTS_2 0/1/2) and no sign of a lane departure or a collision (double_chime_warns),
      so any warning keeps its sound. keep_double_chime: it stays in this frame too (DoubleChime);
      The red prompt ALERTS_2=2 also hides SOUNDS_2=3 when FCA/BCA/LCA warning fields are clear.
    - scc_hold: ALERTS_5 5 (use the switch or pedal to accelerate), the camera's stalled SCC under openpilot longitudinal.
    - scc_refused: ALERTS_5 4 (smart cruise conditions not met), the camera's SCC refusing the press openpilot took. Only in a
      frame with no warning but the hands-off prompt and the gap pop-up, any chime included: should the panda have exited
      controls unseen, it refuses the copy and the cluster loses the frame, which must then never be one with a warning.
    - lfa_cancel: ALERTS_2 3 (LFA deactivated), its beep SOUNDS_2 6 and SOUNDS_4, in a frame lfa_cancel_alone passed. So too 4 (HDA
      deactivated, with its beep) and 6 (press OK for the lane change assist, without a sound), never with a double chime.
    - chime: SOUNDS_2 3 alone, the red prompt's chime after its text, in a frame HandsChime passed; not beside a hold prompt that stays.
  Every other alert and sound stays the camera's."""
  alerts_2 = _field(dat, CLUSTER_ALERTS_2)
  warning = _other_warning(dat)
  only_hands_off = alerts_2 in (0, *CLUSTER_HANDS_OFF) and \
    all(_field(dat, f) == 0 for f in (CLUSTER_ALERTS_1, CLUSTER_ALERTS_3, CLUSTER_ALERTS_4, CLUSTER_ALERTS_5))
  if hands_off:
    # A gated SCC hold prompt is hidden independently and does not compete for this chime.
    red_chime_only = alerts_2 == 2 and all(_field(dat, f) == 0 for f in
                                          (CLUSTER_ALERTS_1, CLUSTER_ALERTS_3, CLUSTER_ALERTS_4)) and \
                     (_field(dat, CLUSTER_ALERTS_5) == 0 or
                      (scc_hold and _field(dat, CLUSTER_ALERTS_5) == CLUSTER_SCC_HOLD_PROMPT))
    # The recorded red hands-on prompt carries a constant chime on SOUNDS_2.
    if red_chime_only and _field(dat, CLUSTER_SOUNDS_2) == 3 and \
        all(_field(dat, field) == 0 for field in CLUSTER_COLLISION_FIELDS):
      _set_field(dat, CLUSTER_SOUNDS_2, 0)
    if only_hands_off and _field(dat, CLUSTER_SOUNDS_4) == CLUSTER_HANDS_OFF_CHIME and not keep_double_chime and not double_chime_warns(dat):
      _set_field(dat, CLUSTER_SOUNDS_4, 0)
    if alerts_2 in CLUSTER_HANDS_OFF:
      _set_field(dat, CLUSTER_ALERTS_2, 0)
  if lfa_cancel:
    for field in (CLUSTER_ALERTS_2, CLUSTER_SOUNDS_2, CLUSTER_SOUNDS_4):
      _set_field(dat, field, 0)
  alerts_5 = _field(dat, CLUSTER_ALERTS_5)
  if chime and alerts_2 == 0 and _field(dat, CLUSTER_SOUNDS_2) == 3 and (alerts_5 == 0 or (scc_hold and alerts_5 == CLUSTER_SCC_HOLD_PROMPT)):
    _set_field(dat, CLUSTER_SOUNDS_2, 0)
  if (scc_hold and alerts_5 == CLUSTER_SCC_HOLD_PROMPT) or (scc_refused and alerts_5 == CLUSTER_SCC_REFUSED_PROMPT and not warning):
    _set_field(dat, CLUSTER_ALERTS_5, 0)


def cluster_warning(cluster_dat, cars_dat) -> bool:
  """The camera warns of anything in CCNC_0x161 or shakes the wheel or reports a fault in CCNC_0x162, as the panda reads it
  for the lead display smoothing (hyundai_canfd.h). Its prompts about its own LFA and SCC (ALERTS_2 1, ALERTS_5 5) are none."""
  return _field(cluster_dat, CLUSTER_ALERTS_2) not in (0, CLUSTER_HANDS_OFF[0]) or \
    _field(cluster_dat, CLUSTER_ALERTS_5) not in (0, CLUSTER_SCC_HOLD_PROMPT) or \
    any(_field(cluster_dat, f) for f in CLUSTER_WARNING_FIELDS) or any(_field(cars_dat, f) for f in CLUSTER_CARS_FAULTS)


def create_corner_radar_activation(CAN, frame: int, cam_dat: bytes, fresh: bool) -> list[CanData]:
  """Carrotpilot's six literal 0x4B9 frames every five seconds while OEM HDA is off."""
  if not fresh or len(cam_dat) != 16 or (cam_dat[3] >> 6) != 0:
    return []
  phase = frame % 500
  if phase in (10, 20, 30):
    return [CanData(0x4B9, bytes.fromhex("00 00 80 8A 32 30 01 00"), CAN.CAM)]
  if phase in (40, 50, 60):
    return [CanData(0x4B9, b"\xff" * 8, CAN.CAM)]
  return []


def create_ccnc_copy(CAN, cam_dat: bytes, engaged: bool, main_on: bool, set_speed: float | None, lat_active: bool, *,
                     scc_display: bool = True, hide_hands_off: bool = False, hide_scc_hold: bool = False, hide_scc_refused: bool = False,
                     hide_lfa_cancel: bool = False, hide_chime: bool = False, keep_double_chime: bool = False, gap_bars: int | None = None,
                     lead_code: int | None = None, cruise_icon: tuple[int, int] | None = None,
                     lca_gray: tuple[bool, bool] | None = None) -> CanData:
  """The camera's CCNC_0x161 (bus 2) to the cluster (bus 0) with openpilot's set speed, its color and the LFA icon.

  The ccNC cluster draws them from this frame, which the camera fills from its own SCC and LFA: under openpilot
  longitudinal it showed the camera's set speed (never below 30) and LFA state, and with stock longitudinal no LFA icon
  while openpilot steers (the camera's own LFA is idle). Only SETSPEED_SPEED (byte 25), SETSPEED (byte 26 bits 0-3),
  SETSPEED_HUD (byte 22 bits 5-7), optional gap (byte 24), the cruise icon (byte 23), LFA_ICON (byte 28 bits 0-2) and the prompts
  hide_cluster_prompts may hide change; every other warning, pop-up and chime, the counter and bit 227 stay the camera's (the
  panda refuses anything else, hyundai_canfd.h).
    - scc_display (openpilot longitudinal): engaged: white, openpilot's set speed; MAIN on, not engaged: gray, openpilot's
      set speed; MAIN off: the camera's, the gap too. No set speed (None, unset) or one outside 1..254 keeps the camera's byte. No 30
      floor. Without it (stock longitudinal, the camera's SCC is real) set speed and colors stay the camera's;
    - LFA: green while openpilot steers; with scc_display gray while it does not and the camera claims an active LFA (MAIN
      on); else the camera's;
    - cruise_icon (own car, car ahead; CruiseIcon, None: the camera's): the cruise icon after a SET / RES press with the camera's
      MAIN off, where the camera hides both, in place of its 0 only. The panda allows it only while that press's controls last;
    - lca_gray (left, right; None: the camera's icons): the lane change icons: gray where a lane change would not start now,
      else green; the camera's while it sets the bit above the icon. The panda allows them only with its opt-in (ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON).
  """
  dat = bytearray(cam_dat)
  # Carrotpilot writes leadDistanceBars directly. The existing three personality levels use spacing style 3. With MAIN off the
  # camera shows no gap (byte 24 is 0) and the bars would stand alone on the cluster, so the byte stays the camera's.
  if scc_display and main_on and gap_bars in (1, 2, 3):
    dat[24] = (gap_bars << 4) | 3
  color = CLUSTER_ENGAGED if engaged else CLUSTER_STANDBY if main_on else None
  if scc_display and color is not None:
    dat[26] = (dat[26] & 0xF0) | color
    dat[22] = (dat[22] & 0x1F) | (color << 5)
    speed = None if set_speed is None else round(set_speed)
    if speed is not None and 1 <= speed <= 254:
      dat[25] = speed
  lfa = dat[28] & 0x7
  if lat_active:
    lfa = CLUSTER_LFA_ACTIVE
  elif scc_display and lfa in CLUSTER_LFA_ACTIVE_CAMERA and main_on:
    lfa = CLUSTER_STANDBY
  dat[28] = (dat[28] & 0xF8) | lfa
  if lead_code is not None:  # the smoothed lead beside the gap (LeadSmooth); the camera's otherwise
    _set_field(dat, CLUSTER_DISTANCE_LEAD, lead_code)
  if cruise_icon is not None:
    for field, value in zip((CLUSTER_DISTANCE_CAR, CLUSTER_DISTANCE_LEAD), cruise_icon, strict=True):
      if _field(cam_dat, field) == 0:
        _set_field(dat, field, value)
  if lca_gray is not None:
    for icon, gray in zip(CLUSTER_LCA_ICONS, lca_gray, strict=True):
      if _field(dat, (icon[0] + 3, 1)) == 0:  # the DBC's field is 4 bits wide: no 9 or 10
        _set_field(dat, icon, CLUSTER_LCA_GRAY if gray else CLUSTER_LCA_GREEN)
  hide_cluster_prompts(dat, hide_hands_off, hide_scc_hold, hide_scc_refused, hide_lfa_cancel, hide_chime, keep_double_chime)
  dat[0:2] = hkg_can_fd_checksum(0x161, None, dat).to_bytes(2, "little")
  return CanData(0x161, bytes(dat), CAN.ECAN)


CLUSTER_CARS_ADDR = 0x162


def create_cluster_cars(CAN, cam_dat: bytes) -> CanData:
  """Convert the camera's front and corner box codes while preserving all other payload bits."""
  dat = bytearray(cam_dat)
  front = _field(dat, (64, 5))
  if front in (1, 2):
    _set_field(dat, (64, 5), front + 2)
  # LF, RF, LR, RR. The left rear distance is the full byte at 168.
  for detect, distance in ((112, (117, 11)), (136, (141, 11)), (163, (168, 8)), (192, (197, 8))):
    if _field(dat, distance) or _field(dat, (detect, 5)) in (1, 2):
      _set_field(dat, (detect, 5), 3)
  dat[:2] = hkg_can_fd_checksum(CLUSTER_CARS_ADDR, None, dat).to_bytes(2, "little")
  return CanData(CLUSTER_CARS_ADDR, bytes(dat), CAN.ECAN)


def create_angle_car_lfa(packer, CAN, lat_active):
  # LFA (0x12A) on an angle car requests nothing: no torque, ActToiSta 0 and nothing in byte 12, which the panda checks.
  # The rest is the LFA state as the oniqpilot fork sent it on the car.
  values = {
    "LKA_RcgSta": 3 if lat_active else 0,
    "LKA_SysIndReq": 2 if lat_active else 1,
    "StrTqReqVal": -1024,  # raw 0, as the camera sends
    "ActToiSta": 0,
    "LKA_OnOffEquip2Sta": 2,
    "ELK_SymbDisp": 1,
  }
  return packer.make_can_msg("LFA", CAN.ECAN, values)


def create_suppress_lfa(packer, CAN, lfa_block_msg, lka_steering_alt):
  suppress_msg = "CAM_0x362" if lka_steering_alt else "CAM_0x2a4"
  msg_bytes = 32 if lka_steering_alt else 24

  values = {f"BYTE{i}": lfa_block_msg[f"BYTE{i}"] for i in range(3, msg_bytes) if i != 7}
  values["COUNTER"] = lfa_block_msg["COUNTER"]
  values["SET_ME_0"] = 0
  values["SET_ME_0_2"] = 0
  values["LEFT_LANE_LINE"] = 0
  values["RIGHT_LANE_LINE"] = 0
  return packer.make_can_msg(suppress_msg, CAN.ACAN, values)


def create_buttons(packer, CP, CAN, cnt, btn):
  values = {
    "COUNTER": cnt,
    "SET_ME_1": 1,
    "CRUISE_BUTTONS": btn,
  }

  bus = CAN.ECAN if CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else CAN.CAM
  return packer.make_can_msg("CRUISE_BUTTONS", bus, values)


def create_acc_cancel(packer, CP, CAN, cruise_info_copy):
  # CAN FD camera-based SCC requires additional signals to be preserved
  # verbatim from the previous SCC_CONTROL frame to avoid checksum or
  # state validation faults. Classic CAN SCC only validates a subset.
  if CP.flags & HyundaiFlags.CANFD_CAMERA_SCC.value:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "NEW_SIGNAL_1",
      "MainMode_ACC",
      "ACCMode",
      "ZEROS_9",
      "CRUISE_STANDSTILL",
      "ZEROS_5",
      "DISTANCE_SETTING",
      "VSetDis",
    ]}
  else:
    values = {s: cruise_info_copy[s] for s in [
      "COUNTER",
      "CHECKSUM",
      "ACCMode",
      "VSetDis",
      "CRUISE_STANDSTILL",
    ]}
  values.update({
    "ACCMode": 4,
    "aReqRaw": 0.0,
    "aReqValue": 0.0,
  })
  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_lfahda_cluster(packer, CAN, enabled):
  values = {
    "HDA_ICON": 1 if enabled else 0,
    "LFA_ICON": 2 if enabled else 0,
  }
  return packer.make_can_msg("LFAHDA_CLUSTER", CAN.ECAN, values)


LFAHDA_CLUSTER_LEN = 16


LFAHDA_HANDS_OFF_POPUPS = (5, 6)  # HDA_InfoPUDis: hands-off pop-up, with sound
LFAHDA_INFO_PU = (32, 3)  # HDA_InfoPUDis
LFAHDA_WARNING_SOUND = (49, 2)  # HDA_LFA_WrnSnd: 1 additional warning sound
LFAHDA_INFO_PU1 = (51, 3)  # HDA_InfoPUDis1


def create_lfahda_cluster_copy(packer, CAN, cam_dat: bytes, long_active: bool, lat_active: bool,
                               hide_hands_off: bool = False, keep_sound: bool = False) -> CanData:
  """LFAHDA_CLUSTER (0x1E0) from the camera's own frame, which the panda keeps from the car: only HDA_CntrlModSta
  (bits 30-31) 2 while openpilot drives longitudinally and HDA_LFA_SymSta (bits 47-48) 2 while it steers, else 0, as the
  zero frame (create_lfahda_cluster) has them. Every other field is the camera's: HDA_OptUsmSta / LFA_OptUsmSta (the zero
  frame says "not applied") and the camera's pop-ups and their sounds (HDA_InfoPUDis*, HDA_LFA_WrnSnd), which the zero frame
  cleared. The counter continues the packer's 0x1E0 sequence, so the cluster sees one counter whichever frame is sent.
  hide_hands_off: the camera's hands-off pop-up (HDA_InfoPUDis 5/6) and its warning sound (HDA_LFA_WrnSnd 1, only beside no
  other pop-up), the 0x1E0 side of the prompts hide_cluster_prompts hides (the panda does not check 0x1E0's content).
  keep_sound: the warning sound stays, being the double chime of a warning (DoubleChime)."""
  dat = bytearray(cam_dat)
  if hide_hands_off:
    popup = _field(dat, LFAHDA_INFO_PU)
    if popup in (0, *LFAHDA_HANDS_OFF_POPUPS) and _field(dat, LFAHDA_INFO_PU1) == 0 and _field(dat, LFAHDA_WARNING_SOUND) == 1 and not keep_sound:
      _set_field(dat, LFAHDA_WARNING_SOUND, 0)
    if popup in LFAHDA_HANDS_OFF_POPUPS:
      _set_field(dat, LFAHDA_INFO_PU, 0)
  dat[3] = (dat[3] & 0x3F) | ((2 if long_active else 0) << 6)
  sym = 2 if lat_active else 0
  dat[5] = (dat[5] & 0x7F) | ((sym & 1) << 7)
  dat[6] = (dat[6] & 0xFE) | (sym >> 1)
  counter = packer.counters.get(0x1E0, 0)
  packer.counters[0x1E0] = (counter + 1) % 256
  dat[2] = counter
  dat[0:2] = hkg_can_fd_checksum(0x1E0, None, dat).to_bytes(2, "little")
  return CanData(0x1E0, bytes(dat), CAN.ECAN)


ACC_JERK = 5


def acc_accel_value(enabled, gas_override, accel_last, accel):
  """SCC_CONTROL aReqValue: 0 when inactive, otherwise the request moved at most ACC_JERK / 50 from accel_last."""
  if not enabled or gas_override:
    return 0.
  jn = ACC_JERK / 50
  return float(np.clip(accel, accel_last - jn, accel_last + jn))


def create_acc_control(packer, CAN, enabled, accel_last, accel, stopping, gas_override, set_speed, hud_control):
  jerk = ACC_JERK
  a_raw = 0 if not enabled or gas_override else accel
  a_val = acc_accel_value(enabled, gas_override, accel_last, accel)

  values = {
    "ACCMode": 0 if not enabled else (2 if gas_override else 1),
    "MainMode_ACC": 1,
    "StopReq": 1 if stopping else 0,
    "aReqValue": a_val,
    "aReqRaw": a_raw,
    "VSetDis": set_speed,
    "JerkLowerLimit": jerk if enabled else 1,
    "JerkUpperLimit": 3.0,

    "ACC_ObjDist": 1,
    "ObjValid": 0,
    "OBJ_STATUS": 2,
    "SET_ME_2": 0x4,
    "SET_ME_3": 0x3,
    "SET_ME_TMP_64": 0x64,
    "DISTANCE_SETTING": hud_control.leadDistanceBars,
  }

  return packer.make_can_msg("SCC_CONTROL", CAN.ECAN, values)


def create_spas_messages(packer, CAN, left_blink, right_blink):
  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("SPAS1", CAN.ECAN, values))

  blink = 0
  if left_blink:
    blink = 3
  elif right_blink:
    blink = 4
  values = {
    "BLINKER_CONTROL": blink,
  }
  ret.append(packer.make_can_msg("SPAS2", CAN.ECAN, values))

  return ret


def create_spas2_blinker(packer, CAN, blink):
  # the SPAS2 blinker piggyback request: zero apart from checksum, counter and BLINKER_CONTROL (0 cancel, 3 left, 4 right).
  # The panda never sends this frame: it copies the parking ECU's next SPAS2 and sets only BLINKER_CONTROL
  return packer.make_can_msg("SPAS2", CAN.ECAN, {"BLINKER_CONTROL": blink})


def create_fca_warning_light(packer, CAN, frame):
  ret = []

  if frame % 2 == 0:
    values = {
      'AEB_SETTING': 0x1,  # show AEB disabled icon
      'SET_ME_2': 0x2,
      'SET_ME_FF': 0xff,
      'SET_ME_FC': 0xfc,
      'SET_ME_9': 0x9,
    }
    ret.append(packer.make_can_msg("ADRV_0x160", CAN.ECAN, values))
  return ret


def create_adrv_messages(packer, CAN, frame):
  # messages needed to car happy after disabling
  # the ADAS Driving ECU to do longitudinal control

  ret = []

  values = {
  }
  ret.append(packer.make_can_msg("ADRV_0x51", CAN.ACAN, values))

  ret.extend(create_fca_warning_light(packer, CAN, frame))

  if frame % 5 == 0:
    values = {
      'SET_ME_1C': 0x1c,
      'SET_ME_FF': 0xff,
      'SET_ME_TMP_F': 0xf,
      'SET_ME_TMP_F_2': 0xf,
    }
    ret.append(packer.make_can_msg("ADRV_0x1ea", CAN.ECAN, values))

    values = {
      'SET_ME_E1': 0xe1,
      'SET_ME_3A': 0x3a,
    }
    ret.append(packer.make_can_msg("ADRV_0x200", CAN.ECAN, values))

  if frame % 20 == 0:
    values = {
      'SET_ME_15': 0x15,
    }
    ret.append(packer.make_can_msg("ADRV_0x345", CAN.ECAN, values))

  if frame % 100 == 0:
    values = {
      'SET_ME_22': 0x22,
      'SET_ME_41': 0x41,
    }
    ret.append(packer.make_can_msg("ADRV_0x1da", CAN.ECAN, values))

  return ret


def hkg_can_fd_checksum(address: int, sig, d: bytearray) -> int:
  crc = 0
  for i in range(2, len(d)):
    crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ d[i]]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 0) & 0xFF)]) & 0xFFFF
  crc = ((crc << 8) ^ CRC16_XMODEM[(crc >> 8) ^ ((address >> 8) & 0xFF)]) & 0xFFFF
  if len(d) == 8:
    crc ^= 0x5F29
  elif len(d) == 16:
    crc ^= 0x041D
  elif len(d) == 24:
    crc ^= 0x819D
  elif len(d) == 32:
    crc ^= 0x9F5B
  return crc
