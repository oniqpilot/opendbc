"""When the cluster copy may silence the camera's bare hands-off chime (CCNC_0x161 SOUNDS_2 3 with no text).

The camera asks for hands in red (ALERTS_2 2 with SOUNDS_2 3, both hidden while openpilot is engaged), takes the text down and lets the
chime sound on alone, up to 26 s, whatever the hands do. It is silenced only in an unbroken run of such frames straight after the red
one, each with no other warning, and only while the wheel's own touch sensor (0x2AF) reads a hand, or while openpilot's driver
monitoring, on and allowed by the panda's opt-in, sees the driver look ahead (card). Else it sounds, and the screen says why.
In a lane departure in between (an orange line, SOUNDS_4 2) the chime sounds on, and the run does not end, unless CCNC_0x162 shakes the
wheel: then it does. The double chime itself, SOUNDS_4 2, has a rule of its own (hyundaicanfd.py), here as anywhere: DoubleChime below.
The panda has the same rules with wider windows (hyundai_canfd.h) and sees every frame first, so it takes every copy sent here: a refused
one would cost the cluster a frame. Pure logic, no CAN: nothing here is ever sent to the car.
"""
from opendbc.car.crc import CRC8J1850, mk_crc8_fun

MS = 1_000_000
touch_crc = mk_crc8_fun(CRC8J1850, init_crc=0x32, xor_out=0x32)
TAIL_FRAMES = 580  # 29 s of camera frames; the panda's is 600
MAX_GAP_NS = 150 * MS  # between camera frames (50 ms); the panda's is 200
TOUCH_FRAMES = 3  # 0x2AF frames (10 Hz) in a row with a hand; the panda's too
TOUCH_HOLD_FRAMES = 3  # without one until it is gone: 44 % of the gaps of a hand at rest are that short; the panda's is 5
TOUCH_MAX_GAP_NS = 200 * MS  # the panda's is 300
TOUCH_STATES = (1, 2, 3, 4)  # HOD_Dir_Status: touch or grip, soft or strong

ALONE = ("ALERTS_1", "ALERTS_3", "ALERTS_4", "SOUNDS_1", "SOUNDS_3", "FCA_ICON", "FCA_ALT_ICON", "FCA_IMAGE", "BCA_LEFT", "BCA_RIGHT",
         "LCA_LEFT_ARROW", "LCA_RIGHT_ARROW")  # 0 beside the chime; ALERTS_5 may be 5 (the SCC hold prompt), SOUNDS_4 2 (the double chime)
LANE_DEPARTURE = 4  # LANELINE_LEFT / RIGHT: orange
CARS_MAX_AGE_NS = 200 * MS  # of the newest CCNC_0x162 (50 ms) beside a 0x161


def touch_frame_ok(dat: bytes) -> bool:
  """HOD_FD_01_100ms as the car sends it: CRC-8 (0x1D, start 0, final XOR 0x32) of bytes 1-7 in byte 0, a counter 0-14"""
  if len(dat) != 8 or dat[1] >> 4 > 14:
    return False
  return touch_crc(dat[1:]) == dat[0]


class DoubleChime:
  """Whether the camera's double chime (CCNC_0x161 SOUNDS_4 2) is a warning's and has to sound. Hidden is only the one its pausing LFA
  plays. One frame with a sign of a lane departure or a collision (double_chime_warns, a shaking wheel) and it sounds to its end: the
  signs blink, and may be gone before it is. Its twin in LFAHDA_CLUSTER (HDA_LFA_WrnSnd) starts and ends one camera frame later.
  The panda goes by each frame alone, so what this keeps is never refused"""
  def __init__(self):
    self.warns = False  # the newest frame's
    self._t = -MAX_GAP_NS

  def update(self, sounds: bool, warns: bool, t: int) -> None:
    """The camera's newest frame, received at t"""
    self.warns = sounds and (warns or (self.warns and t - self._t < MAX_GAP_NS))
    if self.warns:
      self._t = t

  def twin_warns(self, now: int) -> bool:
    return now - self._t < MAX_GAP_NS


class WheelTouch:
  """Whether the wheel's touch sensor reads a hand"""
  def __init__(self):
    self.hand = False
    self._run = 0  # frames in a row with a hand
    self._off = 0  # frames since the last one with a hand
    self._counter: int | None = None
    self._t = 0

  def update(self, dat: bytes, new: int, t: int) -> None:
    """One CarState update: the newest frame, received at t, and how many came since the last update. Of several only the newest is
    known, so they start over, as a bad frame, a counter that does not follow and a silence do."""
    if not new:
      return
    ok = touch_frame_ok(dat)
    if not (ok and new == 1 and self._counter is not None and dat[1] >> 4 == (self._counter + 1) % 15 and t - self._t < TOUCH_MAX_GAP_NS):
      self.hand, self._run = False, 0
    if ok and dat[2] & 7 in TOUCH_STATES:
      self._run, self._off = self._run + 1, 0
      self.hand = self.hand or self._run >= TOUCH_FRAMES
    else:
      self._run, self._off = 0, self._off + 1
      self.hand = self.hand and self._off <= TOUCH_HOLD_FRAMES
    self._counter = dat[1] >> 4 if ok else None
    self._t = t

  def held(self, t: int) -> bool:
    return self.hand and t - self._t < TOUCH_MAX_GAP_NS


class HandsChime:
  def __init__(self):
    self.touch = WheelTouch()
    self.frames = 0  # bare chimes in a row straight after the red prompt, the camera's newest frame the last of them; 0: it is none
    self._red = False  # the newest frame is that prompt, or one of them
    self._lane = False  # and shows a lane departure, whose chime (seen: SOUNDS_4 2, never SOUNDS_2 3) would come with it
    self._counter = 0
    self._t = 0

  def update(self, cam: dict[str, list[float]], times: list[int], fault: bool, cars_t: int) -> None:
    """The camera's CCNC_0x161 frames since the last update (signal lists, receive times). fault: the newest CCNC_0x162, received at
    cars_t, is missing, shakes the wheel or reports one"""
    for i, t in enumerate(times):
      counter = int(cam["COUNTER"][i])
      follows = counter == (self._counter + 1) % 256 and t - self._t < MAX_GAP_NS
      alone = cam["SOUNDS_2"][i] == 3 and cam["ALERTS_5"][i] in (0, 5) and cam["SOUNDS_4"][i] in (0, 2) and \
        not any(cam[name][i] for name in ALONE) and not fault and t - cars_t < CARS_MAX_AGE_NS
      bare = alone and follows and self._red and cam["ALERTS_2"][i] == 0
      self.frames = self.frames + 1 if bare else 0
      self._red = bare or (alone and cam["ALERTS_2"][i] == 2)
      self._lane = cam["SOUNDS_4"][i] != 0 or LANE_DEPARTURE in (cam["LANELINE_LEFT"][i], cam["LANELINE_RIGHT"][i])
      self._counter, self._t = counter, t

  def sounds(self, now: int) -> bool:
    """The camera sounds that chime now"""
    return self.frames > 0 and now - self._t < MAX_GAP_NS

  def hidden(self, attentive: bool) -> bool:
    """May the copy of the camera's newest frame silence it. attentive: openpilot's driver monitoring vouches for the driver"""
    return 0 < self.frames <= TAIL_FRAMES and not self._lane and self.vouched(attentive)

  def vouched(self, attentive: bool) -> bool:
    return attentive or self.touch.held(self._t)
