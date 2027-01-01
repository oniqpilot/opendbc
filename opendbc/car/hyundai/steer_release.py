"""The MDPS letting go of openpilot's angle steering by itself: it reports a fault (0xEA MDPS_ADAS_AciFltSig_Lv2) and does not steer, while
openpilot still asks. Seen on the Ioniq 9 after the driver had steered hard for a while beside a running command, and after a gap in the
commands. It stays as long as it is asked, and clears soon after the request ends.
MDPS_LkaFailSta, which belongs to the older torque path, stays 0.

Released until the MDPS has been clear for SETTLED_FRAMES without a break and then the driver's hand light for LIGHT_HAND_FRAMES without a break: a
request that returned at once would meet the same hard hand again. Then steering begins as every start does, from the wheel where it is
(CarControllerParams.START_*). After a second release within REPEAT_FRAMES it does not begin again until the driver engages anew.

Only a new MDPS frame counts, for the fault, the clear and the hand: a value that is merely still there says nothing, and GAP_FRAMES without a new
one break what was counted in a row."""

MDPS_FAULT = 0b001  # "MDPS Fault"
OTHER_FAULT = 0b010  # "Fault Except MDPS"
# 0b100, "Temporarily Unavailable", is no fault here: seen only with no request, mostly at a stop after the wheel was turned hard, and then for
# as long as the car stands
SETTLED_FRAMES = 15  # 0.15 s
CLEAR_FRAMES = 30  # 0.3 s: this fault is over, for STUCK_FRAMES
# not "no hand": a resting or guiding hand may stay, and the gain stays at its least for it (CarControllerParams.STEER_THRESHOLD)
LIGHT_HAND = 350  # torque sensor counts
LIGHT_HAND_FRAMES = 30  # 0.3 s
# the end of the request clears it well within this: a fault still there this long after the last request on the bus, or after the engagement when
# there was none since, is not of that kind
STUCK_FRAMES = 300  # 3 s
GAP_FRAMES = 10  # 0.1 s
REPEAT_FRAMES = 6000  # 1 min, from the beginning of one release to the beginning of the next


class Repeats:
  """Whether this release is the second within REPEAT_FRAMES, until openpilot is off. One that begins while it is off is not counted."""
  def __init__(self):
    self.locked = False
    self.released = False
    self.frames = REPEAT_FRAMES  # since the last release began

  def update(self, released: bool, enabled: bool) -> bool:
    self.frames += 1
    if released and not self.released and enabled:
      self.locked, self.frames = self.frames < REPEAT_FRAMES, 0
    self.released = released
    self.locked = self.locked and enabled
    return self.locked


class SteerRelease:
  def __init__(self):
    self.enabled = False  # openpilot is on: the controller's
    self.active = False
    self.stuck = False  # the MDPS does not clear though nothing is asked of it: openpilot ends. Until it is clear
    self.fault = False  # until it is clear
    self.clear_frames = self.light_frames = self.unasked_frames = self.missing_frames = 0
    self.repeats = Repeats()

  def update(self, fault_signals: list[float], torques: list[float], asked: bool) -> bool:
    """One update: whether the steering is released. fault_signals, torques: MDPS_ADAS_AciFltSig_Lv2 and the driver's torque in each MDPS frame since
    the last update. asked: a request to steer went out on the bus since then."""
    fault = False
    if fault_signals:
      self.missing_frames = 0
      fault = any(int(s) & (MDPS_FAULT | OTHER_FAULT) for s in fault_signals)
      if fault and not self.fault:
        self.fault, self.unasked_frames = True, 0
      self.clear_frames = 0 if fault else self.clear_frames + 1
      self.fault = self.fault and self.clear_frames < CLEAR_FRAMES
      self.light_frames = self.light_frames + 1 if self.clear_frames > SETTLED_FRAMES and all(abs(t) < LIGHT_HAND for t in torques) else 0
    else:
      self.missing_frames += 1
      if self.missing_frames >= GAP_FRAMES:
        self.clear_frames = self.light_frames = 0
    # every update, with a new MDPS frame or without: it is time that passes, and the request is seen apart from that frame
    self.unasked_frames = 0 if asked or not self.enabled else self.unasked_frames + 1
    self.stuck = self.fault and (self.stuck or fault and self.unasked_frames > STUCK_FRAMES)
    self.active = self.fault or self.active and (self.repeats.locked or self.light_frames < LIGHT_HAND_FRAMES)
    self.repeats.update(self.active, self.enabled)
    return self.active
