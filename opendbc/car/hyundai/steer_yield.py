"""Giving way to a hard hand before the MDPS does.

The MDPS of the Ioniq 9 can let go of openpilot's angle steering while the driver steers hard beside a running request (steer_release.py). So the
request ends first: after HARD_FRAMES with the driver's torque over HARD_HAND to one side (a shaking wheel swings to both, steady_hand.py). It comes
back as after a release, once the hand is light, by the start that every engagement has (CarControllerParams.START_*), its gain a moment later
(CarControllerParams.SOFT_START_FRAMES). openpilot stays on and its speed control with it.

Only a hard hand beside a request counts: one while openpilot is off, stands or holds (level 1) did not trouble the MDPS, and must not keep the next
start from steering. Switching openpilot off ends it.

A push that begins a lane change must not end it: one toward a change that is asked for and has not begun does not count, nor as long as that same
push goes on into the change, however hard it gets, until it falls below CHANGE_PUSH or the change is over: from there it is counted from the
beginning. One that comes later, in the middle of a change, counts as anywhere else.

That this keeps the MDPS from letting go is NOT proved: what makes it do so is not known, only that such a hand came before. If it lets go all the
same, steer_release.py has it. An ordinary override never gets here: it is shorter or lighter, and the gain alone gives way to it."""
from opendbc.car.hyundai.steer_release import GAP_FRAMES, LIGHT_HAND, LIGHT_HAND_FRAMES

HARD_HAND = 700  # torque sensor counts
HARD_FRAMES = 100  # 1 s without a break
CHANGE_PUSH = 250  # what begins a lane change: steeringPressed (CarControllerParams.STEER_THRESHOLD)


class SteerYield:
  def __init__(self):
    self.active = False
    self.side = 0  # of the hard hand: 1 left, -1 right
    self.change_side = 0  # a lane change to this side is asked for and has not begun: card's
    self.changing = False  # a lane change is asked for or under way: card's
    self.change_push = 0  # the side of a push that began a change, until it falls below CHANGE_PUSH or the change is over
    self.hard_frames = self.light_frames = self.missing_frames = 0

  def update(self, torques: list[float], asked: bool, enabled: bool) -> bool:
    """One update: whether openpilot gives way. torques: the driver's, in each MDPS frame since the last update; only new ones count. asked: the last
    command on the bus is a request to steer. enabled: openpilot is on."""
    if torques:
      self.missing_frames = 0
      side = 0 if not asked else 1 if min(torques) > HARD_HAND else -1 if max(torques) < -HARD_HAND else 0
      if not self.changing or any(t * self.change_push < CHANGE_PUSH for t in torques):
        self.change_push = 0
      if self.change_side and all(t * self.change_side > CHANGE_PUSH for t in torques):
        self.change_push = self.change_side
      if self.change_push and side == self.change_push:
        self.hard_frames = 0
      else:
        self.hard_frames = self.hard_frames + 1 if side and side == self.side else abs(side)
      self.side = side
      self.light_frames = self.light_frames + 1 if all(abs(t) < LIGHT_HAND for t in torques) else 0
    else:
      self.missing_frames += 1
      if self.missing_frames >= GAP_FRAMES:
        self.hard_frames = self.light_frames = 0
    self.active = enabled and (self.hard_frames >= HARD_FRAMES or self.active and self.light_frames < LIGHT_HAND_FRAMES)
    return self.active
