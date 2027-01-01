"""Giving way to a hard hand before the MDPS does.

The MDPS of the Ioniq 9 can let go of openpilot's angle steering while the driver steers hard beside a running request (steer_release.py). So the
request ends first: after HARD_FRAMES with the driver's torque over HARD_HAND to one side (a shaking wheel swings to both, steady_hand.py). It comes
back as after a release, once the hand is light, by the start that every engagement has (CarControllerParams.START_*), its gain a moment later
(CarControllerParams.SOFT_START_FRAMES). openpilot stays on and its speed control with it.

Only a hard hand beside a request counts, one seen to go out on the bus lately: one while openpilot is off, stands or holds (level 1) did not trouble
the MDPS, and must not keep the next start from steering. Switching openpilot off ends it.

A push that begins a lane change must not end it: one toward a change that is asked for and has not begun does not count, nor as long as that same
push goes on into the change, however hard it gets, until it stays below CHANGE_HOLD for CHANGE_EASED_FRAMES or the change is over: from there it is
counted from the beginning. One that comes later, in the middle of a change, counts as anywhere else. What is known of the change is a moment old, so
only a push that was there when that was sent is taken for the one that begins it.

That this keeps the MDPS from letting go is NOT proved: what makes it do so is not known, only that such a hand came before. If it lets go all the
same, steer_release.py has it. An ordinary override never gets here: it is shorter or lighter, and the gain alone gives way to it."""
from opendbc.car.hyundai.steer_release import GAP_FRAMES, LIGHT_HAND, LIGHT_HAND_FRAMES

HARD_HAND = 700  # torque sensor counts
HARD_FRAMES = 100  # 1 s without a break
CHANGE_PUSH = 250  # what begins a lane change: steeringPressed (CarControllerParams.STEER_THRESHOLD)
CHANGE_HOLD = 150  # the same push down to this, as the lane change itself takes it
CHANGE_EASED_FRAMES = 10  # 0.1 s: it sees the hand every 0.05 s, steeringPressed late; so a push never ends here before it does there


class SteerYield:
  def __init__(self):
    self.active = False
    self.side = 0  # of the hard hand: 1 left, -1 right
    self.change_side = 0  # a lane change to this side is asked for and has not begun: card's
    self.change_age = 0  # updates since that was so: card's
    self.changing = False  # a lane change is asked for or under way: card's
    self.push_side = self.push_frames = 0  # a push over CHANGE_PUSH, and for how long
    self.change_push = 0  # the side of a push that began a change, until it is eased or the change is over
    self.eased_frames = 0
    self.asked = False
    self.unheard_frames = 0  # since the last echo of a command
    self.hard_frames = self.light_frames = self.missing_frames = 0

  def update(self, torques: list[float], levels: list[float], enabled: bool) -> bool:
    """One update: whether openpilot gives way. torques: the driver's, in each MDPS frame since the last update; only new ones count. levels: of the
    commands that went out on the bus since then, 2 a request to steer. enabled: openpilot is on."""
    self.unheard_frames = 0 if levels else self.unheard_frames + 1
    self.asked = levels[-1] == 2 if levels else self.asked and self.unheard_frames < GAP_FRAMES
    if not self.changing:
      self.change_push = 0
    if torques:
      self.missing_frames = 0
      side = 0 if not self.asked else 1 if min(torques) > HARD_HAND else -1 if max(torques) < -HARD_HAND else 0
      self.eased_frames = self.eased_frames + 1 if all(t * self.change_push < CHANGE_HOLD for t in torques) else 0
      if self.eased_frames >= CHANGE_EASED_FRAMES:
        self.change_push = 0
      push_side = 1 if min(torques) > CHANGE_PUSH else -1 if max(torques) < -CHANGE_PUSH else 0
      self.push_frames = self.push_frames + 1 if push_side and push_side == self.push_side else abs(push_side)
      self.push_side = push_side
      if self.changing and push_side and push_side == self.change_side and self.push_frames > self.change_age + 1:  # card's word is from the update before
        self.change_push, self.eased_frames = self.change_side, 0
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
