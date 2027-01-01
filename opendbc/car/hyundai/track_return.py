"""Steering again soon after a tracking hold, once the driver's hand is light.

A tracking hold (CarControllerParams.TRACK_HOLD_*) hands the wheel back while it is held against the command. By itself it ends only once the request and
the wheel agree, or after START_HOLD_MAX_FRAMES, and then the command creeps. Under SPEED it ends as soon as the hand has gone light and does not lean away
from the request. Steering comes back softly: the gain as after a hard hand (SOFT_START_FRAMES), the command never more than AHEAD from the wheel and moving
away from it no faster than sideways JERK allows, until the request is within DONE of the wheel.

With the command that close the tracking hold itself cannot see a held wheel, and no count of progress is safe from everything the request, the speed and the
wheel can do. So the way back has walls that none of them moves:
- It lasts CLOCK_FRAMES at most, from its first frame.
- It ends at WALL.
- It needs an agreement, the wheel near the request for a while with no way back under way, and uses it up. None follows another by itself.
Unless it is finished it ends in only one way: the wheel is handed back by an ordinary tracking hold, which lasts as long as ever.

Inside them it is handed back sooner if the hand leans away again (AGAIN), if the torque is not seen (it must be a new one and a real one, all HAND_FRAMES of
them without a gap), if the wheel is past the panda's angle limit, where no command could stay close to it, on an MDPS fault, and if the wheel does not come
(STILL_FRAMES): a hand may hold it so lightly that the torque does not tell. Under WALL the command is always quick enough to be worth following.

Its soft start is its own: steering that ends before that is over takes it along, unless a hard hand or an MDPS fault has asked for one too.

Not for a start: after engaging or a stop the request has not agreed with the wheel yet, and it may be wrong. Nor for a tracking hold during the creep of
such a start, as they have still not agreed."""
from collections import deque

from opendbc.car.common.conversions import Conversions as CV

SPEED = 15 * CV.KPH_TO_MS  # only read when the hold would end: a way back goes on
WALL = 20 * CV.KPH_TO_MS  # up to here
CLOCK_FRAMES = 400  # the longest that came to its request took 3.5 s
HAND_FRAMES = 30  # the mean of the driver's torque over this: the wheel's shaking averages out, a hand doesn't
GAP_FRAMES = 5  # in a row without a new torque: the look at the hand begins anew
TORQUE_MAX = 4094.  # the sensor's two values above it say "reserved" and "error"
LIGHT = 150.  # torque sensor counts
LEAN = 75.  # of them, away from the request
AGAIN = 150.
HOLD_FRAMES = 20  # a hold lasts at least this long: the wheel is handed back (level 1) before it is taken again
AHEAD = 20.  # deg
JERK = 0.5  # m/s^3
DONE = 5.  # deg
STAND_FRAMES = 20  # a command that has not moved for this long, near the wheel, goes no farther: the wheel has come as far as it can
STILL_FRAMES = 75  # in which the wheel has not come STILL_MOVE closer to the request, past the soft start
STILL_MOVE = 1.  # deg


class TrackReturn:
  def __init__(self):
    self.torques: deque[float] = deque(maxlen=HAND_FRAMES)
    self.unseen = 0  # frames since the last new torque
    self.agreed = False  # the request and the wheel itself, since this start began and since the last way back
    self.agree_frames = 0
    self.held = False  # the hold under way is a tracking hold, and may end early
    self.active = False  # steering again after one, not on the request yet
    self.soft = False  # the soft start under way is for this alone
    self.frames = 0  # of it
    self.sent: deque[float] = deque(maxlen=STAND_FRAMES + 1)  # its last commands, as on the bus
    self.left = False  # the request is to the left of the wheel
    self.still_from = 0.  # the wheel angle from which it has not come STILL_MOVE closer
    self.still_frames = 0  # since then

  def see(self, new: bool, torque: float) -> None:
    """One frame of the hand. new: the torque came with this frame, it is not the one from before"""
    self.unseen = 0 if new else self.unseen + 1
    if self.unseen >= GAP_FRAMES or torque > TORQUE_MAX:
      self.torques.clear()
    elif new:
      self.torques.append(torque)

  def agree(self, near: bool, frames: int) -> None:
    """One frame of the wheel near the request or not, for so many frames in a row"""
    if not near or not self.torques:
      self.agree_frames = 0
    elif self.unseen == 0:
      self.agree_frames += 1
    self.agreed = self.agreed or self.agree_frames >= frames

  def reset(self) -> None:
    self.agreed = self.held = self.active = False
    self.agree_frames = 0

  def begin(self) -> None:
    self.reset()
    self.active, self.frames = True, 0
    self.sent.clear()

  def away(self, behind: float) -> float:
    """How hard the hand pushes away from the request. behind: the request less the wheel angle, deg. torque and angle are positive to the left"""
    if not self.torques:
      return 0.
    hand = sum(self.torques) / len(self.torques)
    return -hand if behind > 0 else hand if behind < 0 else 0.

  def come(self, behind: float, measured: float, sent: float, soft: bool) -> None:
    """One frame of the way back. sent: the last command, as on the bus. soft: the gain still waits at its least, as it does when the way back
    begins"""
    self.frames += 1
    self.sent.append(sent)
    if self.left != (behind > 0):  # what it came closer to the other side counts for nothing, and the frames stay
      self.left, self.still_from = behind > 0, measured
    if soft or (measured - self.still_from) * (1 if behind > 0 else -1) >= STILL_MOVE:
      self.still_from, self.still_frames = measured, 0
    else:
      self.still_frames += 1

  def finished(self, behind: float, measured: float) -> bool:
    """The wheel is on the request, or at a command that goes no farther"""
    stands = len(self.sent) > STAND_FRAMES and max(self.sent) - min(self.sent) < .05
    return abs(behind) < DONE or (stands and abs(self.sent[-1] - measured) < DONE)

  def over(self, behind: float, v_ego: float) -> bool:
    return self.frames >= CLOCK_FRAMES or v_ego >= WALL or self.still_frames >= STILL_FRAMES or not self.torques or self.away(behind) >= AGAIN

  def light(self, behind: float) -> bool:
    return self.unseen == 0 and len(self.torques) == HAND_FRAMES and abs(sum(self.torques)) < LIGHT * HAND_FRAMES and self.away(behind) < LEAN
