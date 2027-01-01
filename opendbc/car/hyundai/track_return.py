"""Steering again soon after a tracking hold, once the driver's hand is light.

A tracking hold (CarControllerParams.TRACK_HOLD_*) hands the wheel back while it is held against the command. By itself it ends only once the request and
the wheel agree, or after START_HOLD_MAX_FRAMES, and then the command creeps. Under SPEED it ends as soon as the hand has gone light and does not lean away
from the request. Steering comes back softly: the gain as after a hard hand (SOFT_START_FRAMES), the command never more than AHEAD from the wheel and moving
away from it no faster than sideways JERK allows, until the request is within DONE of the wheel.

With the command that close the tracking hold itself cannot see a held wheel. So a hand that leans away again (AGAIN) hands it back, by a new tracking hold.
And a wheel that does not come although the command waits where it should go is held whatever the torque says: handed back too, and then without an early end
until the request and the wheel have agreed again, or a light lean would be pulled at for as long as it lasts.

Only with the hand in sight: the torque must be a new one and a real one, all HAND_FRAMES of them without a gap. On the way back too, or the wheel is handed
back. An MDPS fault ends it all, in the frame it is seen.

Not with the wheel past the panda's angle limit: no command could stay that close to it, and the tracking hold would take it back at once, over and over. And
where the request is past it, the limit is as far as the wheel can come.

Its soft start is its own: steering that ends before that is over takes it along, unless a hard hand or an MDPS fault has asked for one too.

Not for a start: after engaging or a stop the request has not agreed with the wheel yet, and it may be wrong. Nor for a tracking hold during the creep of
such a start, as they have still not agreed."""
from collections import deque

from opendbc.car.common.conversions import Conversions as CV

SPEED = 15 * CV.KPH_TO_MS  # only read when the hold would end: a return under way goes on, its JERK holding at any speed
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
STUCK_AHEAD = 15.  # deg the command is from the wheel, or as far as it will go if that is less, for
STUCK_FRAMES = 50  # in which the wheel comes less than STUCK_MOVE closer
STUCK_MOVE = 1.  # deg


class TrackReturn:
  def __init__(self):
    self.torques: deque[float] = deque(maxlen=HAND_FRAMES)
    self.unseen = 0  # frames since the last new torque
    self.agreed = False  # the request and the wheel itself, at some moment since this start began
    self.agree_frames = 0
    self.held = False  # the hold under way is a tracking hold, and may end early
    self.active = False  # steering again after one, not on the request yet
    self.soft = False  # the soft start under way is for this alone
    self.stuck_from = 0.  # the wheel angle from which it has not come STUCK_MOVE closer
    self.stuck_frames = 0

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

  def away(self, behind: float) -> float:
    """How hard the hand pushes away from the request. behind: the request less the wheel angle, deg. torque and angle are positive to the left"""
    if not self.torques:
      return 0.
    hand = sum(self.torques) / len(self.torques)
    return -hand if behind > 0 else hand if behind < 0 else 0.

  def stuck(self, gap: float, measured: float, ahead: float, soft: bool) -> bool:
    """One frame of the way back. gap: what the wheel still has to come. ahead: how far the last command is from the wheel, toward there. soft: the gain
    still waits at its least"""
    moved = (measured - self.stuck_from) * (1 if gap > 0 else -1)
    if soft or moved >= STUCK_MOVE:
      self.stuck_from, self.stuck_frames = measured, 0
    elif ahead >= min(abs(gap), STUCK_AHEAD) - STUCK_MOVE:
      self.stuck_frames += 1
    return self.stuck_frames >= STUCK_FRAMES

  def light(self, behind: float) -> bool:
    return self.unseen == 0 and len(self.torques) == HAND_FRAMES and abs(sum(self.torques)) < LIGHT * HAND_FRAMES and self.away(behind) < LEAN
