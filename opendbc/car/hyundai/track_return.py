"""Steering again soon after a tracking hold, once the driver's hand is light.

A tracking hold (CarControllerParams.TRACK_HOLD_*) hands the wheel back while it is held against the command. By itself it ends only once the request and
the wheel agree, or after START_HOLD_MAX_FRAMES, and then the command creeps. Under SPEED it ends as soon as the hand has gone light and does not lean away
from the request. Steering comes back softly: the gain as after a hard hand (SOFT_START_FRAMES), the command never more than AHEAD from the wheel and moving
away from it no faster than sideways JERK allows, until the wheel stays within DONE of the request (NEAR_FRAMES).

With the command that close the tracking hold itself cannot see a held wheel, and no count of progress is safe from everything the request, the speed and the
wheel can do. So there is one question, may(), asked first in every frame, to begin and to go on alike, and nothing later in the frame overrules its no: the
wheel speed, the gear and the MDPS are fresh, the speed is under WALL, the gear is D, the brake has not been pressed, not even between two frames, and it is
before the deadline, which is set when it begins. A no also uses up the agreement it takes to begin: the wheel near the request for a while with no way back
under way. None follows another by itself.

Unless it is finished it ends in only one way: the wheel is handed back by an ordinary tracking hold, which lasts as long as ever. After a brake at once, as the
panda has let go already. It is handed back sooner if the hand leans away again (AGAIN), if the torque is not seen (it must be a new one and a real one, all
HAND_FRAMES of them without a gap), if the wheel is past the panda's angle limit, where no command could stay close to it, on an MDPS fault, and if the wheel
does not come (STILL_FRAMES).

A hand may hold the wheel, or let it come slowly, so lightly that the torque does not tell. What tells is how the wheel comes: the gain is never more than the
wheel's own pace accounts for (PULL). Only a new MDPS frame tells anything, of the pace, of an arrival and of a wheel that does not come. And only new ground
is pace: nearer to the request than the wheel has been since the request is on that side, kept up over the window, with the command on that side too, and not
while a hand on the sensor turns it there (HELP). In a frame without all that the gain does not rise.

Its soft start is its own: steering that ends before that is over takes it along, unless a hard hand or an MDPS fault has asked for one too.

Not for a start: after engaging or a stop the request has not agreed with the wheel yet, and it may be wrong. Nor for a tracking hold during the creep of
such a start, as they have still not agreed."""
from collections import deque

from opendbc.car.common.conversions import Conversions as CV

# between two values the wheel speeds can have (their mean goes by 1/128 km/h), so that no rounding decides
SPEED = 14.9 * CV.KPH_TO_MS  # only read when the hold would end: a way back goes on
WALL = 18.99 * CV.KPH_TO_MS  # up to here. A car that gains 5 m/s^2 is not at 20 km/h before its speed is older than FRESH
FRESH = 50_000_000  # ns. On the road a frame was 37 ms old at most when its command was made, 5 in the median
CLOCK = 3_000_000_000  # ns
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
NEAR_FRAMES = 5  # a request that only passes the wheel is no arrival
STAND_FRAMES = 20  # a command that has not moved for this long, near the wheel, goes no farther: the wheel has come as far as it can
STILL_FRAMES = 75  # in which the wheel has not come STILL_MOVE closer to the request, past the soft start
STILL_MOVE = 1.  # deg
# s: gain times how far the command is from the wheel, at most this times the wheel's pace toward the request. A wheel nobody holds comes at 6 times that
# product a second and more (1 in 10 slower; gain .08 to .35), so for it this is no limit; one that a hand lets come at 5 deg/s gets hardly more than the least
PULL = 0.5
PACE_FRAMES = 10  # new MDPS frames. Each half of them has at least half of its share of the way, so one jump is no pace
HELP = 50.  # torque sensor counts toward the request, in the newest torque or in the mean. A wheel that the motor turns reads the other way


class TrackReturn:
  def __init__(self):
    self.torques: deque[float] = deque(maxlen=HAND_FRAMES)
    self.unseen = 0  # frames since the last new torque
    self.agreed = False  # the request and the wheel itself, since this start began and since the last way back
    self.agree_frames = 0
    self.held = False  # the hold under way is a tracking hold, and may end early
    self.active = False  # steering again after one, not on the request yet
    self.soft = False  # the soft start under way is for this alone
    self.deadline = 0  # ns
    self.near_frames = 0  # new MDPS frames in a row with the wheel where it is to come
    self.sent: deque[float] = deque(maxlen=STAND_FRAMES + 1)  # its last commands, as on the bus
    self.left: bool | None = None  # the request is to the left of the wheel
    self.still_from = 0.  # the wheel angle from which it has not come STILL_MOVE closer
    self.still_frames = 0  # new MDPS frames since then
    self.nearest = 0.  # the wheel angle closest to the request since it is on that side
    self.ground = 0.  # deg of new ground, those with a hand's help left out
    self.came: deque[tuple[int, float]] = deque(maxlen=PACE_FRAMES + 1)  # the ground at each new MDPS frame, ns and deg
    self.rises = False  # this frame tells something, the gain may rise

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

  def may(self, now: int, drive_ts: int, v_ego: float, drive: bool, brake: bool) -> bool:
    """Whether there may be a way back in this frame. now, drive_ts: ns, the age of the oldest thing it stands on. brake: pressed since the last frame"""
    return now - drive_ts <= FRESH and v_ego < WALL and drive and not brake and not (self.active and now >= self.deadline)

  def begin(self, now: int) -> None:
    self.reset()
    self.active, self.deadline, self.near_frames, self.left = True, now + CLOCK, 0, None
    self.still_frames = 0
    self.sent.clear()
    self.came.clear()

  def away(self, behind: float) -> float:
    """How hard the hand pushes away from the request. behind: the request less the wheel angle, deg. torque and angle are positive to the left"""
    if not self.torques:
      return 0.
    hand = sum(self.torques) / len(self.torques)
    return -hand if behind > 0 else hand if behind < 0 else 0.

  def come(self, now: int, behind: float, measured: float, sent: float, soft: bool) -> None:
    """One frame of the way back. sent: the last command, as on the bus. soft: the gain still waits at its least, as it does when the way back
    begins"""
    self.sent.append(sent)
    new, side = self.unseen == 0, 1 if behind > 0 else -1
    if self.left != (behind > 0):  # what it came closer to the other side counts for nothing, and the frames stay
      self.left, self.still_from, self.nearest = behind > 0, measured, measured
      self.came.clear()
    across = (sent - measured) * side < 0  # the command is still on the other side
    if across:
      self.came.clear()
    # at the request, or at a command that goes no farther
    stands = len(self.sent) > STAND_FRAMES and max(self.sent) - min(self.sent) < .05
    if not (abs(behind) < DONE or (stands and abs(sent - measured) < DONE)):
      self.near_frames = 0
    elif new:
      self.near_frames += 1
    helped = self.helps(side)
    self.rises = new and not across and not helped
    if not new:
      return
    further = (measured - self.nearest) * side
    if further > 0:
      self.nearest = measured
      self.ground += 0. if helped else further
    if not across:
      self.came.append((now, self.ground))
    if soft or (measured - self.still_from) * side >= STILL_MOVE:
      self.still_from, self.still_frames = measured, 0
    else:
      self.still_frames += 1

  def helps(self, side: int) -> bool:
    """A hand on the sensor turns the wheel toward the request"""
    return bool(self.torques) and max(self.torques[-1] * side, sum(self.torques) * side / len(self.torques)) >= HELP

  def finished(self) -> bool:
    """The wheel stays on the request, or at a command that goes no farther"""
    return self.near_frames >= NEAR_FRAMES

  def over(self, behind: float) -> bool:
    return self.still_frames >= STILL_FRAMES or not self.torques or self.away(behind) >= AGAIN

  def most_gain(self, off: float) -> float:
    """The share of the full gain that the wheel's pace toward the request accounts for. off: how far the command is from the wheel, deg"""
    if len(self.came) <= PACE_FRAMES:
      return 0.
    (t0, a), (t1, b), (t2, c) = (self.came[k] for k in (0, PACE_FRAMES // 2, PACE_FRAMES))
    pace = min((c - a) / (t2 - t0), 2 * (b - a) / (t1 - t0), 2 * (c - b) / (t2 - t1)) * 1e9
    return PULL * pace / max(off, 1.)

  def light(self, behind: float) -> bool:
    return self.unseen == 0 and len(self.torques) == HAND_FRAMES and abs(sum(self.torques)) < LIGHT * HAND_FRAMES and self.away(behind) < LEAN
