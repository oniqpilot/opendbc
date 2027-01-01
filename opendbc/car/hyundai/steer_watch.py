"""Whether to tell the driver to steer: openpilot is asked to steer and the car isn't getting it. It only watches: the
controller never reads it back, so no command depends on it.

Two ways the car doesn't get it, each for STEER_WATCH_FRAMES in a row:
- no LFA_ALT (0xCB) of any level was accepted: refused, or lost before the panda (no echo). The MDPS drops out 0.51 s after the
  last one it got. openpilot's own holds (start check, tracking hold) send level 1, which the panda accepts, so a hold is not
  counted, however long it is (review r3: a short burst of refusals at turn-in, then the start hold, was reported as a fault).
- the wheel is past the panda's own angle limit, and no steering (level 2) was accepted: engaging there steers nothing until the
  wheel is back. Level 1 keeps the MDPS alive, so there is no deadline, and it is where a driver in a tight turn is too.

Quiet while the driver steers and for a while after, as the hand torque comes and goes in a turn: longer for the second, where
nearly every case in the recorded drives is the driver unwinding a tight turn.

And a third, LetGo: the car gets it, but openpilot itself let go of a wheel it was steering, far from where it should be.

Apart from these, and never part of the alert, Resting: openpilot holds (start check, tracking hold) and the hand is light. A quiet line for the screen.
"""
from collections import deque

STEER_WATCH_FRAMES = 25  # longest burst in 1.8 h of recorded steering that ended by itself: 12
HANDS_FRAMES = 50
HANDS_FRAMES_PAST_LIMIT = 150
LET_GO_ANGLE = 30.  # deg between the request and the wheel
LET_GO_FRAMES = 10
LET_GO_AGREE_ANGLE, LET_GO_AGREE_FRAMES = 15., 20  # as the start check (CarControllerParams.START_AGREE_*)
LET_GO_HAND = 150  # torque sensor counts, the mean of LET_GO_TORQUE_FRAMES: the wheel's shaking averages out, a hand doesn't
LET_GO_TORQUE_FRAMES = 30
RESTING_FRAMES = 50
RESTING_SHOWN_FRAMES = 100


class LetGo:
  """openpilot's own let-go of a wheel it was steering (level 2, then level 1 while still asked to steer) that leaves the wheel
  far from the request with no hand on it. Once for each let-go: from then until a hand comes, or it steers again. Not for a
  let-go in which the driver pushes against the request (they are steering), nor when it isn't asked to steer: disengaged,
  braking, at standstill. Nor for a start that is held, nor for the let-go after a start that steered only because its time was
  up: request and wheel never agreed, and in the recorded drives that is the driver's own turn (8 of 27 notices). The hand is told from the mean torque,
  because steeringPressed also reads the shaking that makes openpilot let go, and would keep it quiet."""
  def __init__(self):
    self.alert = False
    self.waiting = False  # let go, and the driver not told yet
    self.was_steering = False
    self.agree_frames = 0
    self.agreed = False  # the request and the wheel, since this steering began
    self.frames = 0
    self.torques: deque[float] = deque(maxlen=LET_GO_TORQUE_FRAMES)

  def update(self, wanted: bool, steering: bool, behind: float, torque: float):
    """steering: the last command was level 2. behind: the request less the wheel angle, deg. torque: positive to the left"""
    self.torques.append(torque)
    hand = sum(self.torques) / len(self.torques)
    let_go = wanted and self.was_steering and not steering
    if let_go:
      self.waiting = self.agreed and hand * (1 if behind > 0 else -1) > -LET_GO_HAND
    elif not wanted or steering:
      self.waiting = self.alert = False
    self.was_steering = wanted and steering
    self.agree_frames = self.agree_frames + 1 if wanted and not let_go and abs(behind) < LET_GO_AGREE_ANGLE else 0
    self.agreed = self.agree_frames >= LET_GO_AGREE_FRAMES or self.agreed and self.was_steering
    self.frames = self.frames + 1 if self.waiting and abs(behind) > LET_GO_ANGLE and abs(hand) < LET_GO_HAND else 0
    if self.frames >= LET_GO_FRAMES:
      self.waiting, self.alert = False, True
    elif abs(hand) >= LET_GO_HAND:
      self.alert = False


class Resting:
  """openpilot is asked to steer and does not, for RESTING_FRAMES, with a light hand on the wheel and the wheel far from the request: whatever hold it is, and
  all through it, where LetGo decides once. From then until it steers again, a hand comes or it isn't asked to steer, but for a steering that comes at once
  long enough to be read."""
  def __init__(self):
    self.told = False
    self.frames = 0  # in a row that call for it
    self.shown = 0

  def update(self, wanted: bool, steering: bool, behind: float, hand: float):
    light = abs(hand) < LET_GO_HAND
    self.frames = self.frames + 1 if wanted and not steering and light and abs(behind) > LET_GO_ANGLE else 0
    self.told = self.frames >= RESTING_FRAMES or self.told and wanted and light and (not steering or self.shown < RESTING_SHOWN_FRAMES)
    self.shown = self.shown + 1 if self.told else 0


class SteerWatch:
  def __init__(self):
    self.alert = False
    self.sent = 0  # commands sent; the last one's number
    self.counter = 0  # the last one's 8-bit counter, by which its echo names it
    self.steering: deque[bool] = deque(maxlen=256)  # whether each was level 2, the last one last
    self.accepted = 0  # the newest command accepted, or not to be counted
    self.steering_accepted = 0  # the same for level 2, past the limit
    self.hands_off = HANDS_FRAMES_PAST_LIMIT  # frames since the driver steered
    self.let_go = LetGo()
    self.resting = Resting()
    self.returning = False  # the MDPS let go and does not steer again yet

  def update(self, echoes: list[tuple[int, bool]], wanted: bool, past_limit: bool, driver: bool,
             behind: float, torque: float, released: bool = False, missing: bool = False):
    """One frame, before the next command. echoes: (counter, refused) as angle_echo.py takes them. wanted: openpilot is asked to
    steer and may, whether or not it holds. past_limit: the wheel is past the panda's angle limit. behind, torque: see LetGo.
    released: engaged, and the MDPS has let go of the steering (steer_release.py). Told at once and with a hand on the wheel too: it is that hand
    that hides it. missing: engaged and moving, and the MDPS does not steer: after a release it is told for as long as that lasts."""
    self.returning = released or self.returning and missing
    for counter, refused in echoes:
      age = (self.counter - counter) & 0xFF
      if not refused and age < len(self.steering):
        self.accepted = max(self.accepted, self.sent - age)
        if self.steering[-1 - age]:
          self.steering_accepted = max(self.steering_accepted, self.sent - age)
    if not wanted:
      self.accepted = self.sent
    if not wanted or not past_limit:
      self.steering_accepted = self.sent
    self.hands_off = 0 if driver else self.hands_off + 1
    steering = len(self.steering) > 0 and self.steering[-1]
    self.let_go.update(wanted, steering, behind, torque)
    self.resting.update(wanted, steering, behind, sum(self.let_go.torques) / len(self.let_go.torques))
    self.alert = (self.returning or self.let_go.alert or
                  self.sent - self.accepted >= STEER_WATCH_FRAMES and self.hands_off >= HANDS_FRAMES or
                  self.sent - self.steering_accepted >= STEER_WATCH_FRAMES and self.hands_off >= HANDS_FRAMES_PAST_LIMIT)

  def on_sent(self, counter: int, steering: bool):
    self.sent += 1
    self.counter = counter
    self.steering.append(steering)
