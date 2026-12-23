"""Whether to tell the driver to steer: openpilot is asked to steer and the car isn't getting it. It only watches: the
controller never reads it back, so no command depends on it.

Two ways, each for STEER_WATCH_FRAMES in a row:
- no LFA_ALT (0xCB) of any level was accepted: refused, or lost before the panda (no echo). The MDPS drops out 0.51 s after the
  last one it got. openpilot's own holds (start check, tracking hold) send level 1, which the panda accepts, so a hold is not
  counted, however long it is (review r3: a short burst of refusals at turn-in, then the start hold, was reported as a fault).
- the wheel is past the panda's own angle limit, and no steering (level 2) was accepted: engaging there steers nothing until the
  wheel is back. Level 1 keeps the MDPS alive, so there is no deadline, and it is where a driver in a tight turn is too.

Quiet while the driver steers and for a while after, as the hand torque comes and goes in a turn: longer for the second, where
nearly every case in the recorded drives is the driver unwinding a tight turn.
"""
from collections import deque

STEER_WATCH_FRAMES = 25  # longest burst in 1.8 h of recorded steering that ended by itself: 12
HANDS_FRAMES = 50
HANDS_FRAMES_PAST_LIMIT = 150


class SteerWatch:
  def __init__(self):
    self.alert = False
    self.sent = 0  # commands sent; the last one's number
    self.counter = 0  # the last one's 8-bit counter, by which its echo names it
    self.steering: deque[bool] = deque(maxlen=256)  # whether each was level 2, the last one last
    self.accepted = 0  # the newest command accepted, or not to be counted
    self.steering_accepted = 0  # the same for level 2, past the limit
    self.hands_off = HANDS_FRAMES_PAST_LIMIT  # frames since the driver steered

  def update(self, echoes: list[tuple[int, bool]], wanted: bool, past_limit: bool, driver: bool):
    """One frame, before the next command. echoes: (counter, refused) as angle_echo.py takes them. wanted: openpilot is asked to
    steer and may, whether or not it holds. past_limit: the wheel is past the panda's angle limit."""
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
    self.alert = (self.sent - self.accepted >= STEER_WATCH_FRAMES and self.hands_off >= HANDS_FRAMES or
                  self.sent - self.steering_accepted >= STEER_WATCH_FRAMES and self.hands_off >= HANDS_FRAMES_PAST_LIMIT)

  def on_sent(self, counter: int, steering: bool):
    self.sent += 1
    self.counter = counter
    self.steering.append(steering)
