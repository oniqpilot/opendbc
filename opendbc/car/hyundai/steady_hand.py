"""Whether a hand steers, told apart from the steering wheel shaking.

In a turn the wheel can ring at about 9 Hz, and its inertia then swings the torque sensor past the threshold to both sides.
steeringPressed looks only at |torque|, so it takes that for a hand and the car lets go of the wheel mid-turn (2026-12-24 11:25:50).
A hand pushes one way. So each direction has its own count, with steeringPressed's threshold and frames, and a reading past the
threshold the other way empties it. For FLIP_FRAMES after such a change of side a mean past the threshold is a hand too: one that
pushes against the shaking. Without a change of side the answer is steeringPressed's, on every frame.
"""
from collections import deque

PRESS_FRAMES = 5  # as carstate.py gives update_steering_pressed
MEAN_FRAMES = 10  # about one swing of the wheel
FLIP_FRAMES = 30


class SteadyHand:
  def __init__(self, threshold: float):
    self.enabled = False  # card sets it from OniqSteadyHand; off, the controller uses steeringPressed
    self.threshold = threshold
    self.left = self.right = 0
    self.side = 0  # of the last reading past the threshold: 1 left, -1 right
    self.since_flip = FLIP_FRAMES
    self.recent: deque[float] = deque([0.] * MEAN_FRAMES, maxlen=MEAN_FRAMES)
    self.pressed = False

  def update(self, torque: float) -> bool:
    side = 1 if torque > self.threshold else -1 if torque < -self.threshold else 0
    self.since_flip = 0 if side and side == -self.side else min(self.since_flip + 1, FLIP_FRAMES)
    self.side = side or self.side
    self.left = self._count(self.left, side, 1)
    self.right = self._count(self.right, side, -1)
    self.recent.append(torque)
    against_shaking = self.since_flip < FLIP_FRAMES and abs(sum(self.recent)) > self.threshold * MEAN_FRAMES
    self.pressed = max(self.left, self.right) > PRESS_FRAMES or against_shaking
    return self.pressed

  @staticmethod
  def _count(count: int, side: int, own: int) -> int:
    if side == -own:
      return 0
    return min(max(count + (1 if side == own else -1), 0), PRESS_FRAMES * 2 + 1)
