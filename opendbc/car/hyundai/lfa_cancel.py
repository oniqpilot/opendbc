"""When the cluster copy may hide the camera's "lane following assist deactivated" (CCNC_0x161 ALERTS_2 3 with its fast beep), and its
"highway driving assist deactivated" (4, the same beep) or "press OK to enable lane change assist" (6).

The camera sees no hands on the wheel, asks for them (ALERTS_2 1, 2: hidden while openpilot is engaged) and 25 s later cancels
its own LFA. openpilot's steering does not depend on that LFA, so the message is hidden only while openpilot really steers, or
is stopped, where it does not steer by design. If our steering is gone for longer the driver sees the message, and from then on
until the camera takes it down: no blinking, no second beep. The panda has the same rule with wider windows (hyundai_canfd.h).
The other two go only while openpilot steers, not at a stop.
"""
from collections import deque

STEER_FRAMES = 25  # since a steering command was accepted. The longest refusal burst that ended by itself in the recorded drives: 12
STOP_FRAMES = 40  # since the stop: steering is back 0.2 s after a pull-away (the start check), 0.23 s in 138 of 149 recorded ones
STOPPED_SPEED = 0.3  # m/s, below it controlsd does not ask to steer


class LfaCancel:
  def __init__(self):
    self.sent = 0  # LFA_ALT commands sent, one per frame; the last one's number
    self.counter = 0  # the last one's 8-bit counter, by which its echo names it
    self.steering: deque[bool] = deque(maxlen=256)  # whether each was level 2, the last one last
    self.steered = -STEER_FRAMES - 1  # the newest level 2 command the panda accepted
    self.stopped = -STOP_FRAMES - 1  # the newest command sent while engaged and stopped
    self.shown = False  # the message reached the cluster
    self.text_shown = False  # so did one of the other two

  def update(self, echoes: list[tuple[int, bool]], stopped: bool):
    """One frame, before the next command. echoes: (counter, refused) as angle_echo.py takes them. stopped: engaged and not moving."""
    for counter, refused in echoes:
      age = (self.counter - counter) & 0xFF
      if not refused and age < len(self.steering) and self.steering[-1 - age]:
        self.steered = max(self.steered, self.sent - age)
    if stopped:
      self.stopped = self.sent + 1

  def on_sent(self, counter: int, steering: bool):
    self.sent += 1
    self.counter = counter
    self.steering.append(steering)

  def hide(self, message: bool, allowed: bool) -> bool:
    """One camera frame. message: it carries the text, whatever stands beside it; allowed: it may be hidden in this frame.
    Returns whether to."""
    recent = self.sent - self.steered <= STEER_FRAMES or self.sent - self.stopped <= STOP_FRAMES
    hidden = message and allowed and recent and not self.shown
    self.shown = message and not hidden
    return hidden

  def hide_text(self, message: bool, allowed: bool) -> bool:
    """hide() for the other two, which share one field: both are never there together"""
    hidden = message and allowed and self.sent - self.steered <= STEER_FRAMES and not self.text_shown
    self.text_shown = message and not hidden
    return hidden
