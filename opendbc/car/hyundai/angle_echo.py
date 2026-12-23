"""What became of each LFA_ALT (0xCB) angle command: the panda returns every frame it is given, on bus 128 + bus when it sent
it to the car and 192 + bus when its safety refused it.

Why (2026-12-22, route 0000001e seg 14, and 6 more on 1.0.7-1.0.18): one command was lost before the panda. The next was two
steps from the last one the panda had accepted, more than its rate limit, and refused; a refusal puts the panda's baseline at
the measured angle, while the controller kept stepping from its own last command. So every later one was refused too, until
the request happened to come back to the wheel: up to 4 s of no steering, with no alert.

So a command whose echo says refused restarts the command where the panda's baseline is, at the measured angle, once; from there
it goes on under the normal rate limits. Echoes come up to 3 frames late, so not while a command the panda may have taken (one
near the wheel, a restart too) is still on its way: that one would be the baseline, and going back to the wheel refused. Unless it
refused two such commands already: then they aren't near enough, and waiting for the next one could go on for as long as the wheel
moves along with them.
"""
from collections import deque

NEAR_REFUSED_MAX = 2


class AngleEcho:
  def __init__(self):
    self.sent = 0  # commands sent; the last one's number. Echoes name a command by its 8-bit counter
    self.counter = 0  # the last one's counter
    self.last_echo = 0  # the newest command with an echo
    self.refused = False  # what it said
    self.near: deque[int] = deque(maxlen=8)  # commands sent near the wheel since the last restart, that one included
    self.near_refused = 0  # of these, refused in a row

  def update(self, echoes: list[tuple[int, bool]]) -> bool:
    """One frame, before the next command. echoes: (counter, refused) since the last call. Returns whether to restart."""
    # the accepted and the refused ones come in two lists: back in the order they were sent
    for age, refused in sorted((((self.counter - counter) & 0xFF, refused) for counter, refused in echoes), reverse=True):
      number = self.sent - age
      if number > self.last_echo:  # else not one of ours, or behind a later one's
        self.last_echo, self.refused = number, refused
        self.near_refused = self.near_refused + (number in self.near) if refused else 0
    return self.refused and (not self.near_counts or all(number <= self.last_echo for number in self.near))

  @property
  def near_counts(self) -> bool:
    """whether being near the wheel still says that the panda may take a command"""
    return self.near_refused < NEAR_REFUSED_MAX

  def on_restart(self):
    self.near.clear()
    self.near.append(self.sent + 1)
    self.near_refused = 0

  def on_sent(self, counter: int, steering: bool, near: bool):
    """near: within one step of the measured angle, where the panda's baseline is after a refusal."""
    self.sent += 1
    self.counter = counter
    if not steering:
      self.refused = False  # not steering sends the measured angle, which the panda takes
    if near:
      self.near.append(self.sent)
