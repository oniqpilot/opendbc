"""Host side of the panda's standstill engage (hyundai_canfd.h): one SET / RES press engages with the camera's MAIN off, at a full
stop or at any speed. The panda decides; this follows the same frames so cruise reads available from the release the panda enters on.

It asks a little more than the panda (a fresher camera frame, a release that carState reports as a button event). Frames of one
update have no known order between messages, so a brake that may have exited controls anywhere in it, before or after its button
frames, drops the press, and the next one must follow a no-button frame of a later update: the panda needs one after its exit.
So openpilot does not engage where the panda did not. One case is left, as with the camera's MAIN on: a corrupt frame, which the
parser drops without a word, exits controls in the panda only. The panda then blocks openpilot's commands and the controls
mismatch check disengages.
"""
from itertools import islice

from opendbc.car.hyundai.values import Buttons

NOT_READY = -1
MAX_GAP_NS = 90_000_000  # between button frames, and the age of the camera's MAIN; the panda's is 100 ms
COUNTERS = 15            # the car's button counter runs 0-14, never 15
ENGAGE_FRAMES = 50       # openpilot has this long to engage on the press
STANDSTILL_KPH = 12 * 0.03125  # as in carState and the panda


class StandstillEngage:
  def __init__(self, enabled: bool = False):
    self.enabled = enabled
    self.active = False   # cruise is available on the driver's press, not the camera's MAIN
    self.started = False  # active began on this update
    self._button = NOT_READY  # the button held since its press; NONE: the last frame had no button
    self._button_ns = 0
    self._counter = 0
    self._newest = NOT_READY  # the button carState last saw
    self._braking = False  # the brake and the wheels at the last update's end
    self._moving = False
    self._age = 0
    self._engaged = False

  def update_can(self, cp, cp_cam) -> bool:
    """update() from the parsers: every frame since the last carState, not only the newest of each"""
    wheels, main = cp.vl_all["WHEEL_SPEEDS"], cp_cam.vl_all["SCC_CONTROL"]["MainMode_ACC"]
    moving = [any(v > STANDSTILL_KPH for v in frame) for frame in zip(*(wheels[f"WHL_Spd{w}Val"] for w in ("FL", "FR", "RL", "RR")), strict=True)]
    braking = [b == 1 for b in cp.vl_all["TCS"]["DriverBraking"]]
    now, buttons = next(reversed(cp.message_states[0x1cf].timestamps), 0), cp.vl_all["CRUISE_BUTTONS"]
    # the camera's last frame up to the button's and the one before it: frames sent together share a time, so the last may be a later one
    t = list(islice((t for t in reversed(cp_cam.message_states[0x1a0].timestamps) if t <= now), 2))
    camera_known = len(t) == 2 and max(now - t[0], t[0] - t[1]) <= MAX_GAP_NS
    return self.update(cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1 or 1 in main, camera_known, moving, braking, buttons["CRUISE_BUTTONS"],
                       buttons["ADAPTIVE_CRUISE_MAIN_BTN"], buttons["COUNTER"], now)

  def update(self, camera_main: bool, camera_known: bool, moving: list, braking: list, buttons: list, main_buttons: list, counters: list,
             now_ns: int) -> bool:
    """One carState update: the button frames since the last one, the newest at now_ns, and the wheel and brake
    frames, oldest first. True while active."""
    self.started = False
    if not self.enabled:
      return False
    # the panda exits on the brake's rising edge and on every frame with it held while moving
    braking, moving = [self._braking, *braking], [self._moving, *moving]
    brake_exit = any(now and not before for before, now in zip(braking, braking[1:], strict=False)) or (any(braking) and any(moving))
    self._braking, self._moving = braking[-1], moving[-1]
    ready = camera_known and not camera_main and not brake_exit
    if camera_main or brake_exit:
      self.active = False  # the camera's MAIN is the gate again; the brake exits controls as in the panda
    if not ready:
      self._button = NOT_READY

    released = False
    for button, main, counter in zip(buttons, main_buttons, counters, strict=True):
      held = self._button if now_ns - self._button_ns <= MAX_GAP_NS and counter == (self._counter + 1) % COUNTERS else NOT_READY
      self._button, self._counter, released = NOT_READY, counter, False
      if main or button == Buttons.CANCEL:
        self.active = False
      elif button == Buttons.NONE:
        self._button = NOT_READY if brake_exit else Buttons.NONE
        released = ready and held in (Buttons.SET_DECEL, Buttons.RES_ACCEL)
      elif button in (Buttons.SET_DECEL, Buttons.RES_ACCEL) and ready and held in (Buttons.NONE, button):
        self._button = button
    # a press and its release in one late update make no button event, so openpilot would not engage: neither does this
    if released and self._newest in (Buttons.SET_DECEL, Buttons.RES_ACCEL) and not self.active:
      self.active = self.started = True
      self._age, self._engaged = 0, False
    if len(buttons):
      self._button_ns, self._newest = now_ns, buttons[-1]
    return self.active

  def openpilot(self, enabled: bool) -> None:
    """Once per carState: openpilot disengaged, or refused the press, so the press is spent."""
    self._age += 1
    if self.active and not enabled and (self._engaged or self._age > ENGAGE_FRAMES):
      self.active = False
    self._engaged = enabled
