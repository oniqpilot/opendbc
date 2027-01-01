"""Host side of the panda's standstill engage (hyundai_canfd.h): one SET / RES press engages with the camera's MAIN off, at a full
stop or at any speed.

The panda decides, and openpilot asks it: a release with the camera's MAIN off is kept back until the panda has reported its
controls_allowed after it (pandaStates, 10 Hz, so about 0.1 s at most). Allowed: cruise reads available and the release goes out in
the same carState, which engages. Not allowed: the release goes out with cruise off, the ordinary refusal, and the next press asks
again. Following the panda from the frames alone is not enough: it also exits where no frame shows it, such as its heartbeat check
2-3 s after a press openpilot refused, and the frames of one update have no known order between messages. What the frames do show
still counts: the brake, CANCEL or MAIN with the release or after it refuses the press, and so does an open door, an open belt or
another gear seen meanwhile (selfdrived refuses one that is still there, and says which).

With ask_with_main (hda_main.py) a release with the camera's MAIN on asks the panda as well: it may be turning that MAIN off just then. And
the driver's MAIN ends cruise by itself, as in the panda: the camera may take it and the panda's own press for one. Only a frame that follows
the last one is such a press, not an old one that comes again.

While engaged the same reports tell whether the panda is still on (panda_off); pandad publishes the frames it has read before it
asks for that state, so an exit that is in the frames, such as the brake's, is always seen there first.
"""
from opendbc.car import structs
from opendbc.car.hyundai.values import Buttons

ButtonType = structs.CarState.ButtonEvent.Type

ENGAGE_BUTTONS = (Buttons.SET_DECEL, Buttons.RES_ACCEL)
MAX_WAIT_FRAMES = 30     # carState frames for the panda's answer, three of its reports; then the press is refused
ENGAGE_FRAMES = 50       # openpilot has this long to engage on the press
STANDSTILL_KPH = 12 * 0.03125  # as in carState and the panda
BUTTON_ADDR = 0x1CF
MAX_BUTTON_COUNTER = 14        # the car's, after which comes 0. This and the gap as in the panda
MAX_BUTTON_GAP_NS = 100_000_000


class StandstillEngage:
  def __init__(self, enabled: bool = False):
    self.enabled = enabled
    self.ask_with_main = False
    self.active = False   # cruise is available on the driver's press, not the camera's MAIN
    self.started = False  # active began on this update
    self.refused = False  # the panda said no on this update, or the driver's MAIN ended cruise
    self._waiting = 0     # updates since a release whose answer is not here yet, 0: none
    self._release = None  # its button event
    self._release_ns = 0
    self._release_main = False  # the camera's MAIN then
    self._blocked = False  # a door, the belt or the gear was in the way since the release
    self._newest = Buttons.NONE  # the button carState last saw
    self._ns = 0  # the newest CAN batch
    self._button_counter = 0  # the last button frame
    self._button_ns = 0
    self._panda_allowed = False
    self._panda_ns = 0
    self._camera_main = False
    self._braking = False  # the brake and the wheels at the last update's end
    self._moving = False
    self._age = 0
    self._engaged = False

  def panda_state(self, controls_allowed: bool, now_ns: int) -> None:
    """Each pandaStates, with its logMonoTime: the clock of the CAN batches."""
    self._panda_allowed, self._panda_ns = controls_allowed, now_ns

  @property
  def panda_off(self) -> bool:
    """Active, but the panda is off, for a reason that is in none of the frames it had by then."""
    return self.active and not self._panda_allowed and self._ns > self._panda_ns

  def update_can(self, cp, cp_cam, blocked: bool) -> bool:
    """update() from the parsers: every frame since the last carState, not only the newest of each"""
    wheels = cp.vl_all["WHEEL_SPEEDS"]
    moving = [any(v > STANDSTILL_KPH for v in frame) for frame in zip(*(wheels[f"WHL_Spd{w}Val"] for w in ("FL", "FR", "RL", "RR")), strict=True)]
    braking = [b == 1 for b in cp.vl_all["TCS"]["DriverBraking"]]
    buttons = cp.vl_all["CRUISE_BUTTONS"]
    main_buttons = self._main_presses(buttons, cp.message_states[BUTTON_ADDR].timestamps) if self.ask_with_main else buttons["ADAPTIVE_CRUISE_MAIN_BTN"]
    return self.update(cp_cam.vl["SCC_CONTROL"]["MainMode_ACC"] == 1 or 1 in cp_cam.vl_all["SCC_CONTROL"]["MainMode_ACC"], moving, braking,
                       buttons["CRUISE_BUTTONS"], main_buttons, max(cp.last_nonempty_nanos, cp_cam.last_nonempty_nanos), blocked)

  def _main_presses(self, buttons, timestamps) -> list[bool]:
    """MAIN in each button frame, if that frame follows the one before it"""
    frames = zip(reversed(buttons["COUNTER"]), reversed(buttons["ADAPTIVE_CRUISE_MAIN_BTN"]), reversed(timestamps), strict=False)
    presses = []
    for counter, main, ns in reversed(list(frames)):  # the newest: the parser keeps more times than these, or fewer after a long wait
      follows = counter == (self._button_counter + 1) % (MAX_BUTTON_COUNTER + 1) and ns - self._button_ns <= MAX_BUTTON_GAP_NS
      presses.append(main == 1 and follows)
      self._button_counter, self._button_ns = counter, ns
    return presses

  def update(self, camera_main: bool, moving: list, braking: list, buttons: list, main_buttons: list, now_ns: int,
             blocked: bool = False) -> bool:
    """One carState update: the wheel, brake and button frames since the last one, oldest first, and the time of its newest CAN
    batch. blocked: a door or the belt is open, or not in drive. True while active."""
    self.started = self.refused = False
    if not self.enabled:
      return False
    # the panda exits on the brake's rising edge and on every frame with it held while moving
    braking, moving = [self._braking, *braking], [self._moving, *moving]
    exits = any(now and not before for before, now in zip(braking, braking[1:], strict=False)) or (any(braking) and any(moving))
    exits = exits or any(main_buttons) or Buttons.CANCEL in buttons
    self._braking, self._moving, self._ns = braking[-1], moving[-1], now_ns
    if camera_main or exits:
      self.active = False  # the camera's MAIN is the gate again, or the panda has exited
    if self.ask_with_main and any(main_buttons):
      self.refused = True

    with_main = camera_main and self._camera_main
    self._blocked = blocked or (self._blocked and self._waiting > 0)
    if self._waiting:
      if exits or any(b != Buttons.NONE for b in buttons) or self._waiting >= MAX_WAIT_FRAMES:
        self._answer(False, camera_main)
      elif self._panda_ns > self._release_ns:
        self._answer(self._panda_allowed and (blocked or not self._blocked) and (camera_main or not self._release_main), camera_main)
      else:
        self._waiting += 1
    # with openpilot on, a release changes the set speed; with the camera's MAIN on before and after it, it engages by itself
    elif len(buttons) and buttons[-1] == Buttons.NONE and self._newest in ENGAGE_BUTTONS and \
         not (self._engaged and (self.active or with_main)) and (self.ask_with_main or not with_main):
      if exits:  # before or after the release, whatever the panda reports: this press does not engage
        self.refused = True
      else:
        self._waiting, self._release_ns, self._release_main = 1, now_ns, camera_main

    if len(buttons):
      self._newest = buttons[-1]
    self._camera_main = camera_main
    return self.active

  def _answer(self, allowed: bool, camera_main: bool) -> None:
    self._waiting = 0
    self.refused = not allowed
    self.active = self.started = allowed and not camera_main
    self._age, self._engaged = 0, False

  def button_events(self, events: list) -> list:
    """carState's button events of this update, without a release that waits, and with the one that was answered"""
    if self._waiting == 1:
      self._release = next((b for b in events if not b.pressed and b.type in (ButtonType.accelCruise, ButtonType.decelCruise)), None)
      return [b for b in events if b is not self._release]
    if self._release is not None and not self._waiting:
      events, self._release = [self._release, *events], None
    return events

  def openpilot(self, enabled: bool) -> None:
    """Once per carState: openpilot disengaged, or refused the press, so the press is spent."""
    self._age += 1
    if self.active and not enabled and (self._engaged or self._age > ENGAGE_FRAMES):
      self.active = False
    self._engaged = enabled
