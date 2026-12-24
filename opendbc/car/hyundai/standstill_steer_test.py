"""Standstill steering test (Ioniq 9, openpilot longitudinal): turns the wheel in steps up to 175 deg in a parked-lot test, to
see whether the MDPS follows LFA_ALT (0xCB) at 0 km/h. Off by default; card arms it from the driver's setting.
A run starts from a turn signal (all steps to one side) or from a sent request (steps up to one angle). Either way it holds the
last angle for HOLD_S and brings the wheel back by itself. A request only asks: it is looked at once, in the first REQUEST_NS
after it was sent, and is refused unless the test is armed and ready. When its sender goes quiet the step on hand is the last.

Why it needs openpilot engaged with the brake held: the panda allows steering only with controls on, and the brake pressed
before SET keeps them on (openpilot is then preEnabled). On its own, releasing that brake would enable openpilot and the car
could set off. So while armed:
  - cruise is unavailable unless the car stands in D with the brake pressed (available()), which disengages openpilot on the very
    carState that shows the brake released, before it could become enabled
  - the car controller asks for no acceleration and no normal steering at all, whatever CarControl says
The panda does not limit the rate at a standstill (it takes a step of 103 deg): RATE_DEG_S here is the only limit.
"""
import json

from opendbc.car import structs
from opendbc.car.carlog import carlog

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

STEP_DEG = 25.
CAP_DEG = 175.  # the panda's limit
RATE_DEG_S = 20.
HOLD_S = 3.  # at each step
CENTER_HOLD_S = 0.5
WAIT_ERROR_DEG = 6.  # the command waits for a wheel further away than this, so it never winds up against it
STUCK_S = 1.5  # waiting this long: the wheel does not follow
REACHED_DEG = 3.  # at the end of a step's hold
MOVED_ERROR_DEG = 12.  # the command never gets this far ahead: something else turned the wheel
MDPS_ACTIVE_S = 0.5  # the MDPS answers a request within 5 frames on the road
START_DEG = 10.
READY_S = 1.
MAX_GAP_S = 0.05
MAX_RUN_S = 90.
REQUEST_NS = 3_000_000_000
NEW_ANGLE_S = 35.  # of a run: one from side to side after it still ends within MAX_RUN_S
DISARM_NS = 1_000_000_000  # disengaged and no SET / RES for this long: no accepted press is still on its way
OVER_MS = 10 / 3.6  # driven off: the test is over until it is switched off and on again
LINK_NS = 1_500_000_000  # a sender quiet for this long is gone
HARD_TORQUE = 500  # twice STEER_THRESHOLD on one frame; steeringPressed takes 5 frames over the threshold


def mdps_state(dat: bytes) -> tuple[int, int]:
  """MDPS (0xEA): ADASAciActvSta_Lv2, and the fault bits: WrngLmpSta 0-2, LkaFailSta 3-4, ADAS_AciFltSig 5-6, its Lv2 7-9"""
  return dat[18] & 0xF, dat[3] & 0x7 | dat[6] >> 6 << 3 | dat[15] >> 6 << 5 | (dat[18] >> 4 & 0x7) << 7


def steps_to(target: float, wheel: float) -> list[float]:
  """Every STEP_DEG on the way out to the target, the target, and the centre again"""
  side = 1 if target >= 0 else -1
  steps = [side * STEP_DEG * i for i in range(1, int(CAP_DEG / STEP_DEG) + 1) if side * wheel < STEP_DEG * i < abs(target)]
  return [*steps, target, 0.] if target else [0.]


class StandstillSteerTest:
  def __init__(self, params):
    self.params = params
    self.requested = False  # the driver's setting
    self.armed = False
    self.over = False  # driven off since it was switched on
    self.pressing = False  # SET or RES is down
    self.busy_ns = 0  # when openpilot was last engaged or SET / RES last used
    self.cancel = False  # a run ended or was refused: openpilot has to disengage
    self.targets: list[float] = []  # still to go; empty when no run is on
    self.releasing = ""  # why the wheel is being handed back
    self.command = 0.
    self.gain = 0
    self.start_ns = self.last_ns = self.ready_ns = 0
    self.held_s = self.stuck_s = 0.
    self.run_request: int | None = None  # the request being carried out
    self.link = (0, 0)  # as card last read it: a request and when its sender was last heard; only shortens a run
    self.link_from_ns = 0  # the last request counts as hearing it
    self.follow_s: float | None = None  # from the command at a step to the wheel within 1 deg of it
    self.torque_max = 0.  # MDPS motor torque since the last step
    self.blinkers = (True, True)  # no edge from a lamp already on
    self.request: tuple[int, float] | None = None  # as card last read it: when it was sent (monotonic) and the angle, left +
    self.stop: int | None = None  # as card last read it: when it was sent
    self.seen: tuple[int, float] | None = None
    self.seen_stop: int | None = None
    self.request_ns = 0  # the newest stamp ever seen, on a refused request too
    self.status: dict | None = None  # for card to pass on; replaced, never changed in place. None until armed or asked

  @property
  def running(self) -> bool:
    return bool(self.targets)

  @staticmethod
  def _held(CS) -> bool:
    return CS.standstill and CS.brakePressed and not CS.gasPressed and CS.gearShifter == GearShifter.drive

  def available(self, CS, enabled: bool) -> bool:
    """Once per carState, before it is published: whether cruise may stay available. Arms and disarms only while disengaged,
    and disarms late: a SET just accepted, which card cannot see yet, must still be answered by an unavailable cruise."""
    if not self.armed and not self.requested:
      self.over = self.pressing = False  # a release is not seen from here on
      return True
    for event in CS.buttonEvents:
      if event.type in (ButtonType.decelCruise, ButtonType.accelCruise, ButtonType.resumeCruise):
        self.pressing = event.pressed
        self.busy_ns = self.last_ns
    if enabled or self.pressing:
      self.busy_ns = self.last_ns
    if not enabled:
      self.cancel = False
      if min(CS.vEgo, CS.vEgoRaw) > OVER_MS:
        self.over, self.armed = True, False
      elif self.requested:
        self.armed = not self.over
      elif self.last_ns - self.busy_ns >= DISARM_NS:
        self.armed = False
    return not self.armed or (self.requested and self._held(CS) and not self.cancel)

  def _stop_reason(self, CC, CS, refused: bool) -> str:
    """Why the wheel must be let go on this frame, or not turned at all"""
    out = CS.out
    lv2, fault = mdps_state(CS.mdps_dat) if len(CS.mdps_dat) == 24 else (0, 1)
    checks = (
      ("setting_off", not self.requested or not self.armed),
      ("disengaged", not CC.enabled),
      ("brake_released", not out.brakePressed),
      ("moving", not out.standstill),
      ("gas", out.gasPressed),
      ("gear", out.gearShifter != GearShifter.drive),
      ("door", out.doorOpen),
      ("belt", out.seatbeltUnlatched),
      ("driver", out.steeringPressed or abs(out.steeringTorque) > HARD_TORQUE),
      ("mdps_fault", bool(fault) or out.steerFaultTemporary or out.steerFaultPermanent),
      ("can", not out.canValid),
      ("lateral_active", CC.latActive),
      ("panda_refused", refused),
      ("mdps_not_active", self.running and not self.releasing and self.last_ns - self.start_ns > MDPS_ACTIVE_S * 1e9 and lv2 != 2),
      ("wheel_moved", self.running and not self.releasing and abs(self.command - out.steeringAngleDeg) > MOVED_ERROR_DEG),
    )
    return next((name for name, bad in checks if bad), "")

  def _log(self, event: str, CS, **kw) -> dict:
    out = CS.out
    entry = {"event": event, "command": round(self.command, 1), "wheel": round(out.steeringAngleDeg, 1),
             "driver_torque": round(out.steeringTorque), "mdps_torque": round(out.steeringTorqueEps, 1),
             "faults": mdps_state(CS.mdps_dat)[1] if len(CS.mdps_dat) == 24 else None, **kw}
    carlog.warning("standstill_steer_test " + json.dumps(entry))
    return entry

  def _publish(self, CS, now_ns: int, **kw) -> None:
    lv2, faults = mdps_state(CS.mdps_dat) if len(CS.mdps_dat) == 24 else (None, None)
    last = self.status or {"answer": None, "held": [], "end": ""}
    self.status = {**last, "t": now_ns, "armed": self.armed, "running": self.running, "request": self.run_request,
                   "target": self.targets[0] if self.targets else None,
                   "command": round(self.command, 1), "wheel": round(CS.out.steeringAngleDeg, 1),
                   "driver_torque": round(CS.out.steeringTorque), "mdps_torque": round(CS.out.steeringTorqueEps, 1),
                   "mdps_active": lv2 == 2, "faults": faults, "waiting": "", **kw}

  def _end(self, reason: str, CS, now_ns: int) -> None:
    self._log("end", CS, reason=reason)
    self.targets, self.releasing, self.gain, self.cancel = [], "", 0, True
    self._publish(CS, now_ns, end=reason)

  def _asked(self, now_ns: int) -> tuple[float | None, str]:
    """The request to act on in this frame, if any, or why the one just seen is not acted on. Each is looked at once."""
    if self.request is None or self.request == self.seen:
      return None, ""
    self.seen = self.request
    sent_ns, angle = self.request
    newest, self.request_ns = sent_ns > self.request_ns, max(sent_ns, self.request_ns)
    if not newest or not 0 <= now_ns - sent_ns <= REQUEST_NS:
      return None, "expired"
    return (angle, "") if abs(angle) <= CAP_DEG else (None, "over_the_limit")

  def update(self, CC, CS, refused: bool, now_ns: int) -> tuple[float, int] | None:
    """Once per control frame. The angle and gain (raw counts) to ask for, or None: not steering."""
    if not self.armed and not self.running and self.request == self.seen and self.stop == self.seen_stop and \
       (self.status is None or not self.status["armed"]):
      self.last_ns, self.blinkers = now_ns, (True, True)
      return None
    dt = (now_ns - self.last_ns) * 1e-9
    self.last_ns = now_ns
    lamps, before = (CS.out.leftBlinker, CS.out.rightBlinker), self.blinkers
    self.blinkers = lamps
    angle, no = self._asked(now_ns)
    stop, self.seen_stop = self.stop not in (None, self.seen_stop), self.stop
    if not self.armed and not self.running:
      self.ready_ns = 0
      if angle is not None or no:
        self._publish(CS, now_ns, answer=(self.seen[0], no or "not_armed"))
      elif self.status is not None and self.status["armed"]:
        self._publish(CS, now_ns)
      return None

    reason = self._stop_reason(CC, CS, refused)
    if not self.running:
      self._idle(reason, before == (False, False) and lamps[0] != lamps[1], angle, no, stop, CS, now_ns)
      return None
    if not reason and not 0 <= dt <= MAX_GAP_S:
      reason = "late"
    if reason:
      if angle is not None or no:
        self._publish(CS, now_ns, answer=(self.seen[0], no or reason))
      self._end(reason, CS, now_ns)
      return None
    if stop and not self.releasing:
      self.releasing = "stopped"
    if angle is not None and self.releasing:
      no = "letting_go"
    elif angle and now_ns - self.start_ns > NEW_ANGLE_S * 1e9:
      no = "run_too_long"
    elif angle is not None:
      self._aim(steps_to(angle, self.command), now_ns, self.request_ns)
      self._log("request", CS, target=angle)
      no = "accepted"
    if no:
      self._publish(CS, now_ns, answer=(self.seen[0], no))
    of, heard_ns = self.link
    heard_ns = max(self.link_from_ns, heard_ns if of == self.run_request and heard_ns <= now_ns else 0)
    if self.run_request is not None and len(self.targets) > 2 and now_ns - heard_ns > LINK_NS:
      self.targets = [self.targets[0], 0.]  # finish this step, hold it, come back
      self._log("link_lost", CS, target=self.targets[0])
    out = self._run(dt, CS, now_ns)
    if self.running:
      self._publish(CS, now_ns)
    return out

  def _aim(self, targets: list[float], now_ns: int, request: int | None) -> None:
    """New steps, for a new run or in the middle of one. Neither the command nor the gain jumps: _run moves them."""
    self.targets, self.link_from_ns, self.run_request = targets, now_ns, request
    self.held_s, self.follow_s, self.torque_max = 0., None, 0.

  def _idle(self, reason: str, lamp_on: bool, angle: float | None, no: str, stop: bool, CS, now_ns: int) -> None:
    self.cancel = self.cancel or stop
    if reason or self.cancel:
      self.ready_ns = 0
    elif not self.ready_ns:
      self.ready_ns = now_ns
    waiting = reason or ("ended" if self.cancel else "not_ready_yet" if now_ns - self.ready_ns < READY_S * 1e9 else "")
    wheel = CS.out.steeringAngleDeg
    if angle is not None:
      no = waiting or ("wheel_too_far" if abs(wheel) > CAP_DEG else "accepted")
      if no == "accepted":
        self._start(steps_to(angle, wheel), CS, now_ns, self.request_ns, target=angle)
      else:
        self._log("refused", CS, reason=no)
    elif lamp_on and not self.cancel:
      if waiting or abs(wheel) > START_DEG:
        self._log("refused", CS, reason=waiting or "not_centered")
        self.cancel = True
      else:
        self._start(steps_to(CAP_DEG if CS.out.leftBlinker else -CAP_DEG, 0.), CS, now_ns, None, side="left" if CS.out.leftBlinker else "right")
    self._publish(CS, now_ns, waiting=waiting, **({"answer": (self.seen[0], no)} if no else {}), **({"held": [], "end": ""} if self.running else {}))

  def _start(self, targets: list[float], CS, now_ns: int, request: int | None, **kw) -> None:
    self._aim(targets, now_ns, request)
    self.command, self.gain, self.start_ns, self.stuck_s = CS.out.steeringAngleDeg, 0, now_ns, 0.
    self._log("start", CS, **kw)

  def _run(self, dt: float, CS, now_ns: int) -> tuple[float, int] | None:
    wheel = CS.out.steeringAngleDeg
    p = self.params
    if self.releasing:  # the command at the wheel, the gain down as when the driver takes over
      self.command = min(max(wheel, -CAP_DEG), CAP_DEG)
      if self.gain <= p.ANGLE_GAIN_MIN:
        self._end(self.releasing, CS, now_ns)
        return None
      self.gain = max(self.gain - p.ANGLE_GAIN_STEP_DOWN, p.ANGLE_GAIN_MIN)
      return self.command, self.gain

    if self.gain < p.ANGLE_GAIN_MAX:  # the wheel is not turned before the gain is up
      self.gain = min(self.gain + p.ANGLE_GAIN_STEP_UP, p.ANGLE_GAIN_MAX) if self.gain else p.ANGLE_GAIN_MIN
      return self.command, self.gain

    target, error = self.targets[0], abs(self.command - wheel)
    self.torque_max = max(self.torque_max, abs(CS.out.steeringTorqueEps))
    self.stuck_s = self.stuck_s + dt if error > WAIT_ERROR_DEG else 0.
    if self.stuck_s > STUCK_S or now_ns - self.start_ns > MAX_RUN_S * 1e9:
      self.releasing = "not_following" if self.stuck_s > STUCK_S else "timeout"
    elif self.command != target:
      if error <= WAIT_ERROR_DEG:
        step = RATE_DEG_S * dt
        self.command = min(max(target, self.command - step), self.command + step)
      if self.command == target:
        self.held_s, self.follow_s = 0., None
        self._log("step", CS, target=target)
    else:
      self.held_s += dt
      if self.follow_s is None and error <= 1.:
        self.follow_s = round(self.held_s, 2)
      if self.held_s >= (HOLD_S if target else CENTER_HOLD_S):
        held = self._log("held", CS, target=target, request=self.run_request, follow_s=self.follow_s, mdps_torque_max=round(self.torque_max, 1))
        self._publish(CS, now_ns, held=[*self.status["held"], held])
        self.torque_max = 0.
        if error > REACHED_DEG:
          self.releasing = "not_following"
        elif len(self.targets) == 1:
          self.releasing = "done"
        else:
          self.targets = self.targets[1:]
          self.held_s = 0.
    return self.command, self.gain
