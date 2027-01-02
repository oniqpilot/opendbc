"""Smooth stop for Hyundai CAN FD openpilot longitudinal (oniq): no StopReq and a light, tapering brake until the car rests.

Stock v1.0 enters LongCtrlState.stopping when the plan says stop below 0.3 m/s. The car controller then raises StopReq
and longcontrol ramps the request from about -0.2 toward stopAccel (-2.0 m/s^2) at 1 m/s^3, so the car comes to rest
0.7-1.1 s later with braking still rising. On the Ioniq 9 (12-18 / 12-19 drives, 15 openpilot stops) every one of those
stops ends with an IMU jerk of 5.8-9.0 m/s^3 at standstill and a residual (end minus post-stop decel) of 0.43-0.62 m/s^2.
The older Carrot path, StopReq with aReq 0 handed to the ESC, measured the same (12-12: 5.3-9.9, 0.42-0.68), so StopReq
raised while the car still rolls is the common factor, not the request value alone.

SmoothStop instead, for a stop episode that starts slowly (at most ENTRY_SPEED, with a light request):
- glide: StopReq stays 0 and the car is asked to decelerate by a(v) = -(END_DECEL + gain * v'), v' the speed
  RESPONSE_DELAY ahead, gain fixed at entry so the first target is the deceleration already being asked for. Braking
  moves at most APPLY_JERK up and RELEASE_JERK down per second and is never positive. The car rests on about END_DECEL,
  as the driver does.
- the request is that deceleration minus what the car adds on its own: below 1.5 m/s with StopReq 0 the Ioniq 9 slows
  about 0.12 m/s^2 less than asked (12-18 / 12-19, 15 stops: 0.07-0.22, creep). The shaper measures it (aEgo against
  the request sent OFFSET_DELAY earlier) on the frames before the stop at 0.2-1.5 m/s and keeps measuring during the
  glide down to SETTLE_SPEED, so a creep that grows as the car slows is followed (an integral on the deceleration
  error, time constant OFFSET_TAU, bounded to [0, OFFSET_MAX]).
- hand-over: when the speed (max of vEgo and vEgoRaw) is at STOP_SPEED, or SETTLE_TIME after it first fell to
  SETTLE_SPEED or the standstill flag (one-way timer), StopReq goes to 1. The request stays at the glide value for
  HOLD_DELAY (the wheels report the last centimetres late) and then firms up toward the stock request at HOLD_JERK
  (stock's own stopping rate): the firm hold comes after the stop, as the driver's (0.9-1.7 s after rest, 12-13).
- uphill hand-over: use the existing stopping ramp to build up to a grade-based request during the glide, assert StopReq
  earlier (up to SETTLE_SPEED) and keep that request during HOLD_DELAY before firming to the full stock request. It is
  graded: nothing extra at UPHILL_PITCH_MIN, all of it from UPHILL_PITCH_FULL. The full request on every slope from 3 %
  stopped the car with 4.7-7.8 m/s^3 at 3-5 % (12-24 / 12-25, 14 stops; 1.6 on level road), where the level-road
  hand-over had not rolled back by more than 2 cm (8 stops up to 5.0 %; 4-20 cm at 5.6-8.1 %).
- fallback: any rail raises StopReq at once. If the car is not slowing, the request ramps from the glide value toward
  stock at HOLD_JERK. All other rails pass the stock request through immediately. FCW, the switch, bad input and a
  jump in the stock request also cancel a running fallback ramp. A stop that does not meet the entry conditions
  (the current and the last request both light) is stock from start to end.
- late: a stop whose bit only comes at SETTLE_SPEED or less. Without openpilot's word it is stock: the request grows by 0.6-0.8 m/s^2
  while the car still crawls, and the wheels lock under it (1.0.35-1.0.41: 33 such light stops, each the end of a close-up, 23 of them
  over 3.2 m/s^3). With it StopReq stays as stock gives it and no brake is let go. Only the request grows at APPLY_JERK instead of stock's
  1 m/s^3. That only with at least LATE_MIN_DECEL of brake already there (a request that starts from nothing has no brake to keep), and
  once for each stop: openpilot must have driven the car for LATE_DRIVEN since it took over and since the last one. The body follows the
  request 0.28 s later and StopReq added no braking in those 33 stops, so from 0.10 m/s the car rests 0.4-0.95 s after the bit, under
  0.19-0.28 instead of 0.31-0.42 m/s^2. After LATE_TIME, LATE_DISTANCE or a rise of the speed the request grows at HOLD_JERK up to the
  stock one, without a step: at most 0.05 m more way than stock, also on 3 % of slope.
  `late_added` is the way this costs against stock: the speed stock would have taken off by now, no more than the wheels read. So it is an
  upper limit only while they read at least the true speed, as they do when the car comes to rest. With the way until the brakes would
  answer it may not pass LATE_ADDED: the stock request goes out at once. The wheels read 0.02-0.05 m/s for up to 3 s after the car rests, so
  it reaches 0.08-0.10 m in every stop; a lower limit would end them all with a step. Wheels below LATE_SILENT say nothing (so they do up to
  about 0.3 m/s as the car sets off), and then the stock request goes out at once too. Wheels that stay at a low value while the car rolls
  faster leave only the time and the growing brake: within LATE_ADDED up to 1.6 % downhill, so a stop that reads below LATE_PITCH_MIN is stock.
  `late_plan` is openpilot's word, anew for every frame: what its plan asks for now (the request is never weaker than that), or None when
  anything is in doubt (openpilot oniq/long/late_stop.py). None, an unknown slope and silent wheels give the stock request in that frame, step and all.
  `late_hurry` is the one doubt that does not: only the picture got old. The request then grows at HOLD_JERK from where it is.
  A stop that begins at LATE_PITCH or more is stock too. Each eased stop leaves a record (`eased_stop`) for openpilot's log.

Distance bound: the glide may roll at most MAX_DISTANCE from its entry (integrated speed), else it falls back. Stock
rolls 0.12-0.25 m from the same point (15 stops), so the car stops at most about 0.5 m closer to a lead or a line than
today (predicted on the recorded stops: median 0.1 m, at most 0.23 m).
The car layer has no radar distance (controlsd and card do not pass radarState), hence a structural cap.

Off (`enabled` False) returns the inputs unchanged on every frame. The response of the ESC to a small request down to
rest, and to a StopReq raised at STOP_SPEED (about 0.4 s before rest, unmodelled), is predicted from the logs and must be confirmed on the car.
"""
import math
from dataclasses import dataclass
from enum import StrEnum

from opendbc.car import ACCELERATION_DUE_TO_GRAVITY

DT = 0.02  # SCC_CONTROL is sent at 50 Hz; update() runs once per sent frame

ENTRY_SPEED = 0.5  # m/s; a stop that starts faster (model shouldStop at speed) keeps stock behaviour throughout
ENTRY_MAX_DECEL = 0.6  # m/s^2; a stop that starts with more braking than this keeps stock (stock entries: 0.2-0.4)
END_DECEL = 0.10  # m/s^2 requested at rest; the driver's gentle stops end at 0.07-0.22, stock at 0.3-0.5 rising
GAIN_MIN = 0.3  # 1/s
GAIN_MAX = 1.5  # 1/s; entry at 0.3 m/s with 0.55 m/s^2 => (0.55 - 0.10) / 0.3
APPLY_JERK = 0.3  # m/s^3; most braking added per second during the glide
RELEASE_JERK = 1.0  # m/s^3; most braking released per second during the glide (felt lurches are 5-10 m/s^3)
RESPONSE_DELAY = 0.3  # s; aEgo follows aReq about this late at low speed (12-12: median 0.30; 12-18/19 fit: 0.28 + tau 0.15)
OFFSET_DELAY = 0.28  # s; the request aEgo answers to (12-18/19 fit)
OFFSET_V_MIN, OFFSET_V_MAX = 0.2, 1.5  # m/s; where the offset is measured before the stop (StopReq 0)
OFFSET_TAU = 1.0  # s; low-pass of the measured offset
OFFSET_DEFAULT = 0.10  # m/s^2 until measured (fit median 0.12)
OFFSET_MAX = 0.25  # m/s^2; the measured offset is clipped to [0, OFFSET_MAX]
SETTLE_SPEED = 0.10  # m/s; below this (or on the standstill flag) the settle timer runs
SETTLE_TIME = 1.0  # s, one-way; the car rests 0.2-0.8 s after 0.10 m/s in gentle stops
STOP_SPEED = 0.05  # m/s; hand over at once
HOLD_DELAY = 0.5  # s after the hand-over with the glide request kept, then it firms up
HOLD_JERK = 1.0  # m/s^3; then the request firms up toward stock at stock's stopping rate
UPHILL_PITCH_MIN = math.atan(0.03)  # 3% grade, positive pitch is uphill
UPHILL_PITCH_FULL = math.atan(0.06)  # 6% grade and more: the whole grade-based request
UPHILL_PITCH_MAX = math.radians(20.0)  # reject implausible pose for this low-speed hand-off
UPHILL_MAX_DECEL = 0.9  # m/s^2; cap the request added during the glide
MAX_TIME = 3.0  # s of glide before the settle window, else fallback (predicted glides: 1.2-2.2 s)
MAX_DISTANCE = 0.60  # m rolled during the glide, else fallback (predicted glides on 39 stops: 0.09-0.45 m)
STALL_SPEED = 0.10  # m/s (= SETTLE_SPEED: a crawl just above the settle band is caught)
STALL_DECEL = 0.03  # m/s^2; above STALL_SPEED with aEgo weaker than -STALL_DECEL for STALL_TIME => fallback
STALL_TIME = 0.5  # s
SPEED_RISE = 0.10  # m/s above the lowest glide speed => fallback
LATE_MAX_DECEL = 0.25  # m/s^2; a late stop with a firmer request stays stock (the 33 asked for 0.04-0.16)
LATE_MIN_DECEL = 0.035  # m/s^2; and with a lighter one: the lightest of the 33 was 0.04 on the wire, which carries hundredths
LATE_DRIVEN = 0.5  # m over SETTLE_SPEED under openpilot without a stop request, before the first and between two. A close-up is longer
LATE_SILENT = 0.01  # m/s, vEgoRaw; the 33 read more than this for at least 2.66 s after the bit, and the easing is over by then
LATE_TIME = SETTLE_TIME  # s of slow growth; from 0.10 m/s and the weakest recorded request (0.04) the car rests in 0.93 s
LATE_DISTANCE = 0.07  # m rolled by the wheels, which read on after the car rests (the 33: 0.058 m in 1 s, at most 0.068)
LATE_RISE = 0.02  # m/s above the lowest speed since (the 33: never above it): the slope pushes
LATE_ADDED = 0.10  # m more than stock, by late_added and what may still come before the brakes answer; then stock at once
LATE_PITCH = math.atan(0.025)  # as read, which is usually 1.75 % high: on true climbs of 1.0-1.8 % 11 light stops did not roll back; over 2 % only 3 stops
LATE_PITCH_MIN = math.atan(0.006)  # as read, by day 1.6-2.2 % high: at most 1.6 % truly downhill, unless one stop reads higher still (seen: 4.15 %)
STOCK_STEP = 0.10  # m/s^2 per frame; stock's stopping ramp moves 0.02 (1 m/s^3), a bigger drop is a new strong request


class Phase(StrEnum):
  idle = "idle"  # not stopping
  glide = "glide"  # StopReq 0, light tapering request
  hold = "hold"  # handed over at rest: StopReq 1, request firming up toward stock
  late = "late"  # StopReq 1 as stock, the growth of its request waits
  stock = "stock"  # this episode is stock (entry not met, or a rail fell back)


@dataclass
class EasedStop:
  """One eased late stop. Brakes as requests, m/s^2, negative."""
  speed: float  # m/s as it began, by the wheels
  brake: float  # last sent before it
  end: str = ""  # why it ended
  end_speed: float = 0.0
  end_brake: float = 0.0  # last eased request
  stock: float = 0.0  # what stock asked for then
  time: float = 0.0  # s eased
  way: float = 0.0  # m by the wheels
  added: float = 0.0  # m more than stock, at most if the wheels do not read too low
  hurry: str = ""  # why its request began to grow at stock's rate (picture, time, way, rise), and after how many s
  hurry_at: float = 0.0


def preview_speed(speed: float, decel: float) -> float:
  return max(0.0, speed - decel * RESPONSE_DELAY)


def glide_gain(speed: float, decel: float) -> float:
  """Slope of the glide target so that the first target is about the deceleration already being sent."""
  excess = decel - END_DECEL
  if excess <= 0.0:
    return GAIN_MIN
  return min(GAIN_MAX, max(GAIN_MIN, excess / max(preview_speed(speed, decel), 0.05)))


def glide_target(speed: float, gain: float) -> float:
  """The deceleration the car should have (negative), not yet the request."""
  v = max(speed, 0.0)
  return -(END_DECEL + gain * preview_speed(v, END_DECEL + gain * v))


class SmoothStop:
  def __init__(self, enabled: bool = True):
    self.enabled = enabled
    self.late_plan: float | None = None  # openpilot sets it before every frame: its plan's request if a late stop may be eased now
    self.late_hurry = False  # as late_plan: the newest picture is too old, and nothing else is in doubt
    self.eased_stop: EasedStop | None = None  # the last eased late stop once it is over; whoever logs it takes it away
    self.late_now: EasedStop | None = None  # the one that runs
    self.driven = 0.0  # m openpilot drove the car since it took over and since the last eased late stop
    self.sent: list[float] = []  # requests sent, oldest first, OFFSET_DELAY long
    self.offset_est: float | None = None  # aEgo minus the request it answers to, low-passed
    self.reset()

  def observe(self, active: bool, stopping: bool, accel_last: float, speed: float, a_ego: float):
    """Every frame: what the car adds to the request at low speed with StopReq 0 (before the stop, and during the glide
    above SETTLE_SPEED). Cleared when inactive."""
    if not active or not all(math.isfinite(x) for x in (accel_last, speed, a_ego)):
      self.sent, self.offset_est = [], None
      return
    self.sent.append(accel_last)
    n = int(round(OFFSET_DELAY / DT))
    if len(self.sent) <= n:
      return
    answered = self.sent.pop(0)
    gliding = stopping and self.phase == Phase.glide and speed > SETTLE_SPEED and self.settle_time == 0.0
    if (not stopping and OFFSET_V_MIN <= speed <= OFFSET_V_MAX) or (gliding and speed <= OFFSET_V_MAX):
      sample = a_ego - answered
      alpha = DT / (OFFSET_TAU + DT)
      self.offset_est = sample if self.offset_est is None else self.offset_est + alpha * (sample - self.offset_est)

  def output(self, accel: float) -> float:
    """The shaped request on the last SCC_CONTROL frame, or the given stock request."""
    if self.fallback_ramp is not None:
      return self.fallback_ramp
    return self.value if self.phase in (Phase.glide, Phase.hold, Phase.late) else accel

  def offset(self) -> float:
    return OFFSET_DEFAULT if self.offset_est is None else min(OFFSET_MAX, max(0.0, self.offset_est))

  def reset(self):
    self.phase = Phase.idle
    self.reason = "inactive"
    self.gain = 0.0
    self.value = 0.0  # request sent last frame by this shaper (glide or hold)
    self.level = 0.0  # the level-road part of that request, before the uphill share
    self.glide_time = 0.0
    self.settle_time = 0.0
    self.stall_time = 0.0
    self.distance = 0.0
    self.min_speed = 0.0
    self.hold_time = 0.0
    self.hurry = False  # a late stop takes too long, too far, speeds up or is no longer watched: on to the stock request
    self.late_gained = 0.0  # m/s stock would have taken off more by now
    self.late_added = 0.0  # m
    self.uphill_request = 0.0
    self.uphill_weight = 0.0  # share of uphill_request in use, 0 to 1; only grows within a stop
    self.glide_offset = 0.0  # the offset in use (followed during the glide, then kept)
    self.stock_last = 0.0  # stock's request last frame
    self.fallback_ramp: float | None = None

  def _fallback(self, reason: str):
    self.phase = Phase.stock
    self.reason = f"fallback_{reason}"
    self._end_late(reason)

  def _end_late(self, reason: str):
    if self.late_now is not None:
      self.late_now.end = reason
      self.eased_stop, self.late_now = self.late_now, None

  def _enter(self, speed: float, standstill: bool, accel: float, accel_last: float, fcw: bool, ease: bool):
    decel = -accel_last
    late = speed <= SETTLE_SPEED or standstill
    if not self.enabled:
      reason = "off"
    elif speed > ENTRY_SPEED:
      reason = "entry_speed"
    elif late and not (ease and self.driven >= LATE_DRIVEN and decel >= LATE_MIN_DECEL and speed <= SETTLE_SPEED):
      reason = "already_stopped"
    elif accel_last > 0.0:
      reason = "positive_request"
    elif max(decel, -accel) > (LATE_MAX_DECEL if late else ENTRY_MAX_DECEL):  # this frame's stock request too: a strong one goes out as it is
      reason = "strong_request"
    elif fcw:
      reason = "fcw"
    else:
      reason = None
    if reason is not None:
      self.phase, self.reason = Phase.stock, f"blocked_{reason}"
      return
    if late:
      self.phase, self.reason, self.driven = Phase.late, "late", 0.0
      self.value, self.min_speed = accel_last, speed
      self.late_now = EasedStop(speed, accel_last)
      return
    self.phase, self.reason = Phase.glide, "glide"
    self.glide_offset = self.offset()
    self.gain = glide_gain(speed, decel - self.glide_offset)  # from the deceleration the car is having
    self.value = self.level = accel_last  # the ramp starts from what the car last received
    self.min_speed = speed

  def update(self, active: bool, stopping: bool, accel: float, accel_last: float, v_ego: float, v_ego_raw: float,
             a_ego: float, standstill: bool, fcw: bool, *, pitch: float = 0.0, slope_known: bool = False) -> tuple[bool, float]:
    """One SCC_CONTROL frame. Returns (StopReq, request).
    active: openpilot long is sending a live request this frame (engaged, no brake, no gas override).
    stopping, accel: what stock would send. accel_last: the request sent on the previous frame.
    pitch: calibrated vehicle pitch in radians, positive uphill. Zero when unavailable, and slope_known says so."""
    finite = all(math.isfinite(x) for x in (v_ego, v_ego_raw, a_ego, accel, accel_last))  # each one, before max()
    speed = max(v_ego, v_ego_raw) if finite else math.nan
    self.observe(active and self.enabled, stopping, accel_last, speed, a_ego)
    if not active:
      self.driven = 0.0
    elif not stopping and speed > SETTLE_SPEED:
      self.driven += speed * DT
    if not active or not stopping:
      self._end_late("released" if active else "inactive")
      self.reset()
      return stopping, accel
    stock_jump = accel < self.stock_last - STOCK_STEP
    self.stock_last = accel
    doubt = "doubt" if self.late_plan is None or not math.isfinite(self.late_plan) else \
            "slope_unknown" if not (slope_known and math.isfinite(pitch)) else "wheels_silent" if not v_ego_raw >= LATE_SILENT else ""
    if self.phase in (Phase.glide, Phase.hold, Phase.late):  # every frame of the glide, the hold and the late stop
      if not finite:
        self._fallback("bad_input")
      elif not self.enabled:
        self._fallback("off")
      elif fcw:
        self._fallback("fcw")
      elif stock_jump:
        self._fallback("stock_jump")
    elif self.phase == Phase.idle:
      if not finite:
        self.phase, self.reason = Phase.stock, "blocked_bad_input"
      else:
        self._enter(speed, standstill, accel, accel_last, fcw, not doubt and LATE_PITCH_MIN <= pitch < LATE_PITCH)  # the way is 0.1 m: the slope stays

    if self.phase == Phase.late:
      self._late(speed, accel, doubt)
    if self.phase == Phase.late:
      return stopping, self.value
    if self.phase == Phase.glide:
      if UPHILL_PITCH_MIN <= pitch <= UPHILL_PITCH_MAX:
        # Retain the last uphill target for this stop if pitch drops out during the hand-off.
        self.uphill_request = -min(UPHILL_MAX_DECEL, END_DECEL + ACCELERATION_DUE_TO_GRAVITY * math.sin(pitch))
        # Latched at its largest, so a pitch reading that flickers cannot take braking away again.
        weight = (pitch - UPHILL_PITCH_MIN) / (UPHILL_PITCH_FULL - UPHILL_PITCH_MIN)
        self.uphill_weight = max(self.uphill_weight, min(1.0, weight))
      self._glide(speed, a_ego, standstill)
    if self.phase == Phase.glide:
      self.glide_offset = self.offset()  # followed during the glide (observe); latched once the settle window opens
      raw = glide_target(speed, self.gain) - self.glide_offset
      released = self.value + RELEASE_JERK * DT  # the least braking this frame may send after the last one
      self.level = self.value = min(0.0, max(self.level - APPLY_JERK * DT, min(raw, self.level + RELEASE_JERK * DT)))
      if self.uphill_request:
        # Rate-limit from the last value actually sent, including the first shaped frame.
        # The pitch may fall in one frame: the uphill share is let go no faster than the glide itself.
        self.value = min(self.level, released, max(accel, self._uphill_target(), accel_last - HOLD_JERK * DT))
        if self.uphill_weight >= 1.0:
          self.level = self.value  # the whole request: the ramp goes on from what was sent
      return False, self.value
    if self.phase == Phase.hold:
      self.hold_time += DT
      if self.hold_time > HOLD_DELAY:
        self.value = max(accel, self.value - HOLD_JERK * DT)
      elif self.uphill_request:
        self.value = min(self.value, max(accel, self._uphill_target(), self.value - HOLD_JERK * DT))
      return True, self.value
    if self.fallback_ramp is not None:
      if self.enabled and finite and not fcw and not stock_jump:
        request = max(accel, self.fallback_ramp - HOLD_JERK * DT)
        self.fallback_ramp = request if request != accel else None
        return True, request
      self.fallback_ramp = None
    return True, accel

  def _late(self, speed: float, accel: float, doubt: str):
    if doubt:
      self._fallback(doubt)
      return
    self.hold_time += DT
    self.distance += speed * DT
    self.min_speed = min(self.min_speed, speed)
    now = self.late_now
    why = "picture" if self.late_hurry else "time" if self.hold_time > LATE_TIME else "way" if self.distance > LATE_DISTANCE else \
          "rise" if speed > self.min_speed + LATE_RISE else ""
    if why and not self.hurry:
      self.hurry, now.hurry, now.hurry_at = True, why, self.hold_time
    grown = self.value - (HOLD_JERK if self.hurry else APPLY_JERK) * DT
    self.value = max(accel, min(grown, self.late_plan))
    self.late_gained += (self.value - accel) * DT
    self.late_added += min(self.late_gained, max(speed, 0.0)) * DT
    if self.late_added + speed * RESPONSE_DELAY > LATE_ADDED:
      self._fallback("added_way")
      return
    now.time, now.way, now.added, now.end_speed, now.end_brake, now.stock = self.hold_time, self.distance, self.late_added, speed, self.value, accel
    if self.hurry and self.value <= accel:
      self.phase, self.reason = Phase.stock, "late_done"
      self._end_late("done")

  def _uphill_target(self) -> float:
    """The level-road request plus the share of the grade-based one that this slope gets."""
    return self.level + self.uphill_weight * (min(self.level, self.uphill_request) - self.level)

  def _glide(self, speed: float, a_ego: float, standstill: bool):
    self.glide_time += DT
    self.distance += speed * DT
    self.min_speed = min(self.min_speed, speed)
    stalled = speed > STALL_SPEED and a_ego > -STALL_DECEL
    self.stall_time = self.stall_time + DT if stalled else 0.0
    if speed > self.min_speed + SPEED_RISE:
      self._fallback("speed_rising")
    elif self.stall_time >= STALL_TIME:
      self._fallback("not_slowing")
      self.fallback_ramp = self.value
    elif self.distance > MAX_DISTANCE:
      self._fallback("distance")
    elif self.settle_time == 0.0 and self.glide_time > MAX_TIME:
      self._fallback("timeout")
    if self.phase != Phase.glide:
      return
    if self.settle_time > 0.0 or standstill or speed <= SETTLE_SPEED:
      self.settle_time += DT  # one-way: a creep back above the band does not extend it
    handoff_speed = STOP_SPEED + self.uphill_weight * (SETTLE_SPEED - STOP_SPEED)
    if speed <= handoff_speed or self.settle_time >= SETTLE_TIME:
      self.phase, self.reason = Phase.hold, "handoff"
