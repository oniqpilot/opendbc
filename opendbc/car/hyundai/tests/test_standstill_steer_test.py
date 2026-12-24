"""Standstill steering test: every reason to stop, the turning speed and the steps, on the wire and through the panda's safety code.
The brake release against openpilot's real state machine is in openpilot: oniq/tests/test_standstill_steer.py."""
import random
import unittest
from unittest.mock import patch

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import standstill_steer_test as sst
from opendbc.car.hyundai.standstill_steer_test import CAP_DEG, HOLD_S, MOVED_ERROR_DEG, RATE_DEG_S, StandstillSteerTest, mdps_state
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import DT
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import LFA_ALT, Loop, lfa_alt_fields, only
from opendbc.car.hyundai.values import Buttons


class Rig(Loop):
  def __init__(self, armed=True):
    super().__init__(alpha_long=True)
    self.bench.t += 10_000_000_000  # a request sent before the first frame has a time too
    self.set_speed(0.)
    self.wheel(0.)
    self.enabled = False
    self.sent: list[dict] = []
    self.test: StandstillSteerTest = self.CI.CC.standstill_steer
    self.test.requested = armed
    self.lag = 0  # frames the wheel is behind the command
    self.stuck = False
    self.follow_angle = False
    self.queue: list[float] = []
    self.linked = True  # the sender is there
    self.logged: list[str] = []  # the test's own lines; the CAN parser warns on the first frame, with or without the test

  def wheel(self, deg):
    self.bench.values["MDPS"]["MDPS_EstStrAnglVal"] = deg

  def log(self, line):
    if line.startswith("standstill_steer_test "):
      self.logged.append(line)

  def frame(self, n=1, dt=DT, all_allowed=True, **kw):
    for _ in range(n):
      if self.linked:
        self.test.link = (self.test.run_request or 0, self.bench.t)
      with patch.object(sst.carlog, "warning", self.log):
        sends = self.step(enabled=self.enabled, dt=dt, **kw)
      self.enabled = self.enabled and self.test.available(self.cs, self.enabled)
      if not self.enabled:
        self.test.available(self.cs, False)
      *_, dat, allowed = only(sends, LFA_ALT)
      assert allowed or not all_allowed
      f = lfa_alt_fields(dat)
      self.sent.append(f)
      self.queue.append(f["angle"] / 10 if f["lvl2"] == 2 else self.measured())
      if len(self.queue) > self.lag:
        angle = self.queue.pop(0)
        if not self.stuck and f["lvl2"] == 2:
          self.wheel(angle)
    return self

  def start(self, left=True):
    self.bench.values["TCS"]["DriverBraking"] = 1
    self.frame(20)
    for button in (Buttons.SET_DECEL, Buttons.NONE):
      self.bench.values["CRUISE_BUTTONS"]["CRUISE_BUTTONS"] = button
      self.frame(3)
    assert self.lib.get_controls_allowed()
    self.enabled = True
    self.frame(110)
    self.bench.values["BLINKERS"]["LEFT_LAMP_ALT" if left else "RIGHT_LAMP_ALT"] = 1
    return self

  def assert_ended(self, reason):
    assert not self.test.running and f'"reason": "{reason}"' in self.logged[-1], (reason, self.logged[-1:])
    assert (self.sent[-1]["lvl2"], self.sent[-1]["gain"]) == (1, 0)


def tcs(**kw):
  return lambda r: r.bench.values["TCS"].update(kw)


# what must let go of the wheel on the very frame that shows it
STOPS = {
  "brake_released": tcs(DriverBraking=0),
  "moving": lambda r: r.set_speed(0.2),
  "gas": lambda r: r.bench.values["ACCELERATOR"].update(ACCELERATOR_PEDAL=20),
  "gear": lambda r: r.bench.values["ACCELERATOR"].update(GEAR=0),
  "door": lambda r: r.bench.values["DOORS_SEATBELTS"].update(DRIVER_DOOR=1),
  "belt": lambda r: r.bench.values["DOORS_SEATBELTS"].update(DRIVER_SEATBELT=0),
  "driver": lambda r: r.bench.values["MDPS"].update(MDPS_StrTqSnsrVal=600),
  "disengaged": lambda r: setattr(r, "enabled", False),
  "setting_off": lambda r: setattr(r.test, "requested", False),
  "wheel_moved": lambda r: r.wheel(r.measured() + MOVED_ERROR_DEG + 3),
}
FAULTS = ("MDPS_WrngLmpSta", "MDPS_LkaFailSta", "MDPS_ADAS_AciFltSig", "MDPS_ADAS_AciFltSig_Lv2")


def check_speed(angles):
  """The turning speed on the wire (0.1 deg steps), over every 0.1 s and from one frame to the next"""
  for frames in (1, 10):
    assert max(abs(b - a) for a, b in zip(angles, angles[frames:], strict=False)) <= RATE_DEG_S * frames * 0.01 + 0.11


class TestWithTheSteeringHelpers(unittest.TestCase):
  """The test together with steady_hand.py and the notices of steer_watch.py: neither changes it, nor speaks during it."""

  def run_test(self, steady, torque=lambda i: 0., change=None, frames=900):
    r = Rig()
    r.CI.CC.steady_hand.enabled = steady
    r.start()
    alerts = 0
    for i in range(frames):
      r.bench.values["MDPS"]["MDPS_StrTqSnsrVal"] = torque(i)
      if change is not None and i == 700:
        assert r.test.running and abs(r.measured()) > 40  # far from openpilot's request, 0: a let-go there would be told on the road
        change(r)
      r.frame(1, all_allowed=False)
      alerts += r.CI.CC.steer_watch.alert
    return r, alerts

  def test_the_same_run_and_no_notice(self):
    for name, change in (("to the end", None), *STOPS.items()):
      with self.subTest(name=name):
        (a, quiet_a), (b, quiet_b) = (self.run_test(steady, change=change, frames=4500 if change is None else 900) for steady in (False, True))
        assert a.sent == b.sent and a.logged == b.logged
        assert (quiet_a, quiet_b) == (0, 0)
        assert not a.test.running

  def test_shaking_ends_it_as_before(self):
    # both ways past the threshold: steeringPressed, which the test goes by, takes it for a driver. The steady hand does not
    def torque(i):
      return 0. if i < 500 else 400. if i // 4 % 2 else -400.
    (a, _), (b, alerts) = (self.run_test(steady, torque, frames=700) for steady in (False, True))
    assert a.sent == b.sent and alerts == 0
    a.assert_ended("driver")
    b.assert_ended("driver")

  def test_both_work_on_the_road_after_it(self):
    for steady in (False, True):
      with self.subTest(steady=steady):
        r, _ = self.run_test(steady, change=STOPS["setting_off"], frames=900)
        r.enabled = False
        r.bench.values["BLINKERS"].update(LEFT_LAMP_ALT=0)
        r.bench.values["TCS"]["DriverBraking"] = 0
        r.wheel(0.)
        r.frame(200, all_allowed=False)
        assert not r.test.armed
        r.set_speed(8.)
        r.frame(20)
        r.engage()
        r.enabled = r.follow_angle = True
        r.frame(150, lat_active=True)
        assert (r.sent[-1]["lvl2"], r.sent[-1]["gain"]) == (2, 250)
        for i in range(60):
          r.bench.values["MDPS"]["MDPS_StrTqSnsrVal"] = 400. if i // 5 % 2 else -400.  # 10 Hz, about the wheel's own
          r.frame(1, lat_active=True)
        least = min(f["gain"] for f in r.sent[-60:])
        assert least == 250 if steady else least < 250


class TestStops(unittest.TestCase):
  def check(self, reason, change, frames):
    r = Rig().start().frame(frames)
    assert r.test.running and r.sent[-1]["lvl2"] == 2
    change(r)
    r.frame(1, all_allowed=False)
    r.assert_ended(reason)
    n = len(r.sent)
    r.frame(300, all_allowed=False)
    assert all(f["lvl2"] == 1 for f in r.sent[n:])  # and it stays let go

  def every_stop(self, frames):
    for reason, change in STOPS.items():
      with self.subTest(reason=reason):
        self.check(reason, change, frames)

  def test_every_stop_while_the_gain_comes_up(self):
    self.every_stop(30)

  def test_every_stop_while_turning(self):
    self.every_stop(120)

  def test_every_stop_on_a_hold(self):
    self.every_stop(400)

  def test_mdps_faults(self):
    for signal in FAULTS:
      with self.subTest(signal=signal):
        self.check("mdps_fault", lambda r, s=signal: r.bench.values["MDPS"].update({s: 1}), 200)

  def test_light_driver_torque(self):
    r = Rig().start().frame(200)
    r.bench.values["MDPS"]["MDPS_StrTqSnsrVal"] = -300  # over the threshold for 5 frames, as steeringPressed
    r.frame(6)
    r.assert_ended("driver")

  def test_invalid_can(self):
    r = Rig().start().frame(200)
    del r.bench.values["DOORS_SEATBELTS"]
    r.frame(100, all_allowed=False)
    r.assert_ended("can")

  def test_late_controller(self):
    r = Rig().start().frame(200).frame(1, dt=60_000_000, all_allowed=False)
    r.assert_ended("late")

  def test_panda_refusal(self):
    r = Rig().start().frame(200)
    r.lib.set_controls_allowed(False)
    r.frame(2, all_allowed=False)
    r.assert_ended("panda_refused")

  def test_mdps_never_active(self):
    r = Rig().start()
    real = r.step

    def inactive(**kw):
      out = real(**kw)
      r.bench.values["MDPS"]["MDPS_ADASAciActvSta_Lv2"] = 1
      return out
    r.step = inactive
    r.frame(60)
    r.assert_ended("mdps_not_active")
    assert {f["angle"] for f in r.sent} == {0}  # given up before the command moved

  def test_normal_steering_asked_for(self):
    r = Rig().start().frame(200).frame(1, lat_active=True, angle=-170.)
    r.assert_ended("lateral_active")


class TestStart(unittest.TestCase):
  def refused(self, reason, change):
    r = Rig()
    change(r)
    r.start().frame(2)
    assert not r.test.running and f'"reason": "{reason}"' in r.logged[-1], (reason, r.logged)
    assert all(f["lvl2"] == 1 for f in r.sent)
    assert not r.enabled  # refused: disengaged, so releasing the brake does nothing either

  def test_refusals(self):
    for reason, change in {"not_centered": lambda r: r.wheel(11.), "door": STOPS["door"], "belt": STOPS["belt"], "gear": STOPS["gear"],
                           "driver": STOPS["driver"],
                           "mdps_fault": lambda r: r.bench.values["MDPS"].update(MDPS_ADAS_AciFltSig_Lv2=4)}.items():
      with self.subTest(reason=reason):
        if reason == "gear":  # openpilot does not stay engaged out of D, so the lamp finds it disengaged
          r = Rig()
          change(r)
          r.start().frame(5)
          assert not r.test.running and all(f["lvl2"] == 1 for f in r.sent)
        else:
          self.refused(reason, change)

  def test_only_a_new_single_lamp(self):
    r = Rig()
    r.bench.values["BLINKERS"].update(LEFT_LAMP_ALT=1)  # already on
    r.start().frame(200)
    assert not r.test.running
    r = Rig().start()
    r.bench.values["BLINKERS"].update(LEFT_LAMP_ALT=1, RIGHT_LAMP_ALT=1)  # hazards
    r.frame(200)
    assert not r.test.running

  def test_off(self):
    r = Rig(armed=False).start().frame(300)
    assert not r.test.running and not r.test.armed and all(f["lvl2"] == 1 for f in r.sent) and not r.logged


class TestTurning(unittest.TestCase):
  def check_steps(self, left, lag):
    r = Rig()
    r.lag = lag
    r.start(left).frame(4200)
    assert '"reason": "done"' in r.logged[-1]
    run = [f for f in r.sent if f["lvl2"] == 2]
    side = 1 if left else -1
    angles = [side * f["angle"] / 10 for f in run]
    assert max(angles) == CAP_DEG and min(angles) >= -1
    check_speed(angles[:-5])  # not the let-go at the end, at the measured angle
    for step in range(25, 176, 25):  # stands still at each step long enough to read
      assert angles.count(step) >= HOLD_S * 100, step
    assert abs(r.measured()) <= 1  # back at the centre before it lets go
    assert run[0]["gain"] == 25 and run[-1]["gain"] == 25 and max(f["gain"] for f in run) == 250

  def test_left(self):
    self.check_steps(True, 0)

  def test_right(self):
    self.check_steps(False, 0)

  def test_left_with_a_late_wheel(self):
    self.check_steps(True, 20)

  def test_right_with_a_late_wheel(self):
    self.check_steps(False, 20)

  def test_speed_whatever_the_frame_time(self):
    rng = random.Random(1)
    r = Rig().start().frame(80)
    last, angle = r.bench.t, r.test.command
    for _ in range(300):
      r.frame(1, dt=rng.choice((2, 5, 10, 20, 35, 49)) * 1_000_000, all_allowed=False)
      if not r.test.running or r.test.releasing:
        break
      assert abs(r.test.command - angle) <= RATE_DEG_S * (r.bench.t - last) * 1e-9 + 1e-6
      last, angle = r.bench.t, r.test.command
    assert r.test.running

  def test_stuck_wheel(self):
    # a wheel that does not turn: the command waits a few degrees ahead, then the wheel is handed back softly
    r = Rig()
    r.stuck = True
    r.start().frame(500)
    assert '"reason": "not_following"' in r.logged[-1]
    run = [f for f in r.sent if f["lvl2"] == 2]
    assert max(f["angle"] for f in run) <= 63
    gains = [f["gain"] for f in run]
    assert gains[-1] == 25 and all(a - b <= 20 for a, b in zip(gains, gains[1:], strict=False))
    assert run[-1]["angle"] == 0  # no pull while it lets go

  def test_wheel_that_stops_short(self):
    r = Rig()
    r.start().frame(1000)
    r.stuck = True  # at about 58 deg: follows no further
    r.frame(300)
    assert '"reason": "not_following"' in r.logged[-1]

  def test_ninety_seconds(self):
    # a wheel that follows in jerks, each just in time: nothing else ends this run
    r = Rig()
    r.stuck = True
    r.start()
    behind = 0
    r.frame()
    assert r.test.running
    for _ in range(8990):
      r.frame()
      behind = behind + 1 if r.test.command != r.measured() else 0
      if behind >= 140:
        r.wheel(r.sent[-1]["angle"] / 10)
        behind = 0
    assert r.test.running and r.enabled and abs(r.measured()) > 5  # on its way, not at its end
    r.frame(40)
    assert '"reason": "timeout"' in r.logged[-1] and not r.test.running and not r.enabled
    assert (r.sent[-1]["lvl2"], r.sent[-1]["gain"]) == (1, 0)

  def test_displays_say_not_steering(self):
    r = Rig().start().frame(200)
    assert r.test.running and not r.CI.CC.lat_active_sent


class TestRequests(unittest.TestCase):
  """An angle asked from outside, as card hands it over: when it was sent and the angle"""
  def ready(self, **kw):
    r = Rig(**kw).start()
    r.bench.values["BLINKERS"].update(LEFT_LAMP_ALT=0, RIGHT_LAMP_ALT=0)
    return r.frame(5)

  def again(self, r):
    """The driver presses SET again: the panda first needs the brake released"""
    r.bench.values["TCS"]["DriverBraking"] = 0
    r.frame(5, all_allowed=False)
    r.start()
    r.bench.values["BLINKERS"].update(LEFT_LAMP_ALT=0, RIGHT_LAMP_ALT=0)
    return r.frame(5)

  def ask(self, r, angle, age_s=0.):
    r.test.request = (r.bench.t - int(age_s * 1e9), angle)
    return r.frame()

  def assert_refused(self, r, why):
    n = len(r.sent)
    assert r.test.status["answer"] == (r.test.request[0], why), r.test.status
    r.frame(500, all_allowed=False)
    assert not r.test.running and all(f["lvl2"] == 1 for f in r.sent[n - 1:])

  def check_run(self, angle, steps):
    r = self.ask(self.ready(), angle).frame(4200)
    assert r.test.status["end"] == "done" and not r.test.running and abs(r.measured()) <= 1
    assert [held["target"] for held in r.test.status["held"]] == [*steps, 0.]
    assert all(abs(held["wheel"] - held["target"]) <= 0.1 and held["follow_s"] <= 0.1 for held in r.test.status["held"])
    angles = [f["angle"] / 10 for f in r.sent if f["lvl2"] == 2]
    assert max(map(abs, angles)) == abs(angle)
    check_speed(angles)
    for step in steps:
      assert HOLD_S * 100 <= angles.count(step) <= HOLD_S * 100 + 5, step

  def test_an_angle_between_steps(self):
    self.check_run(-90., [-25., -50., -75., -90.])

  def test_the_most(self):
    self.check_run(175., [25. * i for i in range(1, 8)])

  def test_over_the_limit(self):
    for angle in (175.1, -528., float("inf"), float("nan")):
      with self.subTest(angle=angle):
        r = self.ask(self.ready(), angle)
        assert r.test.status["answer"][1] == "over_the_limit"
        r.frame(100)
        assert not r.test.running

  def test_old(self):
    self.assert_refused(self.ask(self.ready(), 90., age_s=3.1), "expired")

  def test_from_the_future(self):
    # a clock ahead does not make it live longer: it is looked at once, and does not fire when its time comes
    self.assert_refused(self.ask(self.ready(), 90., age_s=-2.), "expired")

  def test_once(self):
    r = self.ask(self.ready(), 25.).frame(900)
    assert r.test.status["end"] == "done"
    n = len(r.sent)
    self.again(r)
    assert r.enabled and r.test.status["waiting"] == ""
    first = r.test.request
    r.test.request = None  # the file read anew, or an older one put back
    r.frame(5)
    r.test.request = first
    r.frame(200)
    r.test.request = (first[0] - 1, 50.)
    r.frame(200)
    assert not r.test.running and all(f["lvl2"] == 1 for f in r.sent[n:])

  def test_an_earlier_one_put_back(self):
    # still within its 3 s, during the run it was replaced in: only a newer one counts
    r = self.ask(self.ready(), 100.)
    first = r.test.request
    self.ask(r.frame(20), 50.)
    r.test.request = first
    r.frame()
    assert r.test.status["answer"] == (first[0], "expired")
    r.frame(1500)
    assert max(f["angle"] for f in r.sent) == 500

  def test_a_refused_one_is_not_taken_later(self):
    # refused for its future stamp: put back when that time has come, after another request was seen
    r = self.ask(self.ready(), 90., age_s=-2.)
    future = r.test.request
    r.test.request = None
    r.frame(210)
    self.ask(r, 200.)
    r.test.request = future
    self.assert_refused(r.frame(), "expired")

  def test_not_armed(self):
    r = self.ready(armed=False)
    self.assert_refused(self.ask(r, 90.), "not_armed")
    assert not r.test.armed

  def test_does_not_wait_for_the_driver_to_arm(self):
    r = Rig(armed=False)
    r.bench.values["TCS"]["DriverBraking"] = 1
    self.ask(r.frame(20), 90.)
    r.test.requested = True  # armed and engaged within the request's 3 s
    r.start()
    assert r.bench.t - r.test.request[0] < 3e9 and r.test.armed and r.enabled
    r.bench.values["BLINKERS"]["LEFT_LAMP_ALT"] = 0
    self.assert_refused(r, "not_armed")

  def test_conditions(self):
    for why, change in {"disengaged": STOPS["disengaged"], "door": STOPS["door"], "belt": STOPS["belt"], "driver": STOPS["driver"],
                        "mdps_fault": lambda r: r.bench.values["MDPS"].update(MDPS_ADAS_AciFltSig=1),
                        "wheel_too_far": lambda r: r.wheel(176.)}.items():
      with self.subTest(why=why):
        r = self.ready()
        change(r)
        self.assert_refused(self.ask(r, 90.), why)

  def test_every_stop(self):
    for reason, change in STOPS.items():
      with self.subTest(reason=reason):
        r = self.ask(self.ready(), 90.).frame(250)
        assert r.test.running
        change(r)
        r.frame(1, all_allowed=False)
        r.assert_ended(reason)

  def check_new_angle(self, before, angle):
    r = self.ask(self.ready(), 100.).frame(before)
    n, last = len(r.sent), r.sent[-1]["angle"]
    self.ask(r, angle)
    assert r.test.status["answer"][1] == "accepted"
    r.frame(4000)
    assert r.test.status["end"] == "done"
    run = [f for f in r.sent[n:] if f["lvl2"] == 2]
    check_speed([last / 10, *(f["angle"] / 10 for f in run)])
    assert all(f["gain"] == 250 for f in run[:300]) or before < 50
    angles = [f["angle"] / 10 for f in run]
    assert (min(angles) if angle < 0 else max(angles)) == angle
    assert angle in [held["target"] for held in r.test.status["held"]]

  def test_new_angle_while_turning(self):
    self.check_new_angle(120, -60.)

  def test_new_angle_on_a_hold(self):
    self.check_new_angle(400, 130.)

  def test_new_angle_while_the_gain_comes_up(self):
    self.check_new_angle(3, 40.)

  def check_link_lost(self, before, last_step):
    r = self.ask(self.ready(), 175.).frame(before)
    r.linked = False
    n = len(r.sent)
    r.frame(3000)
    assert r.test.status["end"] == "done" and abs(r.measured()) <= 1
    angles = [f["angle"] / 10 for f in r.sent if f["lvl2"] == 2]
    assert max(angles) == last_step and angles.count(last_step) >= HOLD_S * 100
    check_speed(angles)
    assert sum('"event": "link_lost"' in line for line in r.logged) == 1
    assert sum(f["lvl2"] == 2 for f in r.sent[n:]) < 1700  # well short of the way to 175

  def test_link_lost_while_turning(self):
    self.check_link_lost(570, 50.)  # on the way to 50; gone for sure 1.5 s later, on its hold

  def test_link_lost_on_a_hold(self):
    self.check_link_lost(1080, 75.)

  def test_a_sender_never_heard(self):
    r = self.ready()
    r.linked = False
    self.ask(r, 175.)
    r.test.link = (r.test.run_request, r.bench.t + 10**15)  # nor does a stamp from the future count
    r.frame(2000)
    assert r.test.status["end"] == "done" and max(f["angle"] for f in r.sent) == 250

  def test_another_request_s_sender_does_not_count(self):
    r = self.ask(self.ready(), 50.)
    old = r.test.run_request
    self.ask(r.frame(20), 175.)
    r.linked = False
    for _ in range(2000):
      r.test.link = (old, r.bench.t)
      r.frame()
    assert r.test.status["end"] == "done" and max(f["angle"] for f in r.sent) == 250

  def test_link_does_not_matter_to_a_turn_signal(self):
    r = Rig()
    r.linked = False
    r.start().frame(4200)
    assert '"reason": "done"' in r.logged[-1] and max(f["angle"] for f in r.sent) == 1750

  def test_new_angles_do_not_make_a_run_longer(self):
    r = self.ask(self.ready(), 40.)
    start = r.bench.t
    refused = 0
    while r.test.running:
      self.ask(r, 40.).frame(99)
      refused += r.test.status["answer"][1] == "run_too_long"
      assert r.bench.t - start < 60e9
    assert refused and r.test.status["end"] == "done" and abs(r.measured()) <= 1
    self.ask(self.again(r), 175.).frame(3400)
    self.ask(r, -175.)  # at the last moment, from side to side: still comes back
    assert r.test.status["answer"][1] == "accepted"
    r.frame(5500)
    assert r.test.status["end"] == "done" and min(f["angle"] for f in r.sent) == -1750

  def test_centre_from_a_run(self):
    r = self.ask(self.ready(), 100.).frame(700)
    n = len(r.sent)
    self.ask(r, 0.).frame(500)
    assert r.test.status["end"] == "done" and abs(r.measured()) <= 1
    check_speed([f["angle"] / 10 for f in r.sent[n - 1:] if f["lvl2"] == 2])

  def test_stop_wins(self):
    # with a newer angle in the same frame, and again and again after it
    r = self.ask(self.ready(), 100.).frame(700)
    wheel = r.measured()
    r.test.stop = r.bench.t
    for i in range(1, 100):
      self.ask(r, 150. + i / 10)
      assert r.test.status["answer"][1] in ("letting_go", "disengaged", "ended")
    assert r.test.status["end"] == "stopped" and not r.enabled and abs(r.measured() - wheel) <= 0.1
    gains = [f["gain"] for f in r.sent[-100:]]
    assert gains[-1] == 0 and all(a - b <= 25 for a, b in zip(gains, gains[1:], strict=False))
    # the driver presses SET again: the wheel can be brought back from where it was left
    self.ask(self.again(r), 0.).frame(700)
    assert r.test.status["end"] == "done" and abs(r.measured()) <= 1

  def test_stop_before_a_run_disengages(self):
    r = self.ready()
    r.test.stop = r.bench.t
    self.assert_refused(self.ask(r, 90.), "ended")
    assert not r.enabled


class TestMdpsState(unittest.TestCase):
  def test_bits(self):
    pt = Rig().bench.pt
    for signal, value, want in (("MDPS_OutTqVal", 0, (0, False)), ("MDPS_ADASAciActvSta_Lv2", 2, (2, False)), ("MDPS_LkaToiUnblSta", 1, (0, False)),
                                *((s, 1, (0, True)) for s in FAULTS), ("MDPS_ADAS_AciFltSig_Lv2", 4, (0, True))):
      frame = CanData(*pt.make_can_msg("MDPS", 0, {signal: value}))
      lv2, faults = mdps_state(frame.dat)
      assert (lv2, bool(faults)) == want, signal


if __name__ == "__main__":
  unittest.main()
