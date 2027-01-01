"""A tracking hold that ends early once the driver's hand is light (track_return.py), in the closed loop of test_angle_echo.py: the real car port and panda
safety."""
import math
import random
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.car.hyundai import carcontroller
from opendbc.car.hyundai.carcontroller import CarController, get_safety_CP
from opendbc.car.hyundai.tests.test_angle_echo import LossyLoop
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import KPH, MDPS, Bench
from opendbc.car.hyundai.track_return import TrackReturn
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel

# the accepted rule, written out rather than read from track_return.py, so a changed constant fails here
LIGHT, LEAN, AGAIN, AHEAD, JERK, HAND_FRAMES, HOLD_FRAMES, SPEED_KPH = 150, 75, 150, 20., .5, 30, 20, 15
FIRM = 200.  # leans against the request, under the threshold of steeringPressed
OFF = 45.  # deg the wheel is held from the request
STILL = 75  # frames without the wheel coming 1 deg closer

CLOCK, WALL_KPH = 400, 20  # a way back lasts no longer, and is none from that speed on


class RandomDrive:
  """Anything that can come to a way back, at random from the seed: the request jumps and changes sides, the car speeds up and slows down, the wheel follows,
  drags, stands, creeps to and fro or is turned away, the hand leans, torque samples get lost. In the closed loop with the panda. run() gives the first thing
  that may never be"""

  def __init__(self, seed):
    self.rng = rng = random.Random(seed)
    self.loop = LossyLoop(rng.uniform(4, 14), seed)
    self.often = [rng.choice((.004, .01, .03)) for _ in range(4)]  # the speed, the request, the wheel and the hand: some stay as they are for long
    self.kph, self.accel, self.request, self.mode = self.loop.cs.vEgoRaw / KPH, 0., 0., 'follow'
    self.lossy = rng.choice((.001, .003, .01))
    self.past_limit = False
    self.walls = set()  # the ones a way back came to
    self.returns, self.frames, self.near, self.agreed, self.left_out = 0, 0, 0, True, 0  # the loop comes here steering on its request
    frames = self.loop.bench.frames
    self.loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS or not self.left_out]

  def change(self):
    """what the next moments are like"""
    rng, loop = self.rng, self.loop
    if rng.random() < self.often[0]:
      self.accel = rng.choice((-3., -1., 0., 0., 1., 3.))
    if rng.random() < self.often[1]:
      self.request = loop.wheel + rng.choice((rng.uniform(-60, 60), rng.uniform(-20, 20), rng.uniform(-210, 210), 0.))
      self.request = min(max(self.request, -230.), 230.)
    if rng.random() < self.often[2]:
      self.mode = rng.choice(('follow', 'drag', 'still', 'still', 'creep', 'away'))
      self.pace = rng.uniform(.01, .15)
    if rng.random() < self.often[3]:
      loop.torque = rng.choice((0., 0., 0., rng.uniform(-70, 70), rng.uniform(-145, 145), rng.uniform(-240, 240)))
    self.left_out = max(self.left_out - 1, 0) or (rng.choice((1, 1, 2, 6)) if rng.random() < self.lossy else 0)
    self.kph = min(max(self.kph + self.accel * .036, 3.), 32.)
    loop.set_speed(self.kph * KPH)
    step = {'drag': math.copysign(min(self.pace, abs(loop.cmd - loop.wheel)), loop.cmd - loop.wheel), 'creep': self.pace * (1 if loop.now // 25 % 2 else -1),
            'away': -math.copysign(self.pace * 3, self.request - loop.wheel)}.get(self.mode, 0.) if self.mode != 'follow' else 0.
    loop.driver_wheel = None if self.mode == 'follow' else min(max(loop.wheel + step, -230.), 230.)

  def stretch(self):
    """a way back has begun: some go on in what makes them long or fast, or chance alone hardly ever gets to the walls"""
    rng, side = self.rng, math.copysign(1, self.request - self.loop.wheel)
    if rng.random() < .6:
      self.request = min(max(self.loop.wheel + side * rng.uniform(25, 210), -230.), 230.)
      self.mode, self.pace, self.loop.torque = 'drag', rng.uniform(.014, .2), rng.uniform(-70, 70)
      self.often[1:] = [rng.choice((.0005, .007))] * 3
    if rng.random() < .3:
      self.accel = rng.uniform(1., 3.5)

  def run(self, n=1500):
    loop, CC = self.loop, self.loop.CI.CC
    back, last = CC.track_return, None
    for i in range(n):
      self.change()
      was, slow = back.active, CC.start_slow
      cmd, level, verdict, wheel, *_ = loop.frame(round(self.request, 1))
      v, gain = loop.cs.vEgoRaw, CC.angle_gain
      if verdict != 1:
        if not (back.active or was) and last and last[1] == 1 and CC.start_slow and abs(wheel) > get_max_angle_vm(v, CC.VM, CC.params):
          self.past_limit = True
          return None  # the first frame after an ordinary hold, the wheel past the limit of this speed: no way back has a part in that
        return i, 'refused by the panda'
      if back.active and not was:
        self.returns, self.frames = self.returns + 1, 0
        if not self.agreed:
          return i, 'began without an agreement since the last'
        self.agreed = False
        self.stretch()
      if back.active:
        self.frames += 1
        if self.frames > CLOCK:
          return i, 'longer than the clock'
        if v >= WALL_KPH * KPH:
          return i, 'over the speed'
      elif was:
        self.walls |= {name for name, there in (('clock', self.frames >= CLOCK - 1), ('speed', v >= WALL_KPH * KPH)) if there}
      self.near = self.near + 1 if abs(self.request - loop.cs.steeringAngleDeg) < P.START_AGREE_EXIT and not (back.active or was or slow) else 0
      self.agreed = self.agreed or self.near >= P.START_AGREE_FRAMES
      if last and last[1] == level == 2:
        most = P.ANGLE_RATE_V[-1]
        if back.active and abs(last[0] - wheel) <= AHEAD - .1:
          most = get_max_angle_delta_vm(max(v, 1), CC.VM, CC.params) * JERK / P.ANGLE_LIMITS.MAX_LATERAL_JERK
        at_cap = not back.active and abs(abs(cmd) - get_max_angle_vm(v, CC.VM, CC.params)) < .2  # falls as the car speeds up, in ordinary steering
        if abs(cmd - last[0]) > min(most, P.ANGLE_RATE_V[-1]) + .11 and not at_cap:
          return i, 'a step of the command'
        if not -P.ANGLE_GAIN_STEP_DOWN <= gain - last[2] <= P.ANGLE_GAIN_STEP_UP:
          return i, 'a step of the gain'
      elif last and level == 2 and gain != P.ANGLE_GAIN_MIN:
        return i, 'not from the least gain'
      last = cmd, level, gain
    return None


class Return:
  """The controller alone on a way back that has just begun, at any speed: the sweeps have thousands of them. Every command is taken"""
  CP = None

  def __init__(self, kph, wheel, request):
    Return.CP = Return.CP or Bench().CP
    self.CC = CarController(DBC[self.CP.carFingerprint], self.CP)
    out = SimpleNamespace(cruiseState=SimpleNamespace(enabled=True), steerFaultTemporary=False, steerFaultPermanent=False, steeringDisengage=False,
                          brakePressed=False, standstill=False, vEgoRaw=kph * KPH, vEgo=kph * KPH, steeringTorque=0., steeringPressed=False)
    self.CS = SimpleNamespace(out=out, lfa_alt_echoes=[], mdps_dat=b'', camera_lfa_alt_dat=b'', mdps_steers=True, steer_release=SimpleNamespace(enabled=False))
    self.ctl = SimpleNamespace(actuators=SimpleNamespace(steeringAngleDeg=request), latActive=True, enabled=True)
    self.wheel, self.request = wheel, wheel + math.copysign(40, request - wheel)  # too far to begin by agreeing
    self.back = self.CC.track_return
    with mock.patch.object(carcontroller, 'SPEED', 1e9):  # only when it begins
      self.frame()
      self.back.agreed = self.back.held = True
      for _ in range(HAND_FRAMES):
        self.frame()
        if self.back.active:
          break
    self.request = request

  def frame(self):
    self.CS.out.steeringAngleDeg, self.CS.mdps_pending = round(self.wheel, 1), True
    self.ctl.actuators.steeringAngleDeg = self.request
    msg = self.CC.create_angle_steering_msgs(self.ctl, self.CS, 0)[0]
    self.CS.lfa_alt_echoes = [(msg[1][2], False)]
    return self.CC.lat_active_sent

  def follow(self, rate):
    """the wheel goes to the command as the gain lets it, at most `rate` deg/s"""
    step = (self.CC.apply_angle_last - self.wheel) * self.CC.angle_gain / P.ANGLE_GAIN_MAX * .01 / .1 if self.CC.lat_active_sent else 0.
    self.wheel += min(max(step, -rate * .01), rate * .01)


class TestTrackReturn(unittest.TestCase):
  def held(self, kph, side=1, off=OFF, firm=FIRM):
    """openpilot steers to a request and agrees with it, then the driver holds the wheel `off` deg back from it: the frame after the tracking hold let go"""
    loop = LossyLoop(kph)
    self.request = 60. * side
    self.run_frames(loop, 200)
    self.assertEqual(loop.log[-1][1], 2)
    loop.driver_wheel, loop.torque = self.request - side * off, -side * firm
    for _ in range(100):
      if loop.frame(self.request)[1] == 1:
        return loop
    self.fail('never let go')

  def run_frames(self, loop, n, come=0., **kw):
    """(command, level, gain, wheel) of each frame; the panda took them all. come: deg a frame that the held wheel gives way toward the request"""
    out = []
    for _ in range(n):
      if loop.driver_wheel is not None:
        loop.driver_wheel += math.copysign(come, self.request - loop.driver_wheel)
      cmd, level, verdict, wheel, *_ = loop.frame(self.request, **kw)
      self.assertEqual(verdict, 1)
      out.append((cmd, level, loop.CI.CC.angle_gain, wheel))
    return out

  def assert_soft(self, log, kph):
    """from its first steering frame: the least gain first, close to the wheel, no faster than the jerk allows, and no creep"""
    first = next(i for i, x in enumerate(log) if x[1] == 2)
    log = log[first:]
    self.assertEqual({x[1] for x in log}, {2})
    self.assertEqual({x[2] for x in log[:P.SOFT_START_FRAMES + 1]}, {P.ANGLE_GAIN_MIN})
    self.assertEqual(log[P.SOFT_START_FRAMES + 1][2], P.ANGLE_GAIN_MIN + P.ANGLE_GAIN_STEP_UP)
    self.assertLessEqual(max(abs(x[0] - x[3]) for x in log), AHEAD + .15)  # the wheel is a frame newer, and rounded
    v, vm = kph * KPH, VehicleModel(get_safety_CP())
    for a, b in zip(log, log[20:], strict=False):  # over .2 s: a command goes in steps of .1 deg
      if abs(self.request - b[3]) > 5:
        self.assertLessEqual(v ** 2 * vm.calc_curvature(math.radians(max(abs(b[0] - a[0]) - .1, 0) * 5), v, 0), JERK * 1.01)
    self.assertGreater(abs(log[20][0] - log[0][0]), 3 * 20 * P.START_SLOW_RATE)
    return first

  def test_a_light_hand_ends_it_softly(self):
    for kph in (3, 8, 14):
      for side in (1, -1):
        with self.subTest(kph=kph, side=side):
          loop = self.held(kph, side)
          self.assertEqual({x[1] for x in self.run_frames(loop, 150)}, {1})  # as long as the hand leans on it
          loop.driver_wheel, loop.torque = None, 0.
          loop.cmd, loop.dead = loop.wheel, [loop.wheel] * 2
          log = self.run_frames(loop, 250)
          self.assertLess(self.assert_soft(log, kph), HAND_FRAMES)
          self.assertAlmostEqual(loop.wheel, self.request, delta=1)
          self.assertEqual(log[-1][2], P.ANGLE_GAIN_MAX)

  def test_the_command_stays_close_to_a_wheel_that_does_not_come(self):
    for side in (1, -1):
      loop = self.held(8, side)
      loop.torque = 0.
      log = [x for x in self.run_frames(loop, 90) if x[1] == 2]
      self.assertAlmostEqual(max(side * (x[0] - x[3]) for x in log), AHEAD, delta=.05)

  def test_a_wheel_that_does_not_come_is_handed_back(self):
    # a hand that holds the wheel still so lightly that the torque does not tell, or none that is read: .75 s after the gain begins to grow, and from
    # then on as without the early end, its 3 s and its creep, until the request comes to the wheel
    for side in (1, -1):
      for lean in (0., 60., AGAIN - 10):
        with self.subTest(side=side, lean=lean):
          loop = self.held(8, side)
          loop.torque = 0.
          self.assertEqual(self.run_frames(loop, 35)[-1][1], 2)
          loop.torque = -side * lean
          levels = [x[1] for x in self.run_frames(loop, 1000)]
          stop = levels.index(1)
          self.assertLess(stop, P.SOFT_START_FRAMES + STILL + 20)
          stops = [i for i in range(1, len(levels)) if levels[i - 1:i + 1] == [2, 1]]
          starts = [i for i in range(1, len(levels)) if levels[i - 1:i + 1] == [1, 2]]
          self.assertTrue(starts)
          for i in starts:
            self.assertGreater(i - max(x for x in stops if x < i), P.START_HOLD_MAX_FRAMES - 20)
          loop.torque, self.request = 0., loop.wheel
          self.assertEqual(self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 50)[-1][1], 2)
          self.request = loop.wheel + side * OFF  # they agreed: the next tracking hold may end early again
          levels = [x[1] for x in self.run_frames(loop, 130)]
          stop = levels.index(1)
          self.assertLess(levels[stop:].index(2), HOLD_FRAMES + 2)

  def test_once_on_the_request_it_steers_as_ever(self):
    loop = self.held(14)
    loop.driver_wheel, loop.torque = None, 0.
    self.run_frames(loop, 250)
    self.assertAlmostEqual(loop.wheel, self.request, delta=1)
    self.request -= 50.
    log = self.run_frames(loop, 30)
    self.assertGreater(abs(log[25][0] - log[5][0]), 20 * 1.05)  # the usual rate at this speed, 1.08 deg a frame; the jerk's is .9

  def test_it_is_held_for_a_moment_at_least(self):
    # the hand light from the very beginning: the wheel is handed back first, level 1 on the bus
    loop = self.held(8, firm=0.)
    log = self.run_frames(loop, 60)
    held = next(i for i, x in enumerate(log) if x[1] == 2)
    self.assertGreaterEqual(held, 5)
    self.assertLess(held, HOLD_FRAMES)

  def test_from_15_kph_on_it_is_as_it_was(self):
    for kph in (SPEED_KPH + .2, 20, 50):
      loop = self.held(kph, off=35.)
      loop.torque = 0.
      log = self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 20)
      first = next(i for i, x in enumerate(log) if x[1] == 2)
      self.assertGreater(first, P.START_HOLD_MAX_FRAMES - 20)
      self.assertAlmostEqual(abs(log[first + 10][0] - log[first][0]), 10 * P.START_SLOW_RATE, delta=.15)

  def test_slowing_below_15_kph_while_held(self):
    loop = self.held(20, off=35.)
    loop.torque = 0.
    self.assertEqual({x[1] for x in self.run_frames(loop, 60)}, {1})
    loop.set_speed(14 * KPH)
    self.assertIn(2, {x[1] for x in self.run_frames(loop, 60)})

  def test_passing_15_kph_on_the_way_back(self):
    loop = self.held(14)
    loop.torque = 0.
    self.run_frames(loop, 40)
    self.assertTrue(loop.CI.CC.track_return.active)
    loop.set_speed(19 * KPH)
    self.run_frames(loop, 20)  # the speed the port reads settles
    loop.driver_wheel = None
    log = self.run_frames(loop, 60)
    self.assertEqual({x[1] for x in log}, {2})
    steps = [abs(b[0] - a[0]) for a, b in zip(log, log[1:], strict=False) if abs(self.request - b[3]) > 5]
    self.assertTrue(steps)
    self.assertLess(max(steps), .65)  # 1.1 at the usual rate

  def assert_ordinary_hold(self, loop):
    """handed back, and as long as after any tracking hold, however light the hand"""
    self.assertFalse(loop.CI.CC.track_return.active)
    self.assertTrue(loop.CI.CC.start_held)
    loop.torque = 0.
    levels = [x[1] for x in self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 20)]
    self.assertLess(levels.index(1), 13)
    self.assertGreater(levels.index(2, 13), P.START_HOLD_MAX_FRAMES - 10)
    self.assertFalse(loop.CI.CC.track_return.active)

  def test_it_is_over_at_20_kph(self):
    # the wheel comes all the time, and it is the same
    for side in (1, -1):
      loop = self.light(14, side, frames=30)
      self.request = 150. * side
      for i in range(1, 200):
        loop.set_speed((14 + i * .1) * KPH)
        self.run_frames(loop, 1, come=.1)
        if not loop.CI.CC.track_return.active:
          break
      self.assertAlmostEqual(loop.cs.vEgoRaw / KPH, WALL_KPH, delta=.15)
      self.assert_ordinary_hold(loop)

  def test_it_is_over_after_4_s(self):
    # the wheel comes just quickly enough not to be still, the request goes away with it: 1 deg every half second, without an end
    for side in (1, -1):
      loop = self.light(8, side)
      loop.driver_wheel = -60. * side
      frames = 0
      for _ in range(600):
        self.request = loop.wheel + 50 * side
        self.run_frames(loop, 1, come=.02)
        frames += loop.CI.CC.track_return.active
        if frames and not loop.CI.CC.track_return.active:
          break
      self.assertEqual(frames, CLOCK)
      self.request = loop.wheel + 50 * side
      self.assert_ordinary_hold(loop)

  def test_a_command_that_only_passes_the_wheel_is_no_arrival(self):
    back = TrackReturn()
    for falls, there in ((0., True), (.1, False), (-.1, False)):
      back.begin()
      for i in range(21):
        self.assertFalse(back.finished(60., 52.))
        back.come(60., 52., 55. - (falls if i == 20 else 0.), False)
      self.assertEqual(back.finished(60., 52.), there)

  def test_which_way_the_light_hand_leans(self):
    for side in (1, -1):
      for lean, ends in ((-LEAN - 10, False), (-LEAN + 10, True), (LIGHT - 10, True), (LIGHT + 10, False)):
        with self.subTest(side=side, lean=lean):
          loop = self.held(8, side, firm=math.copysign(FIRM, -lean))  # firm the same way before, so that the mean does not pass through a light hand
          loop.torque = side * lean
          self.assertEqual(2 in {x[1] for x in self.run_frames(loop, 100)}, ends)

  def test_a_hand_that_comes_back_gets_the_wheel(self):
    # with the command so close to the wheel the tracking hold cannot see it held: the hand alone tells. From then on it is as without the early end
    for side in (1, -1):
      for firm in (AGAIN + 20, 240., 600.):
        for after in (5, 30, 60):
          with self.subTest(side=side, firm=firm, after=after):
            loop = self.held(8, side)
            loop.torque = 0.
            self.assertEqual(self.run_frames(loop, HAND_FRAMES + after, come=.04)[-1][1], 2)
            loop.torque = -side * firm
            for _ in range(HAND_FRAMES + 2):
              self.run_frames(loop, 1, come=.04)
              if loop.CI.CC.start_held:
                break
            self.assert_ordinary_hold(loop)

  def test_a_hand_that_helps_keeps_it_steering(self):
    for side in (1, -1):
      loop = self.held(8, side)
      loop.torque = 0.
      self.run_frames(loop, 40)
      loop.torque = side * 240.
      self.assertEqual({x[1] for x in self.run_frames(loop, 100, come=.3)}, {2})

  def test_a_wheel_pulled_away_fast_is_handed_back(self):
    loop = self.held(8)
    loop.torque = 0.
    self.run_frames(loop, 60)
    loop.driver_wheel -= 70.
    self.assertIn(1, {x[1] for x in self.run_frames(loop, 30)})

  def test_not_for_a_start(self):
    # just engaged, and pulling away from a stop: the request never agreed with the wheel. Held for its whole time, and so is the tracking hold that its creep
    # runs into against a held wheel
    for kind in ('engaged', 'pull-away'):
      for side in (1, -1):
        with self.subTest(kind=kind, side=side):
          loop = LossyLoop(8)
          self.request = 0.
          self.run_frames(loop, 20)
          if kind == 'engaged':
            self.run_frames(loop, 30, steer=False)
          else:
            loop.set_speed(0.)
            self.run_frames(loop, 50)
            loop.set_speed(8 * KPH)
          loop.driver_wheel, self.request = 0., 60. * side
          levels = [x[1] for x in self.run_frames(loop, 1100)]
          starts = [i for i in range(1, len(levels)) if levels[i - 1:i + 1] == [1, 2]]
          stops = [i for i in range(1, len(levels)) if levels[i - 1:i + 1] == [2, 1]]
          self.assertGreaterEqual(starts[0], P.START_HOLD_MAX_FRAMES - 1)
          self.assertGreater(starts[1] - stops[0], P.START_HOLD_MAX_FRAMES - 20)

  def test_not_for_the_start_window(self):
    # the request jumps away in the second after a start: the start check holds it, not the tracking hold
    loop = LossyLoop(8)
    self.request = 0.
    self.run_frames(loop, 30, steer=False)
    self.run_frames(loop, P.START_AGREE_FRAMES + 5)
    loop.driver_wheel, self.request = 0., 60.
    levels = [x[1] for x in self.run_frames(loop, 200)]
    self.assertEqual(set(levels[20:]), {1})

  def test_not_past_the_pandas_angle_limit(self):
    # no command can be close to such a wheel: it stays held, not taken and let go by turns
    for side in (1, -1):
      loop = self.held(8, side)
      loop.driver_wheel, loop.torque = -side * 230., 0.
      log = self.run_frames(loop, 200)
      self.assertEqual({x[1] for x in log}, {1})
      loop.driver_wheel = -side * 150.
      self.assertIn(2, {x[1] for x in self.run_frames(loop, 20)})

  def test_what_ends_steering_ends_the_way_back(self):
    for how in ('brake', 'standstill', 'disengaged'):
      with self.subTest(how=how):
        loop = self.held(8)
        loop.torque = 0.
        self.run_frames(loop, 50)
        self.assertTrue(loop.CI.CC.track_return.active)
        if how == 'brake':
          loop.bench.values['TCS']['DriverBraking'] = 1
        elif how == 'standstill':
          loop.set_speed(0.)
        self.assertEqual({x[1] for x in self.run_frames(loop, 30, steer=how != 'disengaged')[5:]}, {1})
        back = loop.CI.CC.track_return
        self.assertFalse(back.active or back.held or back.agreed)

  def light(self, kph=8, side=1, frames=0):
    """held() with the hand light for so many frames since"""
    loop = self.held(kph, side)
    loop.torque = 0.
    self.run_frames(loop, frames)
    return loop

  @staticmethod
  def drop_mdps(loop, missing):
    """the MDPS frames of these coming frames, counted from 0, never arrive"""
    frames, now = loop.bench.frames, loop.now
    loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS or not missing(loop.now - now - 1)]

  def test_a_torque_that_is_only_still_there_is_no_light_hand(self):
    for side in (1, -1):
      for before in (5, 15, 17):
        with self.subTest(side=side, before=before):
          loop = self.light(side=side, frames=before)
          self.assertEqual(loop.log[-1][1], 1)
          self.drop_mdps(loop, lambda i: True)
          loop.torque = -side * FIRM
          self.assertEqual({x[1] for x in self.run_frames(loop, 40)}, {1})

  def test_a_gap_begins_the_look_at_the_hand_anew(self):
    loop = self.light(frames=15)
    self.drop_mdps(loop, lambda i: i < 8)
    levels = [x[1] for x in self.run_frames(loop, 60)]
    self.assertAlmostEqual(levels.index(2), 8 + HAND_FRAMES, delta=1)
    # one that is late now and then is no gap
    loop = self.light()
    self.drop_mdps(loop, lambda i: i % 4 == 3)
    self.assertIn(2, {x[1] for x in self.run_frames(loop, HAND_FRAMES + 12)})

  def test_it_does_not_begin_on_a_torque_from_before(self):
    # everything else has been right for long but the speed, and that comes while no torque does
    loop = self.held(17)
    loop.torque = 0.
    self.assertEqual(self.run_frames(loop, 60)[-1][1], 1)
    self.drop_mdps(loop, lambda i: i < 4)
    loop.set_speed(8 * KPH)
    levels = [x[1] for x in self.run_frames(loop, 10)]
    self.assertEqual(set(levels[:4]), {1})
    self.assertEqual(set(levels[5:]), {2})

  def test_a_torque_that_is_no_torque_is_no_light_hand(self):
    # raw 8190 and 8191, "reserved" and "error indicator": once among a steady lean that is not light, and for good
    for side in (1, -1):
      for value in (4095., 4096.):
        for frames in (1, 60):
          with self.subTest(side=side, value=value, frames=frames):
            loop = self.held(8, side)
            loop.torque = -side * 140.
            self.assertEqual(self.run_frames(loop, 60)[-1][1], 1)
            loop.torque = value
            self.assertEqual({x[1] for x in self.run_frames(loop, frames)}, {1})
            loop.torque = -side * 140.
            self.assertEqual({x[1] for x in self.run_frames(loop, 60)}, {1})
    loop = self.light(frames=15)
    loop.torque = 4096.
    self.run_frames(loop, 1)
    loop.torque = 0.
    self.assertAlmostEqual([x[1] for x in self.run_frames(loop, 60)].index(2), HAND_FRAMES - 1, delta=1)

  def test_losing_sight_of_the_hand_on_the_way_back_hands_it_back(self):
    for how in ('missing', 'error'):
      with self.subTest(how=how):
        loop = self.light(frames=40)
        self.assertTrue(loop.CI.CC.track_return.active)
        if how == 'missing':
          self.drop_mdps(loop, lambda i: i < 12)
        else:
          loop.torque = 4096.
        levels = [x[1] for x in self.run_frames(loop, 12)]
        self.assertFalse(loop.CI.CC.track_return.active)
        self.assertEqual(levels[-1], 1)
        loop.torque = 0.  # seen again: as long as ever
        self.assertEqual({x[1] for x in self.run_frames(loop, P.START_HOLD_MAX_FRAMES - 30)}, {1})

  def fault(self, loop, signal):
    """one frame with a fault of the MDPS that controlsd has not seen yet"""
    apply, values = loop.CI.apply, loop.bench.values['MDPS']
    frames = loop.bench.frames

    def faulty():
      values.update(signal)
      return frames()

    def old_control(CC, now):
      CC = CC.as_builder()
      CC.latActive = True
      return apply(CC.as_reader(), now)
    loop.bench.frames, loop.CI.apply = faulty, old_control
    loop.frame(self.request)
    self.assertTrue(loop.cs.steerFaultTemporary)
    loop.bench.frames, loop.CI.apply = frames, apply
    values.update(dict.fromkeys(signal, 0))

  def test_a_fault_of_the_mdps_ends_no_hold(self):
    # seen first in the very frame in which the hold would end, and before and after it
    for signal in ({'MDPS_ADAS_AciFltSig_Lv2': 2}, {'MDPS_ADAS_AciFltSig_Lv2': 1}, {'MDPS_LkaFailSta': 1}):
      ends = [x[1] for x in self.run_frames(self.light(), 60)].index(2)
      for at in (ends - 1, ends):
        with self.subTest(signal=signal, at=at):
          loop = self.light(frames=at)
          self.fault(loop, signal)
          self.assertEqual(loop.log[-1][1], 1)
          back = loop.CI.CC.track_return
          self.assertFalse(back.active or back.held or back.agreed)

  def test_a_fault_of_the_mdps_ends_the_way_back(self):
    loop = self.light(frames=40)
    self.assertTrue(loop.CI.CC.track_return.active)
    self.fault(loop, {'MDPS_LkaFailSta': 1})
    back = loop.CI.CC.track_return
    self.assertFalse(back.active or back.held or back.agreed)
    self.assertTrue(loop.CI.CC.start_held)
    self.assertEqual({x[1] for x in self.run_frames(loop, 100)[1:]}, {1})

  def test_a_wheel_that_does_not_come_near_the_angle_limit(self):
    # the command cannot go past 175 deg: closer to the wheel than it would be elsewhere, and the wheel is as held
    for side in (1, -1):
      for wheel in (158., 168.):
        with self.subTest(side=side, wheel=wheel):
          loop = self.light(side=side)
          loop.driver_wheel, self.request = side * wheel, side * 210.
          log = self.run_frames(loop, 250)
          first = next(i for i, x in enumerate(log) if x[1] == 2)
          self.assertLess(next(i for i, x in enumerate(log) if i > first and x[1] == 1) - first, P.SOFT_START_FRAMES + STILL + 20)
          self.assertFalse(loop.CI.CC.track_return.active)
          self.assertEqual({x[1] for x in log[first + 130:]}, {1})

  def test_a_wheel_that_is_as_far_as_it_can_go_is_there(self):
    loop = self.light()
    loop.driver_wheel, self.request = 172., 210.
    self.assertEqual({x[1] for x in self.run_frames(loop, 200)[HAND_FRAMES:]}, {2})
    self.assertFalse(loop.CI.CC.track_return.active)

  def test_a_wheel_that_does_not_come_the_last_bit(self):
    for off in (6., 10., 14.):
      with self.subTest(off=off):
        loop = self.light(frames=30)
        self.assertTrue(loop.CI.CC.track_return.active)
        self.request = loop.wheel + off
        self.assertIn(1, {x[1] for x in self.run_frames(loop, P.SOFT_START_FRAMES + STILL + 25)})
        self.assertFalse(loop.CI.CC.track_return.active)

  def test_nothing_that_comes_by_chance_passes_the_walls(self):
    returns, walls = 0, []
    for seed in range(1000, 1040):
      with self.subTest(seed=seed):
        drive = RandomDrive(seed)
        self.assertIsNone(drive.run(), f'seed {seed}')
        returns += drive.returns
        walls += drive.walls
    self.assertGreater(returns, 30)
    self.assertGreater(min(walls.count('clock'), walls.count('speed')), 1, 'it has to come to both walls to say anything of them')

  def test_an_agreement_of_the_way_back_itself_is_none(self):
    # the wheel was near the request for long while it came back. It is there, and at once the request is far off again
    for side in (1, -1):
      with self.subTest(side=side):
        loop = self.light(side=side)
        back, near = loop.CI.CC.track_return, 0
        for _ in range(HAND_FRAMES + CLOCK):
          self.run_frames(loop, 1, come=.2 if back.active else 0.)
          near += back.active and abs(self.request - loop.driver_wheel) < P.START_AGREE_EXIT
          if near and not back.active:
            break
        self.assertEqual((back.active, loop.log[-1][1]), (False, 2))
        self.assertGreater(near, P.START_AGREE_FRAMES)
        self.request -= side * 100
        levels = []
        for _ in range(P.START_HOLD_MAX_FRAMES):
          levels.append(self.run_frames(loop, 1)[0][1])
          self.assertFalse(back.active)
        self.assertIn(1, levels)  # an ordinary hold

  def test_a_request_that_changes_sides_keeps_no_still_wheel(self):
    # the request swings over a wheel that creeps to and fro by 2 deg, always away from it
    loop = self.light(14, frames=30)
    self.assertTrue(loop.CI.CC.track_return.active)
    at, levels = loop.driver_wheel, []
    for i in range(300):
      phase = i % 60
      loop.driver_wheel = at - min(phase, 60 - phase) * .065
      self.request = at + (18. if phase < 30 else -22.)
      levels.append(self.run_frames(loop, 1)[0][1])
    self.assertLess(levels.index(1), P.SOFT_START_FRAMES + STILL + 20)

  def test_torque_that_is_lost_again_and_again_makes_no_loop(self):
    # a wheel held still, and every .8 s the torque is not there for a moment: it takes the wheel once, not every second
    loop = self.held(8)
    loop.torque = 0.
    start = loop.now
    self.drop_mdps(loop, lambda i: i % 80 < 6)
    log = [x[1] for x in self.run_frames(loop, 1000)]
    self.assertGreater(loop.now, start)
    self.assertLessEqual(sum(a == 1 and b == 2 for a, b in zip(log, log[1:], strict=False)), 3)

  def cells(self):
    """speed, wheel and request, both sides"""
    for kph in (5, 10, 14, 17, 19):
      for wheel in (-150, -90, -45, -20, -5, 5, 20, 45, 90, 150, 170, 173):
        for request in (-210, -120, -60, -25, 0, 25, 60, 120, 210):
          if abs(request - wheel) > 5:
            for side in (1, -1):
              yield kph, side * wheel, side * request

  def test_a_still_wheel_is_never_pulled_at_for_long(self):
    """Whatever keeps the command from going on. It is handed back, or the way back is over as the wheel is where the command can go"""
    ends = {'handed back': 0, 'there': 0}
    for kph, wheel, request in self.cells():
      with self.subTest(kph=kph, wheel=wheel, request=request):
        d = Return(kph, float(wheel), float(request))
        self.assertTrue(d.back.active)
        commands = []
        while d.back.active:
          self.assertTrue(d.frame())
          commands.append(d.CC.apply_angle_last)
          self.assertLessEqual(len(commands), P.SOFT_START_FRAMES + STILL + 2)
        if d.CC.start_held:
          ends['handed back'] += 1
          self.assertGreaterEqual(len(commands), P.SOFT_START_FRAMES + STILL - 2)
          self.assertIn(False, [d.frame() for _ in range(15)])
        else:
          ends['there'] += 1
          self.assertLess(abs(commands[-2] - wheel), 5)
          self.assertLess(max(commands[-22:-1]) - min(commands[-22:-1]), .1)
    self.assertGreater(ends['handed back'], 900)
    self.assertGreater(ends['there'], 0)

  def test_a_wheel_that_comes_slowly_keeps_its_steering(self):
    """as slowly as 3 deg/s: until it is on the request or where the command can go, or for the 4 s"""
    for kph, wheel, request in self.cells():
      end = max(min(request, P.ANGLE_LIMITS.STEER_ANGLE_MAX), -P.ANGLE_LIMITS.STEER_ANGLE_MAX)
      for rate in (3., 100.):
        with self.subTest(kph=kph, wheel=wheel, request=request, rate=rate):
          d = Return(kph, float(wheel), float(request))
          self.assertTrue(d.back.active)
          still = frames = 0
          while d.back.active:
            self.assertTrue(d.frame())
            d.follow(rate)
            still, frames = max(still, d.back.still_frames), frames + 1
          if d.CC.start_held:
            self.assertEqual(frames, CLOCK)  # one before this loop, and the one that hands it back
            self.assertGreater(abs(end - wheel), min(rate, 60) * 3.2)
          else:
            self.assertLess(abs(d.wheel - end), 5.2)
          self.assertLess(still, STILL / 2)

  def test_a_wheel_that_passes_the_limit_on_the_way_back(self):
    loop = self.light(side=-1, frames=45)
    self.assertTrue(loop.CI.CC.track_return.active)
    loop.driver_wheel = 190.
    self.run_frames(loop, 1)
    self.assertFalse(loop.CI.CC.track_return.active)
    self.assertEqual({x[1] for x in self.run_frames(loop, 100)[15:]}, {1})

  def test_the_jerk_holds_at_every_speed_of_the_way_back(self):
    for kph in (3, 8, 14, 17, 19.5):
      with self.subTest(kph=kph):
        d = Return(kph, 0., 150.)
        allowed = get_max_angle_delta_vm(kph * KPH, d.CC.VM, d.CC.params) * JERK / P.ANGLE_LIMITS.MAX_LATERAL_JERK
        sent = [d.CC.apply_angle_last]
        for _ in range(12):
          d.frame()
          sent.append(d.CC.apply_angle_last)
        steps = [b - a for a, b in zip(sent, sent[1:], strict=False)]
        self.assertAlmostEqual(max(steps), min(allowed, np.interp(kph * KPH, P.ANGLE_RATE_BP, P.ANGLE_RATE_V)), delta=1e-6)

  def test_a_command_that_reached_the_request_is_no_agreement(self):
    # a start that never agreed creeps to a request 25 deg off, the wheel held still. Then the request goes farther: held for the whole time as ever
    for side in (1, -1):
      loop = LossyLoop(8)
      loop.driver_wheel, self.request = 0., 25. * side
      self.run_frames(loop, 10, steer=False)
      self.assertEqual(self.run_frames(loop, 580)[-1][:2], (25. * side, 2))
      self.assertFalse(loop.CI.CC.track_return.agreed)
      self.request = 60. * side
      levels = [x[1] for x in self.run_frames(loop, 300)]
      stop = levels.index(1)
      self.assertEqual(set(levels[stop:]), {1})
      # once the creep is over and the wheel itself has come there, it counts, but not for passing by
      self.request = 25. * side
      self.run_frames(loop, 600)
      self.assertFalse(loop.CI.CC.start_slow or loop.CI.CC.track_return.agreed)
      for frames, agreed in ((P.START_AGREE_FRAMES - 5, False), (P.START_AGREE_FRAMES + 1, True)):
        loop.driver_wheel = 15. * side
        self.run_frames(loop, frames)
        loop.driver_wheel = 0.
        self.run_frames(loop, 5)
        self.assertEqual(loop.CI.CC.track_return.agreed, agreed)

  def test_a_request_that_passes_the_wheel_in_the_creep_is_no_agreement(self):
    # a start past its 3 s: the command still creeps while the request comes by the wheel for a third of a second and goes again
    for side in (1, -1):
      with self.subTest(side=side):
        loop = LossyLoop(8)
        loop.driver_wheel, self.request = 0., 90. * side
        self.run_frames(loop, 10, steer=False)
        self.assertEqual(self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 60)[-1][1], 2)
        self.request = 10. * side
        self.run_frames(loop, 35)
        self.assertTrue(loop.CI.CC.start_slow)
        self.assertFalse(loop.CI.CC.track_return.agreed)
        self.request = 90. * side
        log = self.run_frames(loop, 700)
        stop = next(i for i, x in enumerate(log) if x[1] == 1)
        self.assertEqual({x[1] for x in log[stop:stop + P.START_HOLD_MAX_FRAMES - 20]}, {1})

  def first_gains(self, loop):
    """the gains of the first steering frames of a start that agrees at once"""
    self.request = loop.wheel
    log = self.run_frames(loop, 130)
    first = next(i for i, x in enumerate(log) if x[1] == 2)
    return [x[2] for x in log[first:first + 20]]

  def test_its_soft_start_is_its_own(self):
    ordinary = [P.ANGLE_GAIN_MIN + P.ANGLE_GAIN_STEP_UP * i for i in range(20)]
    for how in ('disengaged', 'brake', 'standstill', 'hand', 'on the request'):
      for frames in (22, 32):  # right after it began to steer, and in the middle of the wait
        with self.subTest(how=how, frames=frames):
          loop = self.light(frames=frames)
          back = loop.CI.CC.track_return
          self.assertTrue(back.active and loop.CI.CC.soft_start)
          if how == 'on the request':
            self.request = loop.wheel
            self.run_frames(loop, 2)
            self.assertTrue(loop.CI.CC.soft_start and not back.active)
          if how in ('disengaged', 'on the request'):
            self.run_frames(loop, 3, steer=False)
          elif how == 'brake':
            loop.bench.values['TCS']['DriverBraking'] = 1
            self.run_frames(loop, 3)
            loop.bench.values['TCS']['DriverBraking'] = 0
            self.run_frames(loop, 3, steer=False)
            loop.engage()
          elif how == 'standstill':
            loop.set_speed(0.)
            self.run_frames(loop, 30)
            loop.set_speed(8 * KPH)
          else:
            loop.torque = -240.
            self.run_frames(loop, HAND_FRAMES + 15)
            self.assertFalse(back.active)
          self.assertFalse(loop.CI.CC.soft_start)
          if how != 'hand':
            self.assertEqual(self.first_gains(loop), ordinary)

  def test_the_soft_start_of_a_hard_hand_or_a_fault_stays(self):
    for why in ('steeringDisengage', 'steerFaultTemporary'):
      for when in ('before', 'on the way back'):
        with self.subTest(why=why, when=when):
          loop = self.light(frames=18 if when == 'before' else 32)
          CC = loop.CI.CC
          self.assertEqual(CC.track_return.active, when != 'before')
          update = loop.CI.CS.update

          def told(*args, update=update, why=why):
            ret = update(*args)
            setattr(ret, why, True)
            return ret
          with mock.patch.object(loop.CI.CS, 'update', told):
            loop.frame(self.request)
          self.run_frames(loop, 3, steer=False)
          self.assertTrue(CC.soft_start)
          self.assertEqual(self.first_gains(loop), [P.ANGLE_GAIN_MIN] * 20)

  def test_the_soft_start_it_finds_is_not_its_own(self):
    # one asked for before the way back began and not over yet: it takes frames the panda refuses in the start before, so it is set here
    loop = self.light(frames=5)
    CC = loop.CI.CC
    self.assertFalse(CC.soft_start)
    CC.soft_start = True
    self.run_frames(loop, 27)
    self.assertTrue(CC.track_return.active)
    self.run_frames(loop, 3, steer=False)
    self.assertTrue(CC.soft_start)
    self.assertEqual(self.first_gains(loop), [P.ANGLE_GAIN_MIN] * 20)


if __name__ == '__main__':
  unittest.main()
