"""A tracking hold that ends early once the driver's hand is light (track_return.py), in the closed loop of test_angle_echo.py: the real car port and panda
safety."""
import contextlib
import math
import random
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import carcontroller
from opendbc.car.hyundai.carcontroller import CarController, get_safety_CP
from opendbc.car.hyundai.tests.test_angle_echo import LossyLoop
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import E, KPH, MDPS, Bench
from opendbc.car.hyundai.track_return import TrackReturn
from opendbc.car.hyundai.values import DBC, CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel

# the accepted rule, written out rather than read from track_return.py, so a changed constant fails here
LIGHT, LEAN, AGAIN, AHEAD, JERK, HAND_FRAMES, HOLD_FRAMES, SPEED_KPH = 150, 75, 150, 20., .5, 30, 20, 15 - 1 / 128
FIRM = 200.  # leans against the request, under the threshold of steeringPressed
OFF = 45.  # deg the wheel is held from the request
STILL = 75  # frames without the wheel coming 1 deg closer

NEAR = 5  # new wheel angles in a row at the request: an arrival
CLOCK, WALL_KPH = 300, 19  # frames of 10 ms a way back lasts at most; none from that speed on
FRESH_NS, CLOCK_NS = 50_000_000, 3_000_000_000
SPEEDS, GEAR = 0xA0, 0x35
HELP = 50.  # the sensor reads a hand that turns the wheel toward the request
PACE_FRAMES = 10  # of new wheel angles the gain goes by


class RandomDrive:
  """Anything that can come to a way back, at random from the seed: the request jumps and changes sides, the car speeds up and slows down, the wheel follows,
  drags, stands, creeps to and fro or is turned away, the hand leans, frames get lost, the controller runs late, the gear goes to neutral,
  the brake is pressed and let go between two frames. In the closed loop with the panda. run() gives the first thing that may never be. It goes by what the
  bench put on the bus and when, and by what was sent, not by what the port makes of it"""

  def __init__(self, seed):
    self.rng = rng = random.Random(seed)
    self.loop = LossyLoop(rng.uniform(4, 14), seed)
    self.often = [rng.choice((.004, .01, .03)) for _ in range(4)]  # the speed, the request, the wheel and the hand: some stay as they are for long
    self.kph, self.accel, self.request, self.mode = self.loop.cs.vEgoRaw / KPH, 0., 0., 'follow'
    self.lossy = rng.choice((.0003, .001, .005))
    self.past_limit = False
    self.walls = set()  # the ones a way back came to
    self.side, self.nearest, self.news, self.rises = 0, 0., [], 0  # the wheel on the bus: how near it came, and whether each new frame was nearer
    self.returns, self.near, self.agreed, self.begun, self.handing = 0, 0, True, None, False  # the loop comes here steering on its request
    self.left_out = {MDPS: 0, SPEEDS: 0, GEAR: 0}
    self.at = dict.fromkeys(self.left_out, self.loop.bench.t)  # when the last of each was on the bus
    self.late, self.neutral, self.brake, self.bus_kph = rng.choice((0., 0., .01, .3)), 0, False, self.kph
    self.gear = next(code for code, name in self.loop.CI.CS.shifter_values.items() if name == 'N')
    self.rx, self.frames, self.loop.rx, self.loop.bench.frames = self.loop.rx, self.loop.bench.frames, self.receive, self.bus

  def receive(self):
    self.rx(dt=1_000_000 * (self.rng.choice((11, 12, 15, 25)) if self.rng.random() < self.late else 10))

  def bus(self):
    bench, sent = self.loop.bench, [f for f in self.frames() if not self.left_out.get(f.address)]
    self.at |= {f.address: bench.t for f in sent if f.address in self.at}
    self.bus_kph = self.kph if not self.left_out[SPEEDS] else self.bus_kph
    return ([CanData(*bench.pt.make_can_msg('TCS', E, bench.values['TCS'] | {'DriverBraking': 1}))] if self.brake else []) + sent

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
    rare = .0005 if loop.CI.CC.track_return.active else .0001
    for address, left in self.left_out.items():
      self.left_out[address] = max(left - 1, 0) or (rng.choice((1, 1, 2, 5, 6)) if rng.random() < self.lossy else 0)
    self.neutral = max(self.neutral - 1, 0) or (rng.choice((1, 20)) if rng.random() < rare else 0)
    loop.bench.values.setdefault(loop.CI.CS.gear_msg_canfd, {})['GEAR'] = self.gear if self.neutral else 5
    self.brake = rng.random() < rare
    self.kph = min(max(self.kph + self.accel * .036, 3.), 32.)
    loop.set_speed(self.kph * KPH)
    step = {'drag': math.copysign(min(self.pace, abs(loop.cmd - loop.wheel)), loop.cmd - loop.wheel), 'creep': self.pace * (1 if loop.now // 25 % 2 else -1),
            'away': -math.copysign(self.pace * 3, self.request - loop.wheel)}.get(self.mode, 0.) if self.mode != 'follow' else 0.
    loop.driver_wheel = None if self.mode == 'follow' else min(max(loop.wheel + step, -230.), 230.)

  def stretch(self):
    """a way back has begun: some go on in what makes them long or fast, or chance alone hardly ever gets to the walls"""
    rng, side = self.rng, math.copysign(1, self.request - self.loop.wheel)
    if rng.random() < .7:
      self.request = min(max(self.loop.wheel + side * rng.uniform(40, 210), -230.), 230.)
      self.mode, self.pace, self.loop.torque = 'drag', rng.uniform(.014, .15), rng.uniform(-70, 70)
      self.often[1:] = [rng.choice((.0003, .002))] * 3
    if rng.random() < .3:
      self.accel = rng.uniform(1., 3.5)

  def run(self, n=1500):
    loop, CC = self.loop, self.loop.CI.CC
    back, last = CC.track_return, None
    for i in range(n):
      if self.brake:
        return None  # the panda has exited, and openpilot goes off
      self.change()
      was, slow = back.active, CC.start_slow
      cmd, level, verdict, wheel, *_ = loop.frame(round(self.request, 1))
      v, gain, now = loop.cs.vEgoRaw, CC.angle_gain, loop.bench.t
      if back.active and not was:
        self.begun = now
      reasons = {'stale': now - min(self.at.values()) > FRESH_NS, 'speed': self.bus_kph >= WALL_KPH, 'gear': self.neutral > 0 and not self.left_out[GEAR],
                 'brake': self.brake, 'clock': self.begun is not None and now - self.begun >= CLOCK_NS}
      if back.active and any(reasons.values()):
        return i, f'goes on: {[name for name, there in reasons.items() if there]}'
      if back.active and self.kph >= 20:
        return i, 'the car itself is at 20 km/h'
      if was and not back.active:
        self.walls |= {name for name, there in reasons.items() if there}
        self.handing = any(reasons.values())
        self.begun = None
        if self.brake and (level, gain) != (1, 0):
          return i, 'steers after a brake'
      if self.handing and level == 2 and last and not (gain < last[2] or gain == last[2] == P.ANGLE_GAIN_MIN and CC.start_held):
        return i, 'not handed back'
      self.handing = self.handing and level == 2
      if verdict != 1:
        if self.brake and not was:
          return None  # ordinary steering goes on for a moment after a brake like that, as ever, and the panda takes none of it
        limit = get_max_angle_vm(v, CC.VM, CC.params)
        if not (back.active or was or self.handing) and last and (last[1] == 1 and CC.start_slow and abs(wheel) > limit or abs(abs(cmd) - limit) < .2):
          # ordinary steering at the angle limit of the speed: an ordinary hold ends with the wheel past it, or the speed comes late and the limit jumps
          self.past_limit = True
          return None
        return i, 'refused by the panda'
      if back.active and not was:
        self.returns += 1
        if not self.agreed:
          return i, 'began without an agreement since the last'
        self.agreed = False
        self.stretch()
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
      if not was:
        self.side = 0  # what came before it is no measure, nor is the frame in which it begins
      elif wrong := self.rise(was and back.active and last and gain > last[2], cmd, wheel, now):
        return i, wrong
      last = cmd, level, gain
    return None

  def rise(self, rises, cmd, wheel, now):
    """the gain of a way back rises only on ground that is new since it began, by a new frame, without a hand that helps and not across the request"""
    off = round(self.request, 1) - wheel
    side, new = math.copysign(1, off) if off else self.side or -1., self.at[MDPS] == now  # a request right on the wheel is on no side
    if side != self.side:
      self.side, self.nearest, self.news = side, wheel, []
    if new:
      self.news = [*self.news, (wheel - self.nearest) * side > 0][-PACE_FRAMES:]
      self.nearest = max(self.nearest * side, wheel * side) * side
    self.rises += bool(rises)
    if rises:
      half = PACE_FRAMES // 2
      wrong = {'no new angle': not new, 'a hand that helps': self.loop.torque * side >= HELP, 'a command across': (cmd - wheel) * side < -5,
               'no ground': len(self.news) < PACE_FRAMES or not (any(self.news[:half]) and any(self.news[half:]))}
      return next((f'the gain rises on {name}' for name, there in wrong.items() if there), None)
    return None


class Return:
  """The controller alone on a way back that has just begun, at any speed: the sweeps have thousands of them. Every command is taken"""
  CP = None

  def __init__(self, kph, wheel, request):
    Return.CP = Return.CP or Bench().CP
    self.CC = CarController(DBC[self.CP.carFingerprint], self.CP)
    out = SimpleNamespace(cruiseState=SimpleNamespace(enabled=True), steerFaultTemporary=False, steerFaultPermanent=False, steeringDisengage=False,
                          brakePressed=False, standstill=False, vEgoRaw=kph * KPH, vEgo=kph * KPH, steeringTorque=0., steeringPressed=False,
                          gearShifter=structs.CarState.GearShifter.drive)
    self.CS = SimpleNamespace(out=out, lfa_alt_echoes=[], mdps_dat=b'', camera_lfa_alt_dat=b'', mdps_steers=True, steer_release=SimpleNamespace(enabled=False),
                              brake_exit=False, drive_ts=0)
    self.now = 0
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
    self.now = self.CS.drive_ts = self.now + 10_000_000
    msg = self.CC.create_angle_steering_msgs(self.ctl, self.CS, self.now)[0]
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

  def test_near_15_kph_and_on_it_is_as_it_was(self):
    for kph in (SPEED_KPH, 20, 50):
      loop = self.held(kph, off=35.)
      loop.torque = 0.
      log = self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 20)
      first = next(i for i, x in enumerate(log) if x[1] == 2)
      self.assertGreater(first, P.START_HOLD_MAX_FRAMES - 20)
      self.assertAlmostEqual(abs(log[first + 10][0] - log[first][0]), 10 * P.START_SLOW_RATE, delta=.15)

  def test_slowing_below_15_kph_while_held(self):
    for kph, early in ((18, True), (20, False)):  # at 19 and more the agreement is gone
      loop = self.held(kph, off=35.)
      loop.torque = 0.
      self.assertEqual({x[1] for x in self.run_frames(loop, 60)}, {1})
      loop.set_speed(14 * KPH)
      self.assertEqual(2 in {x[1] for x in self.run_frames(loop, 60)}, early)

  def test_passing_15_kph_on_the_way_back(self):
    loop = self.held(14)
    loop.torque = 0.
    self.run_frames(loop, 40)
    self.assertTrue(loop.CI.CC.track_return.active)
    loop.set_speed(18.9 * KPH)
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

  def test_it_is_over_at_19_kph(self):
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

  def test_it_is_over_after_3_s(self):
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

  def back_at(self, kph, side=1, **kw):
    """on the way back for .3 s, the wheel held"""
    loop = self.light(kph, side, frames=30)
    self.assertTrue(loop.CI.CC.track_return.active)
    for name, value in kw.items():
      setattr(loop, name, value)
    return loop

  def assert_over(self, loop, last):
    """not under way, and the frame sent has a smaller gain than the one before, or none"""
    CC = loop.CI.CC
    self.assertFalse(CC.track_return.active)
    self.assertTrue(CC.start_held)
    self.assertLess(CC.angle_gain, last)
    self.assertEqual(loop.log[-1][2], 1)  # the panda took it

  def test_the_speeds_next_to_the_walls(self):
    # the wheel speeds come in steps of 1/32 km/h, their mean in 1/128; the port has it in m/s as Float32
    for kph, begins in ((14.875, True), (14.90625, False), (15., False), (15.03125, False)):
      with self.subTest('begins', kph=kph):
        self.assertEqual(self.light(kph, frames=80).CI.CC.track_return.active, begins)
    for kph, goes_on in ((18.96875, True), (19., False), (19.03125, False), (19.96875, False), (20., False), (20.03125, False)):
      with self.subTest('goes on', kph=kph):
        loop = self.back_at(14)
        loop.set_speed(kph * KPH)
        last = loop.CI.CC.angle_gain
        self.request = loop.driver_wheel + 60
        self.run_frames(loop, 1, come=.05)
        self.assertAlmostEqual(loop.cs.vEgoRaw / KPH, kph, delta=1e-5)
        self.assertEqual(loop.CI.CC.track_return.active, goes_on)
        if not goes_on:
          self.assert_over(loop, last)
    wheels = 'FL', 'FR', 'RL', 'RR'
    for low, goes_on in ((1, True), (0, False)):  # 18.9921875 and 19: the mean between two steps of one wheel
      loop = self.back_at(14)
      loop.set_speed(19 * KPH)
      loop.bench.values['WHEEL_SPEEDS'] |= {f'WHL_Spd{w}Val': 18.96875 for w in wheels[:2 * low]}
      self.run_frames(loop, 1)
      self.assertEqual(loop.CI.CC.track_return.active, goes_on)

  def without(self, loop, address):
    frames = loop.bench.frames
    loop.bench.frames = lambda: [f for f in frames() if f.address != address]

  def test_it_goes_by_nothing_older_than_50_ms(self):
    # the rest of the CAN is as ever, and so is canValid
    for address in (SPEEDS, GEAR, MDPS):
      with self.subTest('goes on', address=address):
        loop = self.back_at(14)
        self.without(loop, address)
        for age in range(1, 6 if address != MDPS else 5):  # without 5 torques in a row it is over sooner
          self.run_frames(loop, 1)
          self.assertTrue(loop.CI.CC.track_return.active, age)
        last = loop.CI.CC.angle_gain
        self.run_frames(loop, 1)
        self.assertTrue(loop.cs.canValid)
        self.assert_over(loop, last)
    for address in (SPEEDS, GEAR):
      for frames in (5, 10, 14):
        with self.subTest('begins', address=address, frames=frames):
          loop = self.light(8, frames=frames)
          self.assertFalse(loop.CI.CC.track_return.active)
          self.without(loop, address)
          begun = []
          for _ in range(40):
            self.run_frames(loop, 1)
            begun.append(loop.CI.CC.track_return.active)
          self.assertFalse(any(begun[5:]))

  def test_3_s_are_3_s_when_the_controller_runs_late(self):
    for dt in (10, 12, 25):
      with self.subTest(dt=dt):
        loop = self.light(8)
        rx = loop.rx
        loop.rx = lambda rx=rx, dt=dt: rx(dt=dt * 1_000_000)
        back, began = loop.CI.CC.track_return, None
        for _ in range(500):
          self.request = loop.driver_wheel + 60.
          last = loop.CI.CC.angle_gain
          self.run_frames(loop, 1, come=.03 * dt / 10)
          if back.active and began is None:
            began = loop.bench.t
          if began and not back.active:
            break
        self.assertTrue(CLOCK_NS <= loop.bench.t - began < CLOCK_NS + dt * 1_000_000)
        self.assert_over(loop, last)

  def test_no_arrival_is_heard_at_a_wall(self):
    # the request is at the wheel in the very frame, or from a few before on
    for wall in ('speed', 'clock', 'gear', 'stale'):
      for before in (0, 1, 3):
        with self.subTest(wall=wall, before=before):
          loop = self.back_at(14)
          back = loop.CI.CC.track_return
          n = (back.deadline - loop.bench.t) // 10_000_000 if wall == 'clock' else 60
          for i in range(1, n + 1):
            left = n - i
            if left == 0 and wall == 'speed':
              loop.set_speed(19 * KPH)
            if left == 0 and wall == 'gear':
              loop.bench.values.setdefault(loop.CI.CS.gear_msg_canfd, {})['GEAR'] = 6
            if left == 5 and wall == 'stale':
              self.without(loop, SPEEDS)
            last = loop.CI.CC.angle_gain
            self.request = loop.driver_wheel + (4. if left <= before else 60.)
            self.run_frames(loop, 1, come=.1)
            self.assertEqual(back.active, left > 0)
          self.assert_over(loop, last)
          self.request = loop.driver_wheel + 60.
          self.assertIn(1, [x[1] for x in self.run_frames(loop, 13)])

  def test_a_request_that_only_passes_the_wheel_is_no_arrival(self):
    for frames, there in ((1, False), (4, False), (5, True)):
      loop = self.back_at(8)
      for i in range(frames + 1):
        self.request = loop.driver_wheel + (4. if i < frames else 60.)
        self.run_frames(loop, 1)
      self.assertEqual(loop.CI.CC.track_return.active, not there)

  def test_a_request_that_passes_the_wheel_twice_is_no_arrival(self):
    for side in (1, -1):
      loop = self.back_at(8, side)
      for off in (4., 4., 4., 60., 4., 4., 4., 60.):
        self.request = loop.driver_wheel + side * off
        self.run_frames(loop, 1)
        self.assertTrue(loop.CI.CC.track_return.active)

  def test_only_in_d(self):
    for gear in (0, 6, 7):
      with self.subTest(gear=gear):
        loop = self.back_at(8)
        gears = loop.bench.values.setdefault(loop.CI.CS.gear_msg_canfd, {})
        last, gears['GEAR'] = loop.CI.CC.angle_gain, gear
        self.run_frames(loop, 1)
        self.assert_over(loop, last)
        gears['GEAR'] = 5
        self.assert_ordinary_hold(loop)  # the agreement is gone with it
        loop = self.light(8, frames=12)
        self.assertFalse(loop.CI.CC.track_return.active)
        loop.bench.values.setdefault(loop.CI.CS.gear_msg_canfd, {})['GEAR'] = gear
        self.assertEqual({x[1] for x in self.run_frames(loop, 60)}, {1})

  def test_a_brake_between_two_frames(self):
    # the panda has exited on it: nothing may be sent at level 2, also if the pedal is up again. Under way and in the frames in which it would begin
    for frames in (*range(10, 26), 40, 90):
      with self.subTest(frames=frames):
        loop = self.light(8, frames=frames)
        bench, rest = loop.bench, loop.bench.frames
        pressed = [CanData(*bench.pt.make_can_msg('TCS', E, bench.values['TCS'] | {'DriverBraking': 1}))]
        bench.frames = lambda pressed=pressed, rest=rest: pressed + rest()
        self.run_frames(loop, 1)
        bench.frames = rest
        self.assertFalse(loop.cs.brakePressed)
        self.assertFalse(loop.lib.get_controls_allowed())
        self.run_frames(loop, 3)
        self.assertEqual([x[1:3] for x in loop.log[-4:]], [(1, 1)] * 4)
        self.assertFalse(loop.CI.CC.track_return.active)

  def test_a_brake_between_two_frames_at_a_high_gain(self):
    # a gain that is let down step by step would still be there
    loop = self.coming()
    self.assertGreater(loop.CI.CC.angle_gain, 2 * P.ANGLE_GAIN_STEP_DOWN + P.ANGLE_GAIN_MIN)
    bench, rest = loop.bench, loop.bench.frames
    bench.frames = lambda: [CanData(*bench.pt.make_can_msg('TCS', E, bench.values['TCS'] | {'DriverBraking': 1})), *rest()]
    self.run_frames(loop, 1)
    self.assertEqual((loop.log[-1][1:3], loop.CI.CC.angle_gain), ((1, 1), 0))

  def pull(self, rate, hand, early, kph=8):
    """gain times how far the command is from a wheel that a light hand lets come at `rate` deg/s, over 5 and over 10 s"""
    loop = self.held(kph, off=60.)
    loop.torque = hand
    pulls = []
    with contextlib.nullcontext() if early else mock.patch.object(TrackReturn, 'light', return_value=False):
      for i in range(1000):
        loop.driver_wheel = min(i * rate * .01, 60.)
        cmd, level, gain, wheel = self.run_frames(loop, 1)[0]
        pulls.append(gain / P.ANGLE_GAIN_MAX * abs(cmd - wheel) * .01 if level == 2 else 0.)
    return sum(pulls[:500]), sum(pulls)

  def test_a_hand_that_lets_the_wheel_come_slowly_is_pulled_at_no_harder(self):
    """than by the ordinary hold and its creep"""
    for rate in (0, 1.35, 1.5, 2, 3, 5, 6):
      for hand in (0, -50):
        with self.subTest(rate=rate, hand=hand):
          for early, ever in zip(self.pull(rate, hand, True), self.pull(rate, hand, False), strict=True):
            self.assertLess(early, ever * 1.1)

  def test_the_gain_follows_the_wheel(self):
    """a wheel that comes as fast as the gain lets it has all of it in no time, also one that answers as slowly as 1 in 10 did on the road"""
    for answer in (1 / .06, 6., 3.):  # deg/s for each deg of gain x off
      d = Return(8, 0., 120.)
      gains = []
      for _ in range(120):
        self.assertTrue(d.frame())
        gains.append(d.CC.angle_gain)
        d.wheel += (d.CC.apply_angle_last - d.wheel) * d.CC.angle_gain / P.ANGLE_GAIN_MAX * answer * .01
      self.assertEqual(max(gains), P.ANGLE_GAIN_MAX)
      self.assertEqual(gains, sorted(gains))
    d = Return(8, 0., 120.)  # it comes at 8 deg/s whatever the gain: as much gain as that accounts for, and the least again when it stands
    for _ in range(100):
      d.frame()
      d.wheel += .08
    self.assertAlmostEqual(d.CC.angle_gain / P.ANGLE_GAIN_MAX * AHEAD, 8 * .5, delta=.7)
    for _ in range(12):
      d.frame()
    self.assertEqual(d.CC.angle_gain, P.ANGLE_GAIN_MIN)

  def waiting(self, side=1):
    """on the way back, past the soft start, the wheel still and the request far off: the least gain"""
    loop = self.back_at(8, side)
    self.request = side * 200.
    self.run_frames(loop, 30)
    self.assertTrue(loop.CI.CC.track_return.active)
    self.assertFalse(loop.CI.CC.soft_start)
    self.assertEqual(loop.CI.CC.angle_gain, P.ANGLE_GAIN_MIN)
    return loop

  def coming(self, side=1, n=30):
    """waiting(), and then the wheel comes at 30 deg/s: a gain well over the least one, and it rises"""
    loop = self.waiting(side)
    gains = [x[2] for x in self.run_frames(loop, n, come=.3)]
    self.assertGreater(gains[-1], gains[-2])
    self.assertTrue(loop.CI.CC.track_return.active)
    return loop

  def assert_least(self, loop, n, **kw):
    for x in self.run_frames(loop, n, **kw):
      self.assertEqual(x[1:3], (2, P.ANGLE_GAIN_MIN))
    self.assertTrue(loop.CI.CC.track_return.active)

  def test_the_gain_rises_on_a_new_wheel_angle_only(self):
    for side in (1, -1):
      with self.subTest('one jump, then nothing new', side=side):
        loop = self.waiting(side)
        self.assert_least(loop, 1, come=1.2)
        self.without(loop, MDPS)
        self.assert_least(loop, 4)
      with self.subTest('one jump, then it stands', side=side):
        loop = self.waiting(side)
        self.assert_least(loop, 1, come=1.2)
        self.assert_least(loop, 20)
      with self.subTest('it comes, then nothing new', side=side):
        loop = self.coming(side)
        last = loop.CI.CC.angle_gain
        self.without(loop, MDPS)
        self.assertEqual([x[2] for x in self.run_frames(loop, 4, come=.3)], [last] * 4)
      with self.subTest('one in three is lost', side=side):  # of more the panda would think the MDPS gone
        loop = self.waiting(side)
        self.drop_mdps(loop, lambda i: i % 3 == 2)
        gains = [x[2] for x in self.run_frames(loop, 60, come=.3)]
        self.assertGreater(gains[-1], gains[0] + 40)
        self.assertTrue(all(b <= a for a, b in zip(gains[1::3], gains[2::3], strict=True)))

  def test_a_wheel_that_wobbles_about_one_place_gets_the_least_gain(self):
    for side in (1, -1):
      for swing in (.1, .4, .8):
        for half in (1, 2, 3, 7, 10):  # frames
          with self.subTest(side=side, swing=swing, half=half):
            loop = self.waiting(side)
            place = loop.driver_wheel
            for i in range(40):  # before it counts as still
              loop.driver_wheel = place + swing * (1 if (i + i // 13) // half % 2 else -1)  # out of step with any window now and then
              self.assert_least(loop, 1)

  def test_a_wheel_that_goes_away_gets_the_least_gain(self):
    for side in (1, -1):
      loop = self.waiting(side)
      for _ in range(40):
        loop.driver_wheel -= side * .3
        self.assert_least(loop, 1)
      # and what it comes back over is no new ground
      loop = self.waiting(side)
      for _ in range(10):
        loop.driver_wheel -= side * .5
        self.assert_least(loop, 1)
      self.assert_least(loop, 15, come=.3)

  def test_what_a_request_that_changes_sides_leaves_gives_no_gain(self):
    for side in (1, -1):
      with self.subTest('the wheel stands from then on', side=side):
        loop = self.coming(side, 20)
        before = loop.CI.CC.angle_gain
        self.request = -self.request
        gains = [x[2] for x in self.run_frames(loop, 40)]
        self.assertEqual(gains, sorted(gains, reverse=True))
        self.assertEqual(gains[0], max(before - P.ANGLE_GAIN_STEP_DOWN, P.ANGLE_GAIN_MIN))
        self.assertEqual(gains[-1], P.ANGLE_GAIN_MIN)
      with self.subTest('the wheel comes at once, the command is late', side=side):
        loop = self.coming(side, 20)
        self.request = -self.request
        across = there = 0
        for _ in range(60):
          last = loop.CI.CC.angle_gain
          x = self.run_frames(loop, 1, come=.3)[0]
          behind = (x[0] - x[3]) * -side < 0
          across += behind
          there = 0 if behind else there + 1
          if there <= PACE_FRAMES:
            self.assertEqual(x[2], max(last - P.ANGLE_GAIN_STEP_DOWN, P.ANGLE_GAIN_MIN))
        self.assertGreater(across, 3)
        self.assertGreater(x[2], P.ANGLE_GAIN_MIN)

  def test_a_hand_that_turns_the_wheel_to_the_request_gives_no_gain(self):
    for side in (1, -1):
      for hand in (HELP, 100., 240.):
        with self.subTest('from the beginning', side=side, hand=hand):
          loop = self.waiting(side)
          loop.torque = side * hand
          self.assert_least(loop, 60, come=.3)
          loop.torque = 0.  # what it came by then counts for nothing
          self.assert_least(loop, PACE_FRAMES // 2, come=.3)
        with self.subTest('later', side=side, hand=hand):
          loop = self.coming(side)
          last = loop.CI.CC.angle_gain
          loop.torque = side * hand
          gains = [last, *(x[2] for x in self.run_frames(loop, 40, come=.3))]
          self.assertEqual(gains, sorted(gains, reverse=True))
          self.assertEqual(gains[-1], P.ANGLE_GAIN_MIN)
      loop = self.waiting(side)  # less is the shaking of the wheel
      loop.torque = side * (HELP - 10)
      self.assertGreater(self.run_frames(loop, 30, come=.3)[-1][2], P.ANGLE_GAIN_MIN + 40)

  def test_a_hand_that_swings_as_it_turns_the_wheel_gives_no_gain(self):
    # now and then the newest torque alone says nothing of it, the mean does
    for side in (1, -1):
      loop = self.waiting(side)
      for i in range(HAND_FRAMES + 40):
        loop.torque = side * (20. if i % 2 else 120.)
        self.assert_least(loop, 1, come=0. if i < HAND_FRAMES else .3)

  def test_a_still_wheel_of_the_last_way_back_ends_no_other(self):
    for side in (1, -1):
      for lost in (1, 2, 4):
        with self.subTest(side=side, lost=lost):
          loop = self.light(8, side)
          back = loop.CI.CC.track_return
          self.run_frames(loop, 30)
          self.assertTrue(back.active)
          self.run_frames(loop, P.SOFT_START_FRAMES + STILL)
          self.assertFalse(back.active)  # the wheel stood
          self.request = loop.driver_wheel
          self.run_frames(loop, 2 * P.START_AGREE_FRAMES)  # they agree
          self.request = loop.driver_wheel + side * OFF
          loop.torque = -side * FIRM
          while self.run_frames(loop, 1)[-1][1] == 2:
            pass
          loop.torque = 0.
          while not back.active:
            self.run_frames(loop, 1)
          self.drop_mdps(loop, lambda i, lost=lost: i < lost)
          self.assertEqual({x[1] for x in self.run_frames(loop, P.SOFT_START_FRAMES + STILL // 2)}, {2})
          self.assertTrue(back.active)

  def test_how_far_the_wheel_came_the_last_time_is_no_measure(self):
    for side in (1, -1):
      with self.subTest(side=side):
        loop = self.coming(side)
        back = loop.CI.CC.track_return
        loop.torque = -side * FIRM
        while back.active:
          self.run_frames(loop, 1)
        self.request = loop.driver_wheel
        self.run_frames(loop, P.START_HOLD_MAX_FRAMES + 50)  # they agree
        for _ in range(80):  # and go back together, well behind where it was
          loop.driver_wheel -= side * .5
          self.request = loop.driver_wheel
          self.run_frames(loop, 1)
        self.run_frames(loop, 2 * P.START_AGREE_FRAMES)
        self.request = loop.driver_wheel + side * 200.
        while self.run_frames(loop, 1)[-1][1] == 2:
          pass
        loop.torque = 0.
        while not back.active:
          self.run_frames(loop, 1)
        self.run_frames(loop, P.SOFT_START_FRAMES + 2)
        self.assertGreater(self.run_frames(loop, 30, come=.3)[-1][2], P.ANGLE_GAIN_MIN + 40)
        self.assertTrue(back.active)

  def test_a_torque_away_from_the_request_is_no_help(self):
    # as the sensor reads when the motor turns the wheel
    for side in (1, -1):
      with self.subTest(side=side):
        loop = self.waiting(side)
        loop.torque = -side * (HELP + 20)
        self.assertGreater(self.run_frames(loop, 30, come=.3)[-1][2], P.ANGLE_GAIN_MIN + 40)
        self.assertTrue(loop.CI.CC.track_return.active)

  def test_an_arrival_overrules_no_hand_that_leans_away(self):
    def leans(side, near_from):
      """the frames until the way back is over, the request at the wheel from that frame on"""
      loop = self.back_at(8, side)
      loop.torque = -side * (AGAIN + 20)
      for i in range(HAND_FRAMES + 2):
        self.request = loop.driver_wheel + side * (4. if i >= near_from else 60.)
        self.run_frames(loop, 1)
        if not loop.CI.CC.track_return.active:
          return i, loop.CI.CC.start_held
      self.fail('never over')
    for side in (1, -1):
      with self.subTest(side=side):
        end, held = leans(side, 1000)
        self.assertTrue(held)
        self.assertEqual(leans(side, end - NEAR + 1), (end, True))  # both in the same frame
        self.assertEqual(leans(side, end - NEAR), (end - 1, False))  # there a frame sooner

  def test_an_arrival_takes_new_wheel_angles(self):
    # one near the request, then none at all
    for side in (1, -1):
      for seen in (1, NEAR - 1):
        with self.subTest(side=side, seen=seen):
          loop = self.waiting(side)
          self.request = loop.driver_wheel + side * 4
          self.run_frames(loop, seen)
          self.without(loop, MDPS)
          self.run_frames(loop, 4)
          self.assertTrue(loop.CI.CC.track_return.active)
          last = loop.CI.CC.angle_gain
          self.request = loop.driver_wheel + side * 60
          self.run_frames(loop, 1)
          self.assertFalse(loop.CI.CC.track_return.active)
          self.assertTrue(loop.CI.CC.start_held)
          self.assertLessEqual(loop.CI.CC.angle_gain, last)
    # the same at a command that stands: the wheel near it once, and not seen again
    for seen, there in ((1, False), (NEAR - 1, False), (NEAR, True)):
      back = TrackReturn()
      back.begin(0)
      for i in range(40):
        back.see(True, 0.)
        back.come(i, 60., 40., 55., False)
        self.assertFalse(back.finished())
      for i in range(NEAR + 3):
        back.see(i < seen, 0.)
        back.come(40 + i, 60., 52., 55., False)
      self.assertEqual(back.finished(), there)

  def test_a_wheel_is_still_by_new_wheel_angles(self):
    # with one in three lost it takes half as long again to say so
    loop = self.waiting()
    self.drop_mdps(loop, lambda i: i % 3 == 0)
    back = loop.CI.CC.track_return
    for left in range(STILL - back.still_frames - 1, -1, -1):
      self.assertTrue(back.active)
      self.run_frames(loop, 1 if left % 2 else 2)
    self.assertFalse(back.active)

  def test_a_command_that_only_passes_the_wheel_is_no_arrival(self):
    back = TrackReturn()
    for falls, there in ((0., True), (.1, False), (-.1, False)):
      back.begin(0)
      for i in range(21):
        self.assertFalse(back.finished())
        back.come(i, 60., 52., 55. - (falls if i == 20 else 0.), False)
      for i in range(NEAR - 1):
        self.assertFalse(back.finished())
        back.come(21 + i, 60., 52., 55. - (falls if i % 2 == 0 else 0.), False)
      self.assertEqual(back.finished(), there)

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
    self.drop_mdps(loop, lambda i: i < 5)
    levels = [x[1] for x in self.run_frames(loop, 60)]
    self.assertAlmostEqual(levels.index(2), 5 + HAND_FRAMES, delta=1)
    loop = self.light(frames=15)
    self.drop_mdps(loop, lambda i: i < 8)  # too long: the hold lasts as long as any
    self.assertEqual({x[1] for x in self.run_frames(loop, 200)}, {1})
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
    returns, rises, walls = 0, 0, []
    for seed in range(1000, 1040):
      with self.subTest(seed=seed):
        drive = RandomDrive(seed)
        self.assertIsNone(drive.run(), f'seed {seed}')
        returns += drive.returns
        rises += drive.rises
        walls += drive.walls
    self.assertGreater(returns, 25)
    self.assertGreater(rises, 200)
    self.assertGreater(min(walls.count(w) for w in ('clock', 'speed')), 1, 'it has to come to the walls to say anything of them')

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
    for kph in (5, 10, 14, 17, 18.9):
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
          sent = d.frame()
          self.assertTrue(sent or not d.back.active)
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
    """as slowly as 3 deg/s: until it is on the request or where the command can go, or for the 3 s"""
    for kph, wheel, request in self.cells():
      end = max(min(request, P.ANGLE_LIMITS.STEER_ANGLE_MAX), -P.ANGLE_LIMITS.STEER_ANGLE_MAX)
      for rate in (3., 100.):
        with self.subTest(kph=kph, wheel=wheel, request=request, rate=rate):
          d = Return(kph, float(wheel), float(request))
          self.assertTrue(d.back.active)
          still = frames = 0
          while d.back.active:
            sent = d.frame()
            self.assertTrue(sent or not d.back.active)
            d.follow(rate)
            still, frames = max(still, d.back.still_frames), frames + 1
          if d.CC.start_held:
            self.assertEqual(frames, CLOCK)  # one before this loop, and the one that hands it back
            self.assertGreater(abs(d.wheel - wheel), 8.5 if rate == 3 else 150)  # it had come all the time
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
    for kph in (3, 8, 14, 17, 18.9):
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
            self.run_frames(loop, 5)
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
