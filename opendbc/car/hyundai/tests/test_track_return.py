"""A tracking hold that ends early once the driver's hand is light (track_return.py), in the closed loop of test_angle_echo.py: the real car port and panda
safety."""
import math
import unittest
from unittest import mock

from opendbc.car.hyundai.carcontroller import get_safety_CP
from opendbc.car.hyundai.tests.test_angle_echo import LossyLoop
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import KPH, MDPS
from opendbc.car.hyundai.values import CarControllerParams as P
from opendbc.car.lateral import get_max_angle_delta_vm
from opendbc.car.vehicle_model import VehicleModel

# the accepted rule, written out rather than read from track_return.py, so a changed constant fails here
LIGHT, LEAN, AGAIN, AHEAD, JERK, HAND_FRAMES, HOLD_FRAMES, SPEED_KPH = 150, 75, 150, 20., .5, 30, 20, 15
FIRM = 200.  # leans against the request, under the threshold of steeringPressed
OFF = 45.  # deg the wheel is held from the request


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
    # a hand that holds the wheel still so lightly that the torque does not tell, or none that is read: half a second after the gain begins to grow, and from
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
          self.assertLess(stop, P.SOFT_START_FRAMES + 50 + 20)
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
    loop.set_speed(30 * KPH)
    self.run_frames(loop, 20)  # the speed the port reads settles
    loop.driver_wheel = None
    log = self.run_frames(loop, 60)
    self.assertEqual({x[1] for x in log}, {2})
    steps = [abs(b[0] - a[0]) for a, b in zip(log, log[1:], strict=False) if abs(self.request - b[3]) > 5]
    self.assertTrue(steps)
    self.assertLess(max(steps), .35)  # 1.1 at the usual rate

  def test_which_way_the_light_hand_leans(self):
    for side in (1, -1):
      for lean, ends in ((-LEAN - 10, False), (-LEAN + 10, True), (LIGHT - 10, True), (LIGHT + 10, False)):
        with self.subTest(side=side, lean=lean):
          loop = self.held(8, side, firm=math.copysign(FIRM, -lean))  # firm the same way before, so that the mean does not pass through a light hand
          loop.torque = side * lean
          self.assertEqual(2 in {x[1] for x in self.run_frames(loop, 100)}, ends)

  def test_a_hand_that_comes_back_gets_the_wheel(self):
    # with the command so close to the wheel the tracking hold cannot see it held: the hand alone tells. And once more when it is light again
    for side in (1, -1):
      for firm in (AGAIN + 20, 240., 600.):
        for after in (5, 30, 60):
          with self.subTest(side=side, firm=firm, after=after):
            loop = self.held(8, side)
            loop.torque = 0.
            self.assertEqual(self.run_frames(loop, HAND_FRAMES + after, come=.04)[-1][1], 2)
            for _ in range(2):
              loop.torque = -side * firm
              log = self.run_frames(loop, HAND_FRAMES + 15, come=.04)
              self.assertEqual(log[-1][1], 1)
              self.assertEqual({x[1] for x in self.run_frames(loop, 100)}, {1})
              loop.torque = 0.
              self.assertEqual(self.run_frames(loop, HAND_FRAMES + 10)[-1][1], 2)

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
        loop.torque = 0.
        self.assertIn(2, {x[1] for x in self.run_frames(loop, HAND_FRAMES + 10, come=.1)})  # seen again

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
          self.assertLess(next(i for i, x in enumerate(log) if i > first and x[1] == 1) - first, P.SOFT_START_FRAMES + 50 + 20)
          self.assertFalse(loop.CI.CC.track_return.active)
          self.assertEqual({x[1] for x in log[first + 105:]}, {1})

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
        self.assertIn(1, {x[1] for x in self.run_frames(loop, P.SOFT_START_FRAMES + 50 + 25)})
        self.assertFalse(loop.CI.CC.track_return.active)

  def test_a_wheel_that_passes_the_limit_on_the_way_back(self):
    loop = self.light(side=-1, frames=45)
    self.assertTrue(loop.CI.CC.track_return.active)
    loop.driver_wheel = 190.
    self.run_frames(loop, 1)
    self.assertFalse(loop.CI.CC.track_return.active)
    self.assertEqual({x[1] for x in self.run_frames(loop, 100)[15:]}, {1})

  def test_the_jerk_holds_at_every_speed_of_the_way_back(self):
    vm = VehicleModel(get_safety_CP())
    loop = self.light(14, frames=30)
    self.assertTrue(loop.CI.CC.track_return.active)
    for i in range(720):
      loop.set_speed((14 + i * .05) * KPH)
      self.run_frames(loop, 1, come=.027)
    self.request = 120.
    self.run_frames(loop, 10, come=.15)
    self.assertTrue(loop.CI.CC.track_return.active)
    log = self.run_frames(loop, 31, come=.15)  # the command is still clear of the sideways acceleration limit
    allowed = get_max_angle_delta_vm(loop.cs.vEgoRaw, vm, loop.CI.CC.params) * JERK / P.ANGLE_LIMITS.MAX_LATERAL_JERK
    self.assertLess(allowed, .09)
    self.assertLessEqual(abs(log[-1][0] - log[0][0]), 30 * allowed + .1)  # a command is a whole .1 deg
    self.assertGreater(abs(log[-1][0] - log[0][0]), 30 * allowed * .9)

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
