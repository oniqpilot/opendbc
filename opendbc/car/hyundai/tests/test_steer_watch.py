"""When the driver is told to steer (steer_watch.py), in the closed loop of test_angle_echo.py: the real car port and panda safety."""
import math
import unittest

from opendbc.car.hyundai.steer_release import LIGHT_HAND_FRAMES, SETTLED_FRAMES
from opendbc.car.hyundai.steer_watch import (HANDS_FRAMES, HANDS_FRAMES_PAST_LIMIT, LET_GO_FRAMES, LET_GO_TORQUE_FRAMES,
                                             STEER_WATCH_FRAMES, LetGo, Resting, SteerWatch)
from opendbc.car.hyundai.tests.test_angle_echo import MDPS_TIMEOUT_FRAMES, LossyLoop, turn

DRIVER_TORQUE = 400.
LIGHT_HAND = 200.  # under the threshold of steeringPressed


class TestSteerWatch(unittest.TestCase):
  def loop(self, kph, seed=0):
    loop = LossyLoop(kph, seed)
    loop.log.clear()
    return loop

  def run_frames(self, loop, n, request=0., let_go=True, **kw):
    """the frames, counted from 0, on which the alert was on; let_go=False: for a loss, not for a let-go"""
    on = []
    for i in range(n):
      loop.frame(request(i) if callable(request) else request, **{k: v(i) if callable(v) else v for k, v in kw.items()})
      watch = loop.CI.CC.steer_watch
      if watch.alert and (let_go or not watch.let_go.alert):
        on.append(i)
    return on

  def test_refusals_at_turn_in_then_the_start_hold(self):
    # review r3: 20 km/h, the request goes to 20 deg with the wheel near 0 and the first steering commands are refused. The version
    # then went back to level 1, stayed there in the start check and raised a fault at cycle 36. Now 20 deg steers on after the
    # burst, and 35 deg is what the start check hands back: accepted level 1 right after the refusals
    for request in (20., 35.):
      for burst in (1, 8, 12, 20):
        with self.subTest(request=request, burst=burst):
          loop = self.loop(20)
          self.run_frames(loop, 20, steer=False)
          while loop.frame(0.)[1] != 2:
            pass
          self.run_frames(loop, 30)
          loop.log.clear()
          start = loop.now
          loop.refuse = lambda level, loop=loop, start=start, burst=burst: level == 2 and loop.now - start <= burst
          self.assertEqual(self.run_frames(loop, 500, request, let_go=False), [])
          refused = [i for i, r in enumerate(loop.log) if r[1:3] == (2, 0)]
          held = [i for i, r in enumerate(loop.log) if r[1:3] == (1, 1)]
          self.assertGreaterEqual(len(refused), min(burst, 5))
          if request == 35.:
            self.assertGreater(len(held), STEER_WATCH_FRAMES)  # for longer than the watcher waits
            self.assertGreater(held[0], refused[0])
          else:
            self.assertEqual(held, [])
          self.assertEqual(loop.log[-1][1:3], (2, 1))

  def test_a_long_hold_is_not_a_loss(self):
    # the driver holds the wheel 40 deg from the request: the tracking hold, then the start check, sending accepted level 1
    loop = self.loop(20)
    loop.driver_wheel = 0.
    loop.torque = -LIGHT_HAND  # with no hand at all it is a let-go to tell the driver of
    self.assertEqual(self.run_frames(loop, 300, 40.), [])
    self.assertIn(1, [level for _, level, *_ in loop.log])

  def test_nothing_reaches_the_car(self):
    for kph in (5, 46, 120):
      for how in ('lost', 'refused'):
        with self.subTest(kph=kph, how=how):
          loop = self.loop(kph)
          if how == 'refused':
            loop.refuse = lambda level: True
          on = self.run_frames(loop, 60, lambda i, kph=kph: turn(kph, i), lose=how == 'lost')
          # before the MDPS drops out; the last accepted echo may have been 3 frames old at the first loss
          self.assertLessEqual(on[0], STEER_WATCH_FRAMES)
          self.assertLess(on[0], MDPS_TIMEOUT_FRAMES - 20)

  def test_ends_with_the_loss(self):
    loop = self.loop(46)
    on = self.run_frames(loop, 200, lose=lambda i: i < 40)
    self.assertEqual(on, list(range(on[0], on[-1] + 1)))
    self.assertTrue(40 <= on[-1] <= 46, on[-1])

  def test_short_losses_are_quiet(self):
    for burst in (1, 3, 12, STEER_WATCH_FRAMES - 5):
      with self.subTest(burst=burst):
        self.assertEqual(self.run_frames(self.loop(46), 200, lose=lambda i, burst=burst: i % 100 < burst), [])

  def test_engaging_past_the_panda_limit(self):
    # the wheel past what the panda takes: refused at every angle when the request is near it, held on level 1 when it isn't
    for kph, wheel, requests in ((60, 60., (60., 0.)), (40, 120., (120., 0.)), (15, 200., (0.,))):
      for request in requests:
        with self.subTest(kph=kph, wheel=wheel, request=request):
          loop = self.loop(kph)
          loop.driver_wheel = wheel
          self.run_frames(loop, 30, steer=False)
          self.assertEqual(self.run_frames(loop, 10, request), [])
          self.assertTrue(self.run_frames(loop, 40, request))
          self.assertFalse(any(level == 2 and verdict == 1 for _, level, verdict, *_ in loop.log))

  def test_refused_between_the_two_limits(self):
    # the wheel past openpilot's own angle limit and inside the panda's, after a refusal: every command is cut to openpilot's
    # limit, too far from the wheel, and refused until the wheel is back
    for sign in (-1, 1):
      with self.subTest(sign=sign):
        loop = self.loop(60)
        loop.driver_wheel = sign * 45.  # the limits are 42.8 and 47.7
        self.run_frames(loop, 30, steer=False)
        on = self.run_frames(loop, 80, sign * 45.)
        self.assertTrue(on and on[0] < MDPS_TIMEOUT_FRAMES, on[:1])
        loop.driver_wheel = sign * 38.
        self.run_frames(loop, 40 + SETTLED_FRAMES + LIGHT_HAND_FRAMES, sign * 38.)  # refused for so long that the MDPS let go (steer_release.py)
        self.assertEqual((loop.log[-1][1:3], loop.CI.CC.steer_watch.alert), ((2, 1), False))

  def test_steering_past_175_deg_is_quiet(self):
    # below the lateral limits the panda clamps its baseline to 175 deg, which openpilot sends there: accepted, so it steers
    loop = self.loop(15)
    loop.driver_wheel = 200.
    self.run_frames(loop, 30, steer=False)
    self.assertEqual(self.run_frames(loop, 200, 200.), [])
    self.assertEqual(loop.log[-1][1:3], (2, 1))

  def test_the_driver_steering_is_quiet(self):
    # a tight turn by hand while engaged: the torque comes and goes, less than HANDS_FRAMES_PAST_LIMIT apart
    loop = self.loop(15)
    loop.driver_wheel = 200.
    for _ in range(4):
      loop.torque = DRIVER_TORQUE
      self.assertEqual(self.run_frames(loop, 60, 30.), [])
      loop.torque = 0.
      self.assertEqual(self.run_frames(loop, HANDS_FRAMES_PAST_LIMIT - 10, 30.), [])
    self.assertTrue(self.run_frames(loop, 100, 30.))  # let go for good

  def test_a_touch_only_delays_a_loss(self):
    loop = self.loop(46)
    loop.torque = DRIVER_TORQUE
    self.assertEqual(self.run_frames(loop, 40, lose=True), [])
    loop.torque = 0.
    self.assertLessEqual(self.run_frames(loop, 80, lose=True)[0], HANDS_FRAMES + 10)

  def test_not_asked_to_steer_is_quiet(self):
    loop = self.loop(46)
    self.assertEqual(self.run_frames(loop, 100, steer=False, lose=True), [])
    self.assertLessEqual(self.run_frames(loop, 60, lose=True)[0], STEER_WATCH_FRAMES)  # counted from engaging

  def let_go(self, kph=25, request=80.):
    """openpilot steers a turn and the wheel stays 45 deg short of it: the tracking hold lets go. Gives the loop at that frame."""
    loop = self.loop(kph)
    for i in range(300):
      loop.frame(math.copysign(min(i * .5, abs(request)), request))
    self.assertEqual(loop.log[-1][1], 2)
    loop.driver_wheel = request - math.copysign(45., request)
    for _ in range(100):
      if loop.frame(request)[1] == 1:
        return loop
    self.fail('never let go')

  def test_let_go_with_no_hand_under_15_kph_steers_again(self):
    # before there is anything to tell (track_return.py)
    for sign in (1, -1):
      loop = self.let_go(8, 80. * sign)
      self.assertEqual(self.run_frames(loop, 150, 80. * sign), [])
      self.assertEqual(loop.log[-130][1], 2)

  def test_let_go_with_no_hand_is_told_once(self):
    for kph in (16, 25, 35):
      for sign in (1, -1):
        with self.subTest(kph=kph, sign=sign):
          loop = self.let_go(kph, 80. * sign)
          on = self.run_frames(loop, 150, 80. * sign)
          self.assertEqual(on[0], LET_GO_FRAMES - 1)
          self.assertEqual(on, list(range(on[0], on[-1] + 1)))  # until it steers again or the frames are over, one time
          on = self.run_frames(loop, 200, loop.wheel)  # the request comes back to the wheel: it steers, and says nothing more
          self.assertLess(len(on), 40)
          self.assertEqual(loop.log[-1][1], 2)

  def test_let_go_ends_when_a_hand_comes(self):
    loop = self.let_go()
    self.assertTrue(self.run_frames(loop, 40, 80.))
    loop.torque = DRIVER_TORQUE
    on = self.run_frames(loop, 60, 80.)
    self.assertLess(on[-1], LET_GO_TORQUE_FRAMES)
    loop.torque = 0.
    self.assertEqual(self.run_frames(loop, 60, 80.), [])  # the hand leaves again: the same let-go

  def test_let_go_to_the_driver_is_quiet(self):
    # the driver pushes against the request when it lets go, and is light on the wheel a moment later
    loop = self.loop(25)
    for i in range(300):
      loop.frame(min(i * .5, 80.))
    loop.driver_wheel, loop.torque = 35., -LIGHT_HAND
    while loop.frame(80.)[1] == 2:
      pass
    loop.torque = 0.
    self.assertEqual(self.run_frames(loop, 200, 80.), [])

  def test_let_go_when_not_asked_to_steer_is_quiet(self):
    for how in ('brake', 'standstill', 'disengaged'):
      with self.subTest(how=how):
        loop = self.let_go()
        if how == 'brake':
          loop.bench.values['TCS']['DriverBraking'] = 1
        elif how == 'standstill':
          loop.set_speed(0.)
        self.assertEqual(self.run_frames(loop, 60, 80., steer=how != 'disengaged'), [])

  def test_let_go_ends_when_not_asked_to_steer(self):
    # brake, standstill or disengaging a moment after the let-go, before the notice and while it is on
    for sign in (1, -1):
      for after, told in ((5, False), (40, True)):
        for how in ('brake', 'standstill', 'disengaged'):
          with self.subTest(sign=sign, after=after, how=how):
            loop = self.let_go(request=80. * sign)
            self.assertEqual(bool(self.run_frames(loop, after, 80. * sign)), told)
            self.assertTrue(loop.CI.CC.steer_watch.let_go.waiting or told)
            if how == 'brake':
              loop.bench.values['TCS']['DriverBraking'] = 1
            elif how == 'standstill':
              loop.set_speed(0.)
            self.assertEqual(self.run_frames(loop, 100, 80. * sign, steer=how != 'disengaged'), [])

  def notice(self, until, after, behind=45.):
    """Frames after the let-go on which the notice is on. until, after: the hand's torque before and after it"""
    watch, on = LetGo(), []
    for steering, off, torque, n in ((True, 5., 0., 60), (True, behind, until, 32), (False, behind, after, 100)):
      for i in range(n):
        watch.update(True, steering, off, torque)
        if watch.alert:
          self.assertFalse(steering)
          on.append(i)
    return on

  def test_let_go_with_a_hand_on_the_wheel_is_quiet(self):
    # a hand that was there before the let-go and stays, whichever way it pushes
    for behind in (45., -45.):
      for torque in (300., -300.):
        with self.subTest(behind=behind, torque=torque):
          self.assertEqual(self.notice(torque, torque, behind), [])

  def test_which_way_the_hand_pushed_at_the_let_go(self):
    for sign in (1, -1):
      with self.subTest(sign=sign):
        self.assertTrue(self.notice(200. * sign, 0., 45. * sign))  # it helped openpilot and then left: nobody steers
        self.assertEqual(self.notice(-200. * sign, 0., 45. * sign), [])  # it took the wheel

  def test_let_go_near_the_request_is_quiet(self):
    for sign in (1, -1):
      self.assertEqual(self.notice(0., 0., 28. * sign), [])
      self.assertTrue(self.notice(0., 0., 32. * sign))

  def test_a_held_start_is_quiet(self):
    # nothing was let go: the wheel is 60 deg from the request when openpilot is engaged
    loop = self.loop(25)
    self.run_frames(loop, 30, steer=False)
    loop.driver_wheel = 0.
    self.assertEqual(self.run_frames(loop, 200, 60.), [])
    self.assertEqual({level for _, level, *_ in loop.log}, {1})

  def test_a_start_whose_time_was_up_is_quiet(self):
    # the driver turned the wheel far from the request: 3 s later it steers all the same, and lets go again. Never agreed
    loop = self.loop(20)
    self.run_frames(loop, 30, steer=False)
    loop.driver_wheel = 120.
    self.assertEqual(self.run_frames(loop, 900, 40.), [])
    levels = [level for _, level, *_ in loop.log]
    let_go = next(i for i in range(1, len(levels)) if levels[i - 1:i + 1] == [2, 1])
    self.assertLess(let_go + LET_GO_FRAMES, len(levels) - 50)

  def resting(self, loop, n, request, **kw):
    """the frames on which the quiet line is asked for"""
    on = []
    for i in range(n):
      loop.frame(request, **kw)
      if loop.CI.CC.steer_watch.resting.told:
        on.append(i)
    return on

  def test_resting_is_told_in_a_held_start(self):
    # .5 s without steering, a light hand, the wheel far from the request: where LetGo says nothing. Until it steers; it never touches the alert
    for side in (1, -1):
      loop = self.loop(25)
      self.run_frames(loop, 30, steer=False)
      loop.driver_wheel = 0.
      on = self.resting(loop, 320, 60. * side)
      self.assertAlmostEqual(on[0], 50, delta=2)
      self.assertEqual(on, list(range(on[0], on[-1] + 1)))
      self.assertAlmostEqual(on[-1], 300, delta=3)
      self.assertFalse(loop.CI.CC.steer_watch.alert)

  def test_resting_is_told_when_the_hand_gets_light_later(self):
    # he pushed against the request when it let go, so LetGo stays quiet for the whole hold
    loop = self.loop(25)
    for i in range(300):
      loop.frame(min(i * .5, 80.))
    loop.driver_wheel, loop.torque = 35., -LIGHT_HAND
    while loop.frame(80.)[1] == 2:
      pass
    self.assertEqual(self.resting(loop, 100, 80.), [])
    loop.torque = 0.
    on = self.resting(loop, 100, 80.)
    self.assertLess(on[0], 50 + LET_GO_TORQUE_FRAMES)
    self.assertFalse(loop.CI.CC.steer_watch.alert)
    loop.torque = DRIVER_TORQUE
    self.assertLess(self.resting(loop, 60, 80.)[-1], LET_GO_TORQUE_FRAMES)  # he has the wheel

  def test_resting_ends_when_not_asked_to_steer(self):
    for how in ('brake', 'standstill', 'disengaged'):
      with self.subTest(how=how):
        loop = self.loop(25)
        self.run_frames(loop, 30, steer=False)
        loop.driver_wheel = 0.
        self.assertTrue(self.resting(loop, 100, 60.))
        if how == 'brake':
          loop.bench.values['TCS']['DriverBraking'] = 1
        elif how == 'standstill':
          loop.set_speed(0.)
        self.assertLess(len(self.resting(loop, 60, 60., steer=how != 'disengaged')), 10)  # the wheels still turn for a moment
        self.assertFalse(loop.CI.CC.steer_watch.resting.told)

  def test_resting_thresholds(self):
    def told(frames, behind=45., hand=0., steering=False, wanted=True):
      r = Resting()
      for _ in range(frames):
        r.update(wanted, steering, behind, hand)
      return r.told
    self.assertFalse(told(49))
    for side in (1, -1):
      self.assertTrue(told(50, behind=31. * side))
      self.assertFalse(told(500, behind=30. * side))
      self.assertTrue(told(50, hand=149. * side))
      self.assertFalse(told(500, hand=150. * side))
    self.assertFalse(told(500, steering=True) or told(500, wanted=False))

  def test_resting_can_be_read(self):
    # steering comes .1 s after the words: they stay for a second in all. Later than that they go at once, and a hand or the brake ends them at any time
    for before, after in ((10, 90), (150, 0)):
      r = Resting()
      for _ in range(49 + before):
        r.update(True, False, 45., 0.)
      on = 0
      for _ in range(300):
        r.update(True, True, 45., 0.)
        on += r.told
      self.assertEqual(on, after)
    for wanted, hand in ((False, 0.), (True, 200.)):
      r = Resting()
      for _ in range(60):
        r.update(True, False, 45., 0.)
      r.update(wanted, True, 45., hand)
      self.assertFalse(r.told)

  def test_let_go_told_through_the_shaking(self):
    # the wheel's shaking (12-24 11:25:50: over 250 counts both ways) reads as steeringPressed, and must not keep it quiet
    watch = LetGo()
    shaking = [600. if i // 6 % 2 else -600. for i in range(200)]
    for i, torque in enumerate(shaking[:60]):
      watch.update(True, True, 5. if i < 30 else 40., torque)
    on = []
    for torque in shaking[60:120]:
      watch.update(True, False, 40., torque)
      on.append(watch.alert)
    self.assertEqual(on.index(True), LET_GO_FRAMES - 1)
    self.assertTrue(all(on[LET_GO_FRAMES - 1:]))

  def test_no_command_depends_on_it(self):
    class Mute(SteerWatch):
      def update(self, *args):
        pass
    for kph, lost in ((20, range(40)), (46, range(10, 90)), (80, ())):
      with self.subTest(kph=kph):
        logs = []
        for watch in (SteerWatch, Mute):
          loop = self.loop(kph)
          loop.CI.CC.steer_watch = watch()
          self.run_frames(loop, 300, lambda i, kph=kph: turn(kph, i), lose=lambda i, lost=lost: i in lost)
          logs.append((loop.log, loop.camera))
        self.assertEqual(*logs)


if __name__ == '__main__':
  unittest.main()
