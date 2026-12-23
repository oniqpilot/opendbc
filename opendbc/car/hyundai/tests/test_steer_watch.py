"""When the driver is told to steer (steer_watch.py), in the closed loop of test_angle_echo.py: the real car port and panda safety."""
import unittest

from opendbc.car.hyundai.steer_watch import HANDS_FRAMES, HANDS_FRAMES_PAST_LIMIT, STEER_WATCH_FRAMES, SteerWatch
from opendbc.car.hyundai.tests.test_angle_echo import MDPS_TIMEOUT_FRAMES, LossyLoop, turn

DRIVER_TORQUE = 400.


class TestSteerWatch(unittest.TestCase):
  def loop(self, kph, seed=0):
    loop = LossyLoop(kph, seed)
    loop.log.clear()
    return loop

  def run_frames(self, loop, n, request=0., **kw):
    """the frames, counted from 0, on which the alert was on"""
    on = []
    for i in range(n):
      loop.frame(request(i) if callable(request) else request, **{k: v(i) if callable(v) else v for k, v in kw.items()})
      if loop.CI.CC.steer_watch.alert:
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
          self.assertEqual(self.run_frames(loop, 500, request), [])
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
        self.run_frames(loop, 40, sign * 38.)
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
