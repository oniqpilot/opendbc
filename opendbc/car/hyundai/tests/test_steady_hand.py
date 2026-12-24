"""A hand told from the wheel's shaking (steady_hand.py), through the car port, the controller and the panda's safety code."""
import json
import os
import random
import unittest

from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.steady_hand import SteadyHand
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import LFA_ALT, Loop, lfa_alt_fields, only
from opendbc.car.hyundai.values import CarControllerParams

THRESHOLD = 250
FULL, LEAST = CarControllerParams.ANGLE_GAIN_MAX, CarControllerParams.ANGLE_GAIN_MIN
FALL = 12  # frames from full authority to the least

# The torque sensor at 100 Hz from drives with 1.0.25 and 1.0.26. release: the car let go mid-turn (the authority fell under
# half at that frame); at 12:10:31 the touch sensor read no hand when it began. grab: the driver takes the wheel; of the
# recorded grabs, the one the request filter (openpilot oniq/steer_smooth.py) answers latest. torque_with_filter is a
# model's estimate of the same moment with that filter on.
with open(os.path.join(os.path.dirname(__file__), 'data', 'steady_hand.json')) as f:
  RECORDED = json.load(f)
RELEASES = {'release 2026-12-24 11:25:50': 140, 'release 2026-12-24 12:10:31': 140,
            'release 2026-12-24 12:10:32': 200,  # the narrowest: the authority dips to 52 %
            'release 2026-12-23 13:14:08': 260}
GRAB = RECORDED['grab 2026-12-20 14:05:03']


def by_today(torques):
  cs = CarState.__new__(CarState)
  cs.steering_pressed_cnt = 0
  return [cs.update_steering_pressed(abs(t) > THRESHOLD, 5) for t in torques]


def by_steady_hand(torques):
  hand = SteadyHand(THRESHOLD)
  return [hand.update(t) for t in torques]


def drive(torques, on, lost_from=None):
  """The authority sent on each frame while steering at full authority. From frame lost_from the MDPS sends nothing."""
  loop = Loop()
  loop.set_speed(8.)
  for _ in range(10):
    loop.step()
  loop.CI.CC.steady_hand.enabled = on
  loop.engage()
  loop.start_steering()
  gains = []
  for i, torque in enumerate(torques):
    if i == lost_from:
      frames = loop.bench.frames
      loop.bench.frames = lambda frames=frames: [f for f in frames() if f.address != 0xEA]
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = torque
    _, _, dat, allowed = only(loop.step(enabled=True, lat_active=True, angle=loop.measured()), LFA_ALT)
    if lost_from is None:
      assert allowed
    gains.append(lfa_alt_fields(dat)['gain'])
  return gains


class TestSteadyHand(unittest.TestCase):
  def test_recorded_releases(self):
    for name, at in RELEASES.items():
      for torque in ('torque', 'torque_with_filter'):
        with self.subTest(name, torque=torque):
          gains = drive(RECORDED[name][torque], on=True)
          self.assertGreaterEqual(min(gains[at - 40:at + 10]), FULL / 2)
      with self.subTest(name, on=False):
        self.assertLess(min(drive(RECORDED[name]['torque'], on=False)[at - 5:at + 10]), FULL / 2)

  def test_recorded_grab(self):
    before = drive(GRAB['torque'], on=False)
    self.assertEqual(before, drive(GRAB['torque'], on=True))
    self.assertEqual(LEAST, min(before))

    def pressed_at(torque):  # the grab begins at frame 150; before it the hand comes and goes
      return 145 + by_steady_hand(torque)[145:].index(True)
    self.assertEqual(150, pressed_at(GRAB['torque']))
    self.assertEqual(150, 145 + by_today(GRAB['torque'])[145:].index(True))
    self.assertEqual(155, pressed_at(GRAB['torque_with_filter']))  # 0.05 s, accepted 2026-12-24

  def test_steady_hand_for_half_a_second(self):
    for torque in (251, 300, 600, -251, -300, -600):
      with self.subTest(torque=torque):
        torques = [0] * 20 + [torque] * 50 + [0] * 80
        gains = drive(torques, on=True)
        self.assertEqual(drive(torques, on=False), gains)
        self.assertEqual(LEAST, gains[20 + 6 + FALL])
        self.assertEqual({LEAST}, set(gains[38:70]))
        self.assertEqual(FULL, gains[-1])

  def test_steady_hand_against_the_shaking(self):
    # a hand on top of the recorded shaking, at each moment of it: flagged within 0.2 s and kept most of the time
    shaking = RECORDED['release 2026-12-24 11:25:50']['torque'][100:140]
    for push in (400, 700, 1000, -400, -700, -1000):
      for start in range(len(shaking)):
        turned = shaking[start:] + shaking[:start]
        torques = [t + push for t in (turned * 2)[:50]]
        flags = by_steady_hand(turned + torques)[len(turned):]
        self.assertIn(True, flags[:20], (push, start))
        self.assertGreater(sum(flags), 25, (push, start))

  def test_a_reading_the_other_way_empties_the_count(self):
    # seven frames one way are a hand; one the other way, and it has to begin again, so the authority comes back in between
    for side in (1, -1):
      with self.subTest(side=side):
        torques = ([300 * side] * 7 + [-300 * side]) * 30
        self.assertFalse(any(all(by_steady_hand(torques)[i:i + 8]) for i in range(100, len(torques) - 8)))
        self.assertGreaterEqual(max(drive(torques, on=True)[-24:]), LEAST + 5 * 4)

  def test_one_way_torque_is_todays_answer(self):
    rng = random.Random(1)
    for side in (1, -1):
      torques = []
      while len(torques) < 20000:
        torques += [side * rng.randint(0, 600)] * rng.randint(1, 12)
        torques += [-side * rng.randint(0, THRESHOLD)] * rng.randint(0, 6)  # the other way, but never past the threshold
      self.assertEqual(by_today(torques), by_steady_hand(torques))

  def test_sensor_lost(self):
    # the torque stays at its last reading. Whatever the wheel did before, the answer becomes today's within the count's 11 frames,
    # or once the change of side is forgotten
    for lost_at in range(100, 140):
      torques = RECORDED['release 2026-12-24 11:25:50']['torque'][:lost_at]
      torques += [torques[-1]] * 60
      today, steady = by_today(torques), by_steady_hand(torques)
      self.assertEqual(today[lost_at + 11:], steady[lost_at + 11:], lost_at)
    for last in (0, 400):  # the message itself gone, in the loop
      with self.subTest(last=last):
        torques = [0] * 10 + [last] * 80
        self.assertEqual(drive(torques, on=False, lost_from=12), drive(torques, on=True, lost_from=12))

  def test_off_is_steering_pressed(self):
    torques = RECORDED['release 2026-12-23 13:14:08']['torque']
    gains = drive(torques, on=False)
    pressed = by_today(torques)
    expected = [FULL]
    for p in pressed:
      expected.append(max(expected[-1] - 20, LEAST) if p else min(expected[-1] + 4, FULL))
    self.assertEqual(expected[1:], gains)


if __name__ == "__main__":
  unittest.main()
