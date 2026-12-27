"""The camera's bare hands-off chime on the cluster: the car port, the controller, the panda's rule and the camera in one loop
(test_hyundai_ioniq9_controller.py). No copy may be refused: the cluster would lose that frame."""
import random
import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hands_chime import CARS_MAX_AGE_NS, MAX_GAP_NS, MS, TAIL_FRAMES, TOUCH_FRAMES, TOUCH_HOLD_FRAMES, HandsChime, WheelTouch
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_SOUNDS_2, _field
from opendbc.car.hyundai.tests import test_hyundai_ioniq9_controller as controller
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import CAM, E
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop, VisualAlert, cluster_prompts
from opendbc.car.hyundai.values import Buttons
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_hands_chime import hod

TOUCH = 0x2AF
QUIET = controller.TestIoniq9ClusterCopy.QUIET
RED = QUIET | {"ALERTS_2": 2, "SOUNDS_2": 3}
CHIME = QUIET | {"SOUNDS_2": 3}


class ChimeLoop(Loop):
  """Loop with the wheel's touch sensor (0x2AF, 10 Hz) and the camera's 0x162. stalled: openpilot reads and sends nothing, the panda goes on"""

  def __init__(self, alpha_long=True, watched=False):
    libsafety_py.libsafety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_WATCHED_CHIME if watched else 0)
    super().__init__(alpha_long=alpha_long)
    self.touch: int | None = 0
    self.counter, self.flip, self.counter_step = 0, None, 1
    self.cars: dict | None = {}
    self.stalled, self.waiting = False, []
    self.cluster_values = dict(QUIET)
    frames, update = self.bench.frames, self.CI.update

    def with_touch():
      out = frames()
      if self.cars is not None and self.bench.counter % 5 == 0:
        out.append(CanData(0x162, bytes(self.bench.pt.make_can_msg("CCNC_0x162", CAM, self.cars)[1]), CAM))
      if self.touch is not None and self.bench.counter % 10 == 3:
        self.counter = (self.counter + self.counter_step) % 15
        out.append(CanData(TOUCH, hod(self.counter, self.touch, self.flip), E))
      return out

    def delayed(batches):
      self.waiting += batches
      if self.stalled:
        return self.cs
      batches, self.waiting = self.waiting, []
      return update(batches)
    self.bench.frames, self.CI.update = with_touch, delayed
    lib = self.lib

    class Lib:
      """the RX hook runs the rx_tx hook too, as the panda does (fdcan.h)"""
      def __getattr__(_, name):
        return getattr(lib, name)

      def safety_rx_hook(_, pkt):
        ret = lib.safety_rx_hook(pkt)
        if pkt.addr == TOUCH:
          assert not lib.safety_rx_tx_hook(pkt, libsafety_py.ffi.new("CANPacket_t *"))
        return ret
    self.lib = Lib()

  def step(self, *args, **kw):
    if self.stalled:
      self.rx()
      return []
    return super().step(*args, **kw)


class ChimeTest(unittest.TestCase):
  alpha_long = True

  def tearDown(self):
    libsafety_py.libsafety.set_alternative_experience(0)

  def start(self, touch=0, watched=False, alpha_long=True, cars=()):
    self.loop = ChimeLoop(alpha_long, watched)
    self.loop.cars = None if cars is None else {}
    self.loop.touch = touch
    self.loop.set_speed(15.)
    self.alpha_long = alpha_long
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()

  def run_frames(self, values, n, **kw):
    """n camera frames of these values: SOUNDS_2 of each as the cluster gets it, and whether the screen should say why"""
    self.loop.cluster_values = dict(values)
    kw = dict(enabled=True, long_active=self.alpha_long, lat_active=True, angle=self.loop.measured()) | kw
    start, self.said = len(self.loop.cluster), []
    for _ in range(n * 5):
      self.loop.step(**kw)
      self.said.append(self.loop.CI.CC.hands_chime_sounds)
    self.assertEqual([], self.loop.refused)
    self.got = [d for _, d in self.loop.cluster[start:]]
    return [_field(d, CLUSTER_SOUNDS_2) for d in self.got]


class TestHandsChimePort(ChimeTest):
  def red(self, n=20, **kw):
    self.assertEqual({0}, set(self.run_frames(RED, n, **kw)))

  def test_no_hand_it_sounds_and_the_screen_says_why(self):
    for alpha_long in (True, False):
      self.start(alpha_long=alpha_long)
      self.red()
      self.assertEqual({False}, set(self.said))  # the red prompt and its chime are hidden as before
      self.assertEqual([3] * 40, self.run_frames(CHIME, 40))
      self.assertEqual({True}, set(self.said[5:]))
      self.assertEqual({0}, {cluster_prompts(d)["alerts_2"] for d in self.got})
      self.assertEqual({0}, set(self.run_frames(QUIET, 5)))
      self.assertEqual({False}, set(self.said[5:]))

  def test_a_hand_silences_it(self):
    for alpha_long in (True, False):
      for state in (1, 2, 3, 4):
        self.start(state, alpha_long=alpha_long)
        self.red()
        self.assertEqual([0] * 40, self.run_frames(CHIME, 40))
        self.assertEqual({False}, set(self.said))

  def test_a_hand_that_comes_and_goes(self):
    self.start()
    self.red()
    self.run_frames(CHIME, 10)
    self.loop.touch = 1
    got = self.run_frames(CHIME, 20)
    self.assertEqual(sorted(got, reverse=True), got)
    self.assertIn(got.index(0), range(4, 8))  # 3 frames of the sensor: 0.2 to 0.35 s
    self.assertEqual(self.said, sorted(self.said, reverse=True))
    # short losses keep it silent, a real one brings it back
    for _ in range(4):
      self.loop.touch = 0
      self.assertEqual({0}, set(self.run_frames(CHIME, 2 * TOUCH_HOLD_FRAMES)))
      self.loop.touch = 3
      self.assertEqual({0}, set(self.run_frames(CHIME, 2)))
    self.loop.touch = 0
    got = self.run_frames(CHIME, 20)
    self.assertEqual(sorted(got), got)
    self.assertIn(got.index(3), range(2 * TOUCH_HOLD_FRAMES, 2 * TOUCH_HOLD_FRAMES + 3))
    # a flicker is no hand
    for _ in range(5):
      self.loop.touch = 1
      self.run_frames(CHIME, 2 * TOUCH_FRAMES - 2)
      self.loop.touch = 0
      self.assertEqual({3}, set(self.run_frames(CHIME, 4)))

  def test_watched_driver(self):
    # rule A: the panda's opt-in and card's word, each time. The opt-in alone changes nothing
    self.start(watched=True)
    self.red()
    self.assertEqual({3}, set(self.run_frames(CHIME, 10)))
    self.loop.CI.CC.driver_attentive = True
    self.assertEqual([0] * 20, self.run_frames(CHIME, 20)[-20:])
    self.assertEqual({False}, set(self.said))
    self.loop.CI.CC.driver_attentive = False
    self.assertEqual({3}, set(self.run_frames(CHIME, 10)))
    self.loop.touch = 1  # B beside it
    self.assertEqual({0}, set(self.run_frames(CHIME, 20)[8:]))

  def test_the_limit(self):
    self.start(1)
    self.red()
    got = self.run_frames(CHIME, TAIL_FRAMES + 40)
    self.assertEqual([0] * TAIL_FRAMES + [3] * 40, got)
    self.assertEqual({False}, set(self.said))  # a hand is there: the text would be wrong

  def test_nothing_beside_a_warning(self):
    others = [("ALERTS_1", 11), ("ALERTS_3", 14), ("ALERTS_4", 145), ("ALERTS_5", 1), ("ALERTS_5", 4), ("SOUNDS_1", 1), ("SOUNDS_3", 1),
              ("SOUNDS_4", 1), ("FCA_ICON", 1), ("FCA_ALT_ICON", 1), ("FCA_IMAGE", 2), ("BCA_LEFT", 2), ("BCA_RIGHT", 2),
              ("LCA_LEFT_ARROW", 1), ("LCA_RIGHT_ARROW", 1)]
    self.start(1)
    for field, value in others:
      with self.subTest(field, value=value):
        self.red(5)
        self.assertEqual({0}, set(self.run_frames(CHIME, 5)))
        self.assertEqual({3}, set(self.run_frames(CHIME | {field: value}, 3)))
        self.assertFalse(any(self.said[5:]))
        for dat in self.got:
          kept = {name: _field(dat, bits) for name, bits in (("ALERTS_1", (128, 6)), ("ALERTS_3", (139, 5)), ("FCA_ICON", (24, 3)))}
          self.assertEqual({name: value if name == field else 0 for name in kept}, kept)
        self.assertEqual({3}, set(self.run_frames(CHIME, 5)))  # from there on it is that warning's
        self.run_frames(QUIET, 3)
    # a lane departure: its frames sound, the chime after it is the hands chime again
    for sign in ({"LANELINE_LEFT": 4}, {"LANELINE_RIGHT": 4}, {"SOUNDS_4": 2}):
      self.start(1)
      self.red(5)
      self.assertEqual({0}, set(self.run_frames(CHIME, 5)))
      self.assertEqual({3}, set(self.run_frames(CHIME | sign, 6)))
      self.assertEqual({0}, set(self.run_frames(CHIME, 5)))
    # a fault or a shaking wheel in the other cluster frame
    for cars in ({"FAULT_LFA": 1}, {"VIBRATE": 1}, None):
      self.start(1, cars=cars and {})
      self.red(5)
      self.loop.cars = cars
      self.assertEqual({3}, set(self.run_frames(CHIME, 10)[2:]))

  def test_the_scc_hold_prompt(self):
    self.start(1)
    self.red(5)
    self.assertEqual({0}, set(self.run_frames(CHIME | {"ALERTS_5": 5}, 10)))
    self.assertEqual({3}, set(self.run_frames(CHIME | {"ALERTS_5": 5}, 10, long_active=False)[2:]))  # it stays on the gas: so does this
    self.assertEqual({0}, set(self.run_frames(CHIME, 10)[2:]))

  def test_without_red_before(self):
    self.start(1)
    self.assertEqual({3}, set(self.run_frames(CHIME, 20)))
    self.assertEqual({False}, set(self.said))
    self.run_frames(QUIET, 2)
    self.run_frames(QUIET | {"ALERTS_2": 1, "SOUNDS_2": 3}, 5)
    self.assertEqual({3}, set(self.run_frames(CHIME, 20)))
    self.assertEqual({6}, set(self.run_frames(QUIET | {"SOUNDS_2": 6}, 5)))

  def test_ends_with_the_engagement(self):
    # openpilot off, its own prompt for hands, or its monitoring dead: the camera's chime
    self.start(1)
    self.red()
    self.run_frames(CHIME, 5)
    self.assertEqual({3}, set(self.run_frames(CHIME, 5, visual_alert=VisualAlert.steerRequired)))
    self.assertEqual({0}, set(self.run_frames(CHIME, 5)))
    self.loop.CI.CC.driver_watched = False
    self.assertEqual({3}, set(self.run_frames(CHIME, 5)))
    self.loop.CI.CC.driver_watched = True
    self.run_frames(CHIME, 5)
    self.loop.bench.values["TCS"]["DriverBraking"] = 1
    self.assertEqual({3}, set(self.run_frames(CHIME, 10)))
    self.assertEqual({False}, set(self.said))
    self.assertEqual({3}, set(self.run_frames(CHIME, 10, enabled=False, long_active=False, lat_active=False)))
    # and on again within the same chime: silent again
    self.loop.bench.values["TCS"]["DriverBraking"] = 0
    self.loop.engage()
    self.assertEqual({0}, set(self.run_frames(CHIME, 10)[1:]))
    # CANCEL, seen before CC knows
    self.loop.bench.values["CRUISE_BUTTONS"]["CRUISE_BUTTONS"] = Buttons.CANCEL
    self.assertEqual([3], self.run_frames(CHIME, 1))
    self.assertEqual({3}, set(self.run_frames(CHIME, 4, enabled=False, long_active=False, lat_active=False)))

  def test_openpilot_stalls(self):
    # it reads everything later, several frames at a time, each with its own time: the camera's run goes on. Of several sensor frames
    # it knows only the last, so the hand starts over
    for stall in (4, 9, 13, 30):
      with self.subTest(stall):
        self.start(1)
        self.red()
        self.run_frames(CHIME, 10)
        self.loop.stalled = True
        for _ in range(stall):
          self.loop.step()
        self.loop.stalled = False
        self.assertEqual({0}, set(self.run_frames(CHIME, 20)[0 if stall == 4 else 9:]))

  def test_random_streams(self):
    # whatever the camera, the sensor and openpilot do, no copy is refused: the panda has its rule for itself
    rng, silent = random.Random(3), 0
    for watched in (False, True):
      self.start(watched=watched)
      for _ in range(500):
        roll = rng.random()
        other = {rng.choice(("ALERTS_1", "ALERTS_3", "SOUNDS_1", "BCA_LEFT")): 1}
        values = RED if roll < .25 else CHIME if roll < .9 else QUIET if roll < .93 else CHIME | other
        if rng.random() < .3:
          self.loop.touch = rng.choice((0, 0, 1, 3, 1, 5, None))
        self.loop.flip = rng.randrange(64) if rng.random() < .03 else None
        self.loop.counter_step = 2 if rng.random() < .03 else 1
        self.loop.CI.CC.driver_attentive = watched and rng.random() < .5
        self.loop.stalled = False
        if rng.random() < .1:
          self.loop.stalled = True
          for _ in range(rng.randrange(1, 14)):
            self.loop.step()
          self.loop.stalled = False
        got = self.run_frames(values, rng.randrange(1, 8), visual_alert=VisualAlert.steerRequired if rng.random() < .05 else None)
        silent += values is CHIME and got.count(0)
    self.assertGreater(silent, 300)


class TestRules(unittest.TestCase):
  """hands_chime.py alone"""
  def frames(self, chime, *frames, dt=50 * MS):
    """(ALERTS_2, SOUNDS_2, more) of camera frames, one update each"""
    for a2, s2, *more in frames:
      self.n, self.t = (self.n + 1) % 256, self.t + dt
      values = {"ALERTS_2": a2, "SOUNDS_2": s2, "COUNTER": self.n, **(more[0] if more else {})}
      chime.update({name: [values.get(name, 0)] for name in self.NAMES}, [self.t], False, self.t)
    return chime.hidden(True), chime.sounds(self.t)

  NAMES = [f"ALERTS_{i}" for i in range(1, 6)] + [f"SOUNDS_{i}" for i in range(1, 5)] + \
    ["COUNTER", "FCA_ICON", "FCA_ALT_ICON", "FCA_IMAGE", "BCA_LEFT", "BCA_RIGHT", "LCA_LEFT_ARROW", "LCA_RIGHT_ARROW", "LANELINE_LEFT",
     "LANELINE_RIGHT"]

  def setUp(self):
    self.n, self.t = 250, 10 ** 12

  def test_run(self):
    for case, want in ((((2, 3), (0, 3)), True), (((0, 3),), False), (((2, 3), (0, 0), (0, 3)), False), (((2, 0), (0, 3)), False),
                       (((1, 3), (0, 3)), False), (((2, 3), (1, 3), (0, 3)), False), (((2, 3), (0, 3)) * 5, True), (((2, 3),), False),
                       (((2, 3, {"ALERTS_3": 1}), (0, 3)), False), (((2, 3), (0, 3, {"ALERTS_5": 5})), True)):
      self.assertEqual((want, want), self.frames(HandsChime(), *case), case)

  def test_gaps(self):
    for dt, want in ((MAX_GAP_NS - 1, True), (MAX_GAP_NS, False)):
      chime = HandsChime()
      self.frames(chime, (2, 3), (0, 3))
      self.assertEqual(want, self.frames(chime, (0, 3), dt=dt)[0])
      self.assertEqual(want, self.frames(chime, (0, 3))[0])
      self.assertEqual(want, chime.sounds(self.t + dt) and want)
    chime = HandsChime()
    self.frames(chime, (2, 3), (0, 3))
    self.assertFalse(chime.sounds(self.t + MAX_GAP_NS))
    self.n += 1  # a frame openpilot never saw, or one with a bad checksum
    self.assertEqual((False, False), self.frames(chime, (0, 3)))

  def test_several_frames_at_once(self):
    for between, want in ((3, True), (0, False)):
      chime = HandsChime()
      self.frames(chime, (2, 3))
      cam = {name: [0, 0, 0] for name in self.NAMES} | {"SOUNDS_2": [3, between, 3], "COUNTER": [252, 253, 254]}
      chime.update(cam, [self.t + i * 50 * MS for i in (1, 2, 3)], False, self.t)
      self.assertEqual(want, chime.hidden(True))
      self.assertEqual(3 if want else 0, chime.frames)

  def test_a_fault_ends_it(self):
    chime = HandsChime()
    self.frames(chime, (2, 3), (0, 3))
    chime.update({name: [0] for name in self.NAMES} | {"SOUNDS_2": [3], "COUNTER": [253]}, [self.t + 50 * MS], True, self.t)
    self.assertEqual((False, False), (chime.hidden(True), chime.sounds(self.t)))

  def test_a_missing_other_frame_ends_it(self):
    # CCNC_0x162 carries the wheel shake and the faults: when it stops coming, its last word no longer counts
    for age, want in ((CARS_MAX_AGE_NS - 1, True), (CARS_MAX_AGE_NS, False)):
      chime = HandsChime()
      self.frames(chime, (2, 3), (0, 3))
      self.n, self.t = (self.n + 1) % 256, self.t + 50 * MS
      chime.update({name: [0] for name in self.NAMES} | {"SOUNDS_2": [3], "COUNTER": [self.n]}, [self.t], False, self.t - age)
      self.assertEqual((want, want), (chime.hidden(True), chime.sounds(self.t)))

  def test_a_lane_departure_sounds_and_the_run_goes_on(self):
    for sign in ({"LANELINE_LEFT": 4}, {"LANELINE_RIGHT": 4}, {"SOUNDS_4": 2}):
      chime = HandsChime()
      self.assertEqual((False, True), self.frames(chime, (2, 3), (0, 3), (0, 3, sign)), sign)
      self.assertEqual((True, True), self.frames(chime, (0, 3)), sign)
      self.assertEqual((True, True), self.frames(HandsChime(), (2, 3, sign), (0, 3)), sign)  # beside the red text, as before
    for line in (1, 2, 6):  # hidden, white, green
      self.assertEqual((True, True), self.frames(HandsChime(), (2, 3), (0, 3, {"LANELINE_LEFT": line, "LANELINE_RIGHT": line})))

  def test_touch(self):
    t = 10 ** 12

    def feed(touch, *states, t=t, first=0):
      for i, state in enumerate(states):
        touch.update(hod((first + i) % 15, state), 1, t + i * 100 * MS)
      return touch.held(t + (len(states) - 1) * 100 * MS)
    for states, want in (((1, 1, 1), True), ((1, 1), False), ((1, 1, 0, 1, 1), False), ((1, 1, 1, 0, 0, 0), True), ((1, 1, 1, 0, 0, 0, 0), False),
                         ((1, 1, 1, 0, 0, 0, 1, 0, 0, 0), True), ((1, 3, 4), True), ((5, 6, 7), False), ((1,) * 40, True), ((1, 1, 1, 5, 6, 7, 0), False)):
      self.assertEqual(want, feed(WheelTouch(), *states), states)
    touch = WheelTouch()
    self.assertFalse(touch.held(0))
    feed(touch, 1, 1, 1)
    last = t + 200 * MS
    self.assertTrue(touch.held(last + 200 * MS - 1))
    self.assertFalse(touch.held(last + 200 * MS))
    touch.update(b"", 0, 0)  # nothing new
    self.assertTrue(touch.held(last))
    for dat, new, when in ((hod(3, 1), 2, 100), (hod(3, 1), 1, 200), (hod(4, 1), 1, 100), (hod(2, 1), 1, 100), (hod(3, 1, flip=20), 1, 100),
                           (hod(3, 1)[:7], 1, 100), (hod(3, 1) + bytes(1), 1, 100)):
      touch = WheelTouch()
      feed(touch, 1, 1, 1)
      touch.update(dat, new, last + when * MS)
      self.assertFalse(touch.held(last + when * MS), (dat, new, when))
    touch = WheelTouch()
    feed(touch, 1, 1, 1)
    touch.update(hod(3, 1), 1, last + 100 * MS)
    self.assertTrue(touch.held(last + 100 * MS))


if __name__ == "__main__":
  unittest.main()
