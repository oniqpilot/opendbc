"""SET / RES with the camera's MAIN off, at a full stop and moving: the host side against the real car port and the real panda safety."""
import random
import unittest
from types import SimpleNamespace as NS

from opendbc.car.hyundai.standstill_engage import ENGAGE_FRAMES, StandstillEngage
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop, cluster_fields
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import CarParams, car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ButtonType = car.CarState.ButtonEvent.Type
SET, RES, NONE, CANCEL = Buttons.SET_DECEL, Buttons.RES_ACCEL, Buttons.NONE, Buttons.CANCEL


class StopLoop(Loop):
  """the car, stopped at first, with the camera's MAIN off, card's opt-in on; enabled follows as selfdrived would"""

  def __init__(self, opt_in=True):
    super().__init__(alpha_long=True)
    self.engage_state = self.CI.CS.standstill_engage
    self.engage_state.enabled = opt_in
    self.lib.safety_alternative_experience(ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE if opt_in else 0)
    assert self.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.CP.safetyConfigs[-1].safetyParam) == 0
    self.lib.init_tests()
    self.camera_main(0)
    self.set_speed(0.)
    self.on = False
    update = self.CI.update

    def as_card(batches):  # card tells it between carState and the controller, from the carControl of a loop before
      cs = update(batches)
      self.engage_state.openpilot(self.on)
      return cs
    self.CI.update = as_card
    self.run(30)

  def camera_main(self, on):
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = on

  def buttons(self, button=NONE, main=0):
    self.bench.values['CRUISE_BUTTONS'].update(CRUISE_BUTTONS=button, ADAPTIVE_CRUISE_MAIN_BTN=main)

  def run(self, n=1, refuse=False, **kw):
    for _ in range(n):
      if self.bench.pt.counters.get(0x1CF) == 15:
        self.bench.pt.counters[0x1CF] = 0  # the car's button counter runs 0-14
      self.sends = self.step(enabled=self.on, **kw)
      cs = self.cs
      cancel = any(b.type == ButtonType.cancel for b in cs.buttonEvents)
      if not cs.cruiseState.available or refuse or cancel or (cs.brakePressed and not (cs.standstill and self.brake_prev)):
        self.on = False
      elif cs.buttonEnable:
        self.on = True
      self.brake_prev = cs.brakePressed
    return self

  brake_prev = False

  def press(self, button=SET, n=5, **kw):
    self.buttons(button)
    self.run(n, **kw)
    self.buttons()
    return self.run(3, **kw)

  @property
  def panda(self):
    return bool(self.lib.get_controls_allowed())


class RawLoop(StopLoop):
  """as the car sends them: buttons at 50 Hz, any order of the messages (order: a sort key), and late carState updates that take
  the frames of several steps at once while the panda saw each in its time"""

  def __init__(self, order):
    self.order, self.late, self.waiting = lambda f: 0, False, []
    super().__init__()
    self.order = order
    frames, update = self.bench.frames, self.CI.update

    def raw_frames():
      out = frames()
      if self.bench.counter % 2:
        out = [f for f in out if (f.address, f.src) != (0x1CF, 0)]
        self.bench.pt.counters[0x1CF] = (self.bench.pt.counters[0x1CF] - 1) % 15
      return sorted(out, key=self.order)

    def raw_update(batches):
      self.waiting += batches
      if not self.late:
        batches, self.waiting = self.waiting, []
        self.fresh = update(batches)
      return self.fresh
    self.bench.frames, self.CI.update = raw_frames, raw_update
    self.fresh = self.cs

  def run_late(self, *steps):
    """one carState update for several steps, each a change before its frames"""
    for i, change in enumerate(steps):
      change()
      self.late = i < len(steps) - 1
      if self.late:
        self.rx()
      else:
        self.run(1)

  def brake(self, on):
    self.bench.values['TCS']['DriverBraking'] = int(on)


class TestFrameOrder(unittest.TestCase):
  """openpilot engages only where the panda does, whatever the order of the brake, wheel and button frames"""

  ORDERS = (lambda f: f.address == 0x175, lambda f: f.address != 0x175, lambda f: f.address == 0xA0, lambda f: f.address != 0xA0,
            lambda f: f.address == 0x1CF, lambda f: f.address != 0x1CF)

  def test_press_right_after_the_brake_or_the_stop(self):
    # moving with the brake held, or rolling to a stop with it held; then SET 0-5 steps later
    engaged = refused = 0
    for order in self.ORDERS:
      for stops in (False, True):
        for phase in (0, 1):
          for wait in range(6):
            loop = RawLoop(order)
            loop.set_speed(3.)
            loop.brake(True)
            loop.run(20 + phase)
            if stops:
              loop.set_speed(0.)
            else:
              loop.brake(False)
            loop.run(wait)
            loop.buttons(SET)
            loop.run(10)
            loop.buttons()
            for _ in range(20):
              loop.run(1)
              self.assertTrue(loop.panda or not loop.on, (stops, phase, wait))
            engaged += loop.on
            if not loop.on:  # as any press with cruise off: the release is there, cruise is not, selfdrived says why
              refused += 1
              self.assertFalse(loop.cs.cruiseState.available)
            if wait == 5:
              self.assertTrue(loop.on, "a no-button frame in between is enough")
    self.assertGreater(engaged, 0)
    self.assertGreater(refused, 0)

  def test_a_brake_tap_within_a_late_update(self):
    for speed in (0., 3.):
      for held in (True, False):  # the button held through it, or openpilot already on
        loop = RawLoop(self.ORDERS[0])
        loop.set_speed(speed)
        loop.run(20)
        loop.buttons(SET)
        loop.run(6)
        if not held:
          loop.buttons()
          loop.run(6)
          self.assertTrue(loop.on and loop.panda)
        loop.run_late(lambda: loop.brake(True), lambda: None, lambda: loop.brake(False), lambda: None)  # noqa: B023
        loop.run(3)
        loop.buttons()
        for _ in range(20):
          loop.run(1)
          self.assertFalse(loop.on or loop.panda or loop.cs.cruiseState.available, (speed, held))

  def test_random_orders_and_late_updates(self):
    rng = random.Random(4)
    engaged = 0
    for _ in range(10):
      loop = RawLoop(lambda f: rng.random())
      changes = (lambda: loop.buttons(rng.choice((NONE, SET, SET, RES))), loop.buttons, lambda: loop.brake(rng.random() < .4),  # noqa: B023
                 lambda: loop.set_speed(rng.choice((0., 0., .1, .11, 3., 20.))), lambda: None, lambda: None, lambda: None)  # noqa: B023
      for _ in range(500):
        loop.run_late(*(rng.choice(changes) for _ in range(rng.choice((1, 1, 1, 1, 2, 3, 5)))))
        engaged += loop.on
        self.assertTrue(loop.panda or not loop.on)
    self.assertGreater(engaged, 200)


class TestStandstillEngageLoop(unittest.TestCase):
  def test_one_press_engages_both(self):
    for button, speed in ((SET, 0.), (RES, 0.), (SET, .11), (RES, 1.6), (SET, 5.2), (RES, 12.8), (SET, 30.)):
      loop = StopLoop()
      loop.set_speed(speed)
      loop.run(20)
      self.assertFalse(loop.cs.cruiseState.available)
      loop.buttons(button)
      loop.run(5)
      self.assertFalse(loop.cs.cruiseState.available, "held: nothing yet")
      loop.buttons()
      loop.run(1)
      # the release event and cruise available arrive in the same carState, so the press is not refused as wrongCarMode
      self.assertEqual([False], [b.pressed for b in loop.cs.buttonEvents])
      self.assertTrue(loop.cs.cruiseState.available)
      self.assertTrue(loop.engage_state.started)
      self.assertTrue(loop.on and loop.panda)
      loop.run(1)
      self.assertFalse(loop.engage_state.started, "once")
      loop.set_speed(5.)
      loop.run(300)
      self.assertTrue(loop.on and loop.panda and loop.cs.cruiseState.available, "it drives off")

  def test_off_is_the_old_behaviour(self):
    loop = StopLoop(opt_in=False)
    loop.press()
    self.assertFalse(loop.cs.cruiseState.available or loop.on or loop.panda)
    loop.camera_main(1)
    loop.run(3).press()
    self.assertTrue(loop.on and loop.panda)

  def test_main_alone_does_nothing(self):
    loop = StopLoop()
    loop.buttons(main=1)
    loop.run(5)
    loop.buttons()
    loop.run(5)
    self.assertFalse(loop.cs.cruiseState.available or loop.on or loop.panda)

  def test_tcs_fault_refuses(self):
    loop = StopLoop()
    loop.bench.values['TCS']['ACCEnable'] = 1
    loop.run(3).press()
    self.assertFalse(loop.cs.cruiseState.available or loop.on)

  def test_exits(self):
    def brake(loop):
      loop.bench.values['TCS']['DriverBraking'] = 1

    def cancel(loop):
      loop.buttons(CANCEL)

    def main(loop):
      loop.buttons(main=1)

    for leave in (brake, cancel, main):
      for speed in (0., 8.):
        loop = StopLoop().press()
        self.assertTrue(loop.on and loop.panda)
        loop.set_speed(speed)
        loop.run(20)
        leave(loop)
        loop.run(3)
        self.assertFalse(loop.on or loop.panda or loop.cs.cruiseState.available, (leave.__name__, speed))
        loop.bench.values['TCS']['DriverBraking'] = 0
        loop.buttons()
        loop.run(20).press()
        self.assertTrue(loop.on and loop.panda, (leave.__name__, speed))

  def test_brake_held(self):
    # pressed with the brake held: engaged on both sides (selfdrived pre-enables), the next brake press ends it
    loop = StopLoop()
    loop.bench.values['TCS']['DriverBraking'] = 1
    loop.run(20).press()
    self.assertTrue(loop.on and loop.panda)
    loop.bench.values['TCS']['DriverBraking'] = 0
    loop.run(20)
    self.assertTrue(loop.on and loop.panda)
    loop.bench.values['TCS']['DriverBraking'] = 1
    loop.run(2)
    self.assertFalse(loop.on or loop.panda or loop.cs.cruiseState.available)

  def test_brake_held_while_moving(self):
    # no waiting for its release as at a stop: neither side engages, whichever of the two is let go first
    for brake_first in (False, True, None):
      loop = StopLoop()
      loop.set_speed(3.)
      loop.bench.values['TCS']['DriverBraking'] = 1
      loop.run(20)
      loop.buttons(SET)
      loop.run(5)
      if brake_first is not False:
        loop.bench.values['TCS']['DriverBraking'] = 0
      if brake_first:
        loop.run(3)
      loop.buttons()
      for _ in range(40):
        loop.run(1)
        self.assertFalse(loop.on or loop.panda or loop.cs.cruiseState.available, brake_first)
      loop.bench.values['TCS']['DriverBraking'] = 0
      loop.run(20).press()
      self.assertTrue(loop.on and loop.panda)

  def test_openpilot_disengaging_ends_it(self):
    # a door, a fault: selfdrived disengages without the panda or the car state seeing why. Cruise goes unavailable until a new press
    loop = StopLoop().press()
    loop.set_speed(8.)
    loop.run(20)
    loop.run(1, refuse=True)
    self.assertFalse(loop.on)
    loop.run(2)  # card says so after the first of them
    self.assertFalse(loop.cs.cruiseState.available)
    loop.press()
    self.assertTrue(loop.on and loop.panda)

  def test_refused_press_is_spent(self):
    loop = StopLoop()
    loop.press(refuse=True)
    self.assertTrue(loop.cs.cruiseState.available)
    loop.run(ENGAGE_FRAMES + 2)
    self.assertFalse(loop.cs.cruiseState.available)

  def test_the_cameras_main_takes_over(self):
    loop = StopLoop().press()
    loop.camera_main(1)
    loop.run(5)
    self.assertTrue(loop.on and loop.panda and not loop.engage_state.active)
    loop.camera_main(0)
    loop.run(3)
    self.assertFalse(loop.on or loop.panda)

  def test_gap_stays_the_cameras_until_its_main(self):
    loop = StopLoop()
    loop.cluster_values = {}

    def gaps(n):
      start = len(loop.cluster)
      loop.run(n, set_speed_kph=40., gap_bars=3)
      return {(cluster_fields(d)['setspeed'], d[24]) for _, d in loop.cluster[start:]}
    for button in (NONE, SET):
      loop.buttons(button)
      self.assertEqual({(0, 0)}, gaps(20))
    loop.buttons()
    gaps(5)
    self.assertEqual({(3, 0)}, gaps(40))  # engaged on the press: openpilot's set speed, no bars
    loop.set_speed(5.)
    self.assertEqual({(3, 0)}, gaps(100))
    loop.camera_main(1)
    gaps(5)
    self.assertEqual({(3, 0x33)}, gaps(40))
    self.assertEqual([], loop.refused)

  def test_gap_while_openpilot_disengages(self):
    # the update that ends the press still says cruise available; at each phase of the camera's 5 frame period
    seen = 0
    for phase in range(5):
      loop = StopLoop()
      loop.cluster_values = {}
      loop.press(set_speed_kph=40., gap_bars=3)
      loop.run(20 + phase, set_speed_kph=40., gap_bars=3)
      self.assertTrue(loop.on and loop.engage_state.active)
      loop.on = False
      start = len(loop.cluster)
      loop.run(1, set_speed_kph=40., gap_bars=3)
      self.assertTrue(loop.cs.cruiseState.available and not loop.engage_state.active)
      seen += any(kind == 'copy' for kind, _ in loop.cluster[start:])
      loop.run(20, set_speed_kph=40., gap_bars=3)
      self.assertEqual({0}, {d[24] for _, d in loop.cluster[start:]})
    self.assertEqual(1, seen)

  def test_no_frame_is_refused(self):
    # cluster copies included: gray with the brake held, white once it is released, the camera's own after the exit
    loop = StopLoop()
    loop.cluster_values = {"SETSPEED": 0, "SETSPEED_HUD": 0, "SETSPEED_SPEED": 0, "LFA_ICON": 0}
    loop.bench.values['TCS']['DriverBraking'] = 1
    colors = []

    def run(n, **kw):
      for _ in range(n):
        loop.run(1, set_speed_kph=40., gap_bars=2, **kw)
        # selfdrived disengages a frame after the panda, as for every exit: that frame's SCC_CONTROL is refused
        self.assertEqual([], [(hex(a), b) for a, b, _, ok in loop.sends if not ok and loop.on])
      colors.append(cluster_fields(loop.cluster[-1][1])['setspeed'])

    run(20)
    loop.buttons(SET)
    run(10)
    loop.buttons()
    run(20)
    loop.bench.values['TCS']['DriverBraking'] = 0
    run(20, long_active=True)
    loop.buttons(main=1)
    run(3)
    loop.buttons()
    run(20)
    self.assertEqual([0, 0, 1, 3], colors[:4])
    self.assertEqual(0, colors[-1])
    self.assertEqual([], loop.refused)

  def test_never_engaged_where_the_panda_is_not(self):
    # random driving of the buttons, brake, wheels and the camera's MAIN: openpilot engages only where the panda did
    rng = random.Random(9)
    engaged = 0
    for _ in range(12):
      loop = StopLoop()
      for _ in range(150):
        what = rng.random()
        if what < .45:
          loop.buttons(rng.choice((NONE, SET, RES, SET, RES, CANCEL, Buttons.GAP_DIST)), int(rng.random() < .08))
        elif what < .6:
          loop.bench.values['TCS']['DriverBraking'] = rng.getrandbits(1)
        elif what < .7:
          loop.set_speed(rng.choice((0., 0., .1, .11, 3., 20.)))
        elif what < .75:
          loop.camera_main(int(rng.random() < .3))
        else:
          loop.buttons()
        for _ in range(rng.randint(1, 14)):
          loop.run(1, refuse=rng.random() < .01)
          engaged += loop.on
          self.assertTrue(loop.panda or not loop.on)
    self.assertGreater(engaged, 200)


class TestStandstillEngageLogic(unittest.TestCase):
  def setUp(self):
    self.s = StandstillEngage(True)
    self.ns = self.n = 0

  def update(self, *buttons, main=0, camera=False, known=True, stopped=True, brake=False, gap_ms=20, skip=0):
    self.ns += gap_ms * 1_000_000
    counters = [(self.n + i + 1) % 15 for i in range(len(buttons))]
    self.n += len(buttons) + skip
    braking = brake if isinstance(brake, list) else [brake]
    return self.s.update(camera, known, [not stopped], braking, list(buttons), [main] * len(buttons), counters, self.ns)

  def ready(self):
    self.update(NONE)

  def test_frames_after_the_release_do_not_count(self):
    # the camera's MAIN is as old as it was when the button frame came, whatever else is in the batch
    class Parser:
      def __init__(self, times, latest, new):
        self.message_states = {a: NS(timestamps=[x * 1_000_000 for x in t]) for a, t in times.items()}
        self.vl, self.vl_all = latest, new

    for main, ok in (([150, 170], True), ([79, 99, 195], False), ([79, 99, 190], False), ([170], False), ([], False), ([150, 170, 190], True)):
      self.setUp()
      self.ns = 130_000_000
      self.ready()
      self.ns = 170_000_000
      self.update(SET, gap_ms=0)
      speeds = {f"WHL_Spd{w}Val": 0. for w in ("FL", "FR", "RL", "RR")}
      cp = Parser({0x1cf: [190]}, {"WHEEL_SPEEDS": speeds},
                  {"WHEEL_SPEEDS": {k: [v] for k, v in speeds.items()}, "TCS": {"DriverBraking": [0]},
                   "CRUISE_BUTTONS": {"CRUISE_BUTTONS": [NONE], "ADAPTIVE_CRUISE_MAIN_BTN": [0], "COUNTER": [(self.n + 1) % 15]}})
      cam = Parser({0x1a0: main}, {"SCC_CONTROL": {"MainMode_ACC": 0}}, {"SCC_CONTROL": {"MainMode_ACC": [0]}})
      self.assertEqual(ok, self.s.update_can(cp, cam), main)

  def test_disabled(self):
    self.s.enabled = False
    self.ready()
    self.update(SET)
    self.assertFalse(self.update(NONE))

  def test_press_and_release_in_one_update(self):
    # carState reports no button event for it, so openpilot will not engage: nor may cruise read available
    self.ready()
    self.assertFalse(self.update(SET, NONE))
    self.update(SET)
    self.assertFalse(self.update(NONE, SET), "released and pressed again: no event either")
    self.assertTrue(self.update(SET, NONE))

  def test_anything_in_between_drops_the_press(self):
    for between in (dict(known=False), dict(camera=True), dict(brake=True), dict(brake=True, stopped=False)):
      self.setUp()
      self.ready()
      self.update(SET)
      self.update(**between, gap_ms=5)
      for _ in range(10):  # all well again, the button still held
        self.update(SET, gap_ms=10)
      self.assertFalse(self.update(NONE), between)

  def test_missing_button_frame(self):
    self.ready()
    self.update(SET, skip=1)
    self.assertFalse(self.update(NONE))

  def test_speed_does_not_drop_the_press(self):
    self.ready()
    self.update(SET, stopped=False)
    self.update(SET)
    self.assertTrue(self.update(NONE, stopped=False))

  def test_brake_let_go_in_the_update_of_the_release(self):
    # the panda saw brake, wheels and button in some order within it: moving, that may have been no press
    for stopped in (True, False):
      self.setUp()
      for _ in range(2):  # the first of them has the brake's rising edge, an exit
        self.update(NONE, brake=True)
      self.update(SET, brake=True)
      self.assertEqual(stopped, self.update(NONE, stopped=stopped))

  def test_a_press_right_after_the_brake_needs_a_no_button_frame(self):
    # moving, or rolling to a stop, with the brake held: the no-button frame may have come before the panda's last exit
    for last in (dict(brake=False, stopped=False), dict(brake=True, stopped=True), dict(brake=False)):
      for between, engages in ((0, False), (1, True)):
        self.setUp()
        for _ in range(3):
          self.update(NONE, brake=True, stopped=False)
        self.update(NONE, **last)
        rest = dict(last, brake=last["brake"])
        for _ in range(between):
          self.update(NONE, **rest)
        self.update(SET, **rest)
        self.assertEqual(engages, self.update(NONE, **rest), (last, between))

  def test_a_brake_tap_within_one_update(self):
    for stopped in (True, False):
      self.setUp()
      self.ready()
      self.update(SET, stopped=stopped)
      self.update(SET, brake=[True, False], stopped=stopped)
      self.update(SET, stopped=stopped)
      self.assertFalse(self.update(NONE, stopped=stopped))
      self.update(SET, stopped=stopped)
      self.assertTrue(self.update(NONE, stopped=stopped))
      self.update(brake=[True, False], stopped=stopped)
      self.assertFalse(self.s.active, "engaged: it exits, as in the panda")

  def test_gaps(self):
    for gap_ms, ok in ((90, True), (91, False)):
      self.setUp()
      self.ready()
      self.update(SET, gap_ms=gap_ms)
      self.assertEqual(ok, self.update(NONE), gap_ms)
      self.setUp()
      self.ready()
      self.update(SET)
      self.assertEqual(ok, self.update(NONE, gap_ms=gap_ms), gap_ms)

  def test_updates_without_button_frames(self):
    # buttons at 50 Hz, carState at 100 Hz
    self.ready()
    self.update(SET, gap_ms=10)
    self.update(gap_ms=10)
    self.assertTrue(self.update(NONE, gap_ms=10))

  def test_switched_button(self):
    self.ready()
    self.update(SET)
    self.update(RES)
    self.assertFalse(self.update(NONE))


if __name__ == "__main__":
  unittest.main()
