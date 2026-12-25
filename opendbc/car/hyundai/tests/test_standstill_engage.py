"""SET / RES with the camera's MAIN off, at a full stop and moving: the host side against the real car port and the real panda safety."""
import random
import unittest

from opendbc.car.hyundai.standstill_engage import ENGAGE_FRAMES, MAX_WAIT_FRAMES, StandstillEngage
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop, cluster_fields
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import CarParams, car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ButtonType = car.CarState.ButtonEvent.Type
SET, RES, NONE, CANCEL = Buttons.SET_DECEL, Buttons.RES_ACCEL, Buttons.NONE, Buttons.CANCEL


class StopLoop(Loop):
  """the car, stopped at first, with the camera's MAIN off, card's opt-in on; enabled follows as selfdrived would. pandad reports the
  panda's state and tells it whether openpilot is on every 10 frames, and the panda's heartbeat check runs once a second"""

  ANSWER = 13  # frames for the panda's answer to a release, at most

  def __init__(self, opt_in=True):
    self.reports, self.check_at, self.heartbeat_exit, self.on = False, 50, False, False
    super().__init__(alpha_long=True)
    self.engage_state = self.CI.CS.standstill_engage
    self.engage_state.enabled = opt_in
    self.lib.safety_alternative_experience(ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE if opt_in else 0)
    assert self.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.CP.safetyConfigs[-1].safetyParam) == 0
    self.lib.init_tests()
    self.camera_main(0)
    self.set_speed(0.)
    self.reports = True
    update = self.CI.update

    def as_card(batches):  # card tells it between carState and the controller, from the carControl of a loop before
      cs = update(batches)
      self.engage_state.openpilot(self.on)
      return cs
    self.CI.update = as_card
    self.run(30)

  def rx(self, *args, **kw):
    if self.bench.pt.counters.get(0x1CF) == 15:
      self.bench.pt.counters[0x1CF] = 0  # the car's button counter runs 0-14
    cs = super().rx(*args, **kw)
    if self.reports and self.bench.counter % 10 == 0:  # pandad: the frames, then the state, then the heartbeat
      self.engage_state.panda_state(self.panda, self.bench.t + 1_000_000)
      self.lib.safety_heartbeat(self.on)
    if self.bench.counter % 100 == self.check_at:
      before = self.panda
      self.lib.safety_heartbeat_check()
      self.heartbeat_exit = before and not self.panda
    return cs

  def camera_main(self, on):
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = on

  def buttons(self, button=NONE, main=0):
    self.bench.values['CRUISE_BUTTONS'].update(CRUISE_BUTTONS=button, ADAPTIVE_CRUISE_MAIN_BTN=main)

  def run(self, n=1, refuse=False, **kw):
    for _ in range(n):
      self.sends = self.step(enabled=self.on, **kw)
      cs = self.cs
      cancel = any(b.type == ButtonType.cancel for b in cs.buttonEvents)
      if not cs.cruiseState.available or refuse or cancel or self.engage_state.panda_off or (cs.brakePressed and not (cs.standstill and self.brake_prev)):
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
    return self.run(self.ANSWER, **kw)

  @property
  def panda(self):
    return bool(self.lib.get_controls_allowed())

  @property
  def agree(self):
    """openpilot is on only where the panda is"""
    return self.panda or not self.on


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
              self.assertTrue(loop.agree, (stops, phase, wait))
              if any(not b.pressed for b in loop.cs.buttonEvents):
                self.assertEqual(loop.on, loop.cs.cruiseState.available)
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
          loop.run(loop.ANSWER)
          self.assertTrue(loop.on and loop.panda)
        loop.run_late(lambda: loop.brake(True), lambda: None, lambda: loop.brake(False), lambda: None)  # noqa: B023
        loop.run(3)
        loop.buttons()
        for _ in range(20):
          loop.run(1)
          self.assertFalse(loop.on or loop.panda or loop.cs.cruiseState.available, (speed, held))

  def test_an_exit_after_the_release_in_the_same_update(self):
    # the release in one CAN batch, the exit in the next, and the panda's report, still allowed, stamped between them
    exits = {"brake": lambda x: x.brake(True), "cancel": lambda x: x.buttons(CANCEL), "main": lambda x: x.buttons(main=1)}
    for name, leave in exits.items():
      for speed in (0., 3.):
        for phase in range(20):
          loop = RawLoop(lambda f: 0)
          loop.set_speed(speed)
          loop.run(20 + phase)
          loop.buttons(SET)
          loop.run(10)
          loop.run_late(loop.buttons, lambda leave=leave, loop=loop: leave(loop))
          seen = list(loop.cs.buttonEvents)
          for _ in range(20):
            self.assertTrue(loop.agree, (name, speed, phase))
            if name == "brake":
              self.assertFalse(loop.on or loop.cs.cruiseState.available, (speed, phase))
            loop.run(1)
            seen += loop.cs.buttonEvents
          self.assertTrue(any(not b.pressed for b in seen), "refused, not silent")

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
        self.assertTrue(loop.agree)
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
      waited = 1
      while not loop.cs.buttonEvents:
        self.assertFalse(loop.cs.cruiseState.available or loop.on, "until the panda has answered")
        loop.run(1)
        waited += 1
      self.assertLessEqual(waited, loop.ANSWER)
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

  @staticmethod
  def icon(loop, n, skip=0, **kw):
    """what the cluster gets in n frames: set speed color, gap byte, own car, car ahead"""
    loop.run(skip, **{"set_speed_kph": 40., "gap_bars": 3, **kw})
    start = len(loop.cluster)
    loop.run(n, **{"set_speed_kph": 40., "gap_bars": 3, **kw})
    return {(cluster_fields(d)['setspeed'], d[24], d[23] >> 5, d[23] & 0x1F) for _, d in loop.cluster[start:]}

  def test_cruise_icon_with_the_cameras_main_off(self):
    for button in (SET, RES):
      for speed in (0., 10.):
        loop = StopLoop()
        loop.cluster_values = {}
        loop.set_speed(speed)
        self.assertEqual({(0, 0, 0, 0)}, self.icon(loop, 20))
        loop.buttons(button)
        self.assertEqual({(0, 0, 0, 0)}, self.icon(loop, 20))
        loop.buttons()
        self.assertEqual({(3, 0x33, 2, 0)}, self.icon(loop, 40, loop.ANSWER + 6))
        self.assertEqual({(3, 0x33, 2, 2)}, self.icon(loop, 40, 56, lead=True))
        self.assertEqual({(3, 0x33, 2, 1)}, self.icon(loop, 40, 6, lead=True, override=True))  # the driver's gas
        self.assertEqual({(3, 0x33, 2, 2)}, self.icon(loop, 90, 6, lead=False))  # held for a second
        self.assertEqual({(3, 0x33, 2, 0)}, self.icon(loop, 40, 10, lead=False))
        # the camera's MAIN comes on: its own icon at once, openpilot's gap
        loop.camera_main(1)
        loop.cluster_values = {"DISTANCE_CAR": 1, "DISTANCE_LEAD": 1, "DISTANCE": 4}
        self.assertEqual({(3, 0x33, 1, 1)}, self.icon(loop, 40, 6))
        self.assertEqual([], loop.refused)

  def test_cruise_icon_with_the_brake_held_at_a_stop(self):
    loop = StopLoop()
    loop.cluster_values = {}
    loop.bench.values['TCS']['DriverBraking'] = 1
    loop.run(20)
    loop.press(set_speed_kph=40., gap_bars=3, lead=True)
    self.assertEqual({(1, 0x33, 1, 1)}, self.icon(loop, 40, 6, lead=True))  # standby gray, as the set speed
    loop.bench.values['TCS']['DriverBraking'] = 0
    self.assertEqual({(3, 0x33, 2, 2)}, self.icon(loop, 40, 6, lead=True))
    self.assertEqual([], loop.refused)

  def test_cruise_icon_goes_with_every_exit(self):
    # at each phase of the camera's 5 frame period; no copy is refused for the icon, so no warning is lost with one
    def brake(loop):
      loop.bench.values['TCS']['DriverBraking'] = 1

    def cancel(loop):
      loop.buttons(CANCEL)

    def main(loop):
      loop.buttons(main=1)

    for end in (brake, cancel, main):
      for phase in range(5):
        loop = StopLoop()
        loop.cluster_values = {"ALERTS_1": 11}
        loop.press()
        loop.set_speed(10.)
        self.assertEqual({(3, 0x33, 2, 2)}, self.icon(loop, 40, 60 + phase, lead=True))
        end(loop)
        self.icon(loop, 6, lead=True)
        self.assertFalse(loop.on, end.__name__)
        self.assertEqual({(0, 0, 0, 0)}, self.icon(loop, 40, lead=True), end.__name__)
        self.assertEqual([], loop.refused, end.__name__)

  def test_cruise_icon_random_drive(self):
    # openpilot shows it exactly while the panda would take it: nothing refused while engaged, whatever the camera, driver and lead do
    rng, shown = random.Random(4), 0
    for _ in range(8):
      loop = StopLoop()
      for _ in range(60):
        loop.cluster_values = {"ALERTS_2": rng.choice((0, 0, 1, 2, 9)), "ALERTS_5": rng.choice((0, 0, 4, 5)), "ALERTS_1": rng.choice((0, 0, 11)),
                               "DISTANCE_CAR": rng.choice((0, 0, 0, 1, 2)), "DISTANCE_LEAD": rng.choice((0, 0, 0, 1, 2))}
        loop.buttons(rng.choice((NONE, NONE, SET, RES)))
        loop.camera_main(int(rng.random() < .15))
        loop.set_speed(rng.choice((0., 3., 10.)))
        for _ in range(rng.randrange(1, 40)):
          on, start = loop.on, len(loop.refused)
          loop.run(1, set_speed_kph=40., gap_bars=2, lead=rng.random() < .5, override=rng.random() < .1)
          if on and loop.on and loop.panda:
            self.assertEqual(start, len(loop.refused))
        shown += sum(d[23] >> 5 in (1, 2) and d[24] == 0x23 for kind, d in loop.cluster if kind == 'copy')
        loop.cluster.clear()
    self.assertGreater(shown, 200)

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
      self.assertEqual({(0, 0)}, {(d[23], d[24]) for _, d in loop.cluster[start:]})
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
          self.assertTrue(loop.agree)
    self.assertGreater(engaged, 200)


class TestPandaExitsUnseen(unittest.TestCase):
  """the panda is off for a reason no frame shows, or shows too late: openpilot asks it, so it does not engage alone"""

  def refused(self, speed, check_at=50):
    loop = StopLoop()
    loop.check_at = check_at
    loop.set_speed(speed)
    loop.run(20)
    loop.press(refuse=True)
    self.assertTrue(loop.panda and not loop.on, "the panda took the press openpilot refused")
    return loop

  def test_heartbeat_check_during_the_next_press(self):
    for speed in (0., 18.):
      for button in (SET, RES):
        loop = self.refused(speed)
        while loop.lib.safety_a.state.heartbeat_engaged_mismatches < 2:
          loop.run(1)
        loop.run(90).buttons(button)
        loop.run(20)
        self.assertTrue(loop.heartbeat_exit and not loop.panda, "with the button held")
        loop.buttons()
        for _ in range(loop.ANSWER):
          loop.run(1)
          self.assertFalse(loop.on or loop.panda)
          if loop.cs.buttonEvents:
            break
        # the ordinary refusal: the release, with cruise off
        self.assertTrue(loop.cs.buttonEnable and not loop.cs.cruiseState.available)
        loop.run(10).press()  # and a new press engages at once
        self.assertTrue(loop.on and loop.panda)

  def test_a_retry_at_any_time_after_a_refusal(self):
    engaged = refused = 0
    for speed in (0., 18.):
      for wait in range(1, 330, 13):
        loop = self.refused(speed, check_at=wait * 37 % 100)
        loop.heartbeat_exit = False
        loop.run(wait)
        exited = loop.heartbeat_exit
        loop.buttons(SET)
        for i in range(60):
          if i == 14:
            loop.buttons()
          loop.run(1)
          self.assertTrue(loop.agree, (speed, wait))
          exited = exited or loop.heartbeat_exit
        self.assertEqual(loop.panda, loop.on, (speed, wait))
        engaged += loop.on
        if not loop.on:
          self.assertTrue(exited, "refused only where the panda turned off")
          refused += 1
          loop.press()
          self.assertTrue(loop.on and loop.panda, (speed, wait))
    self.assertGreater(engaged, 10 * refused)

  def test_the_cameras_main_drops_right_before_the_press(self):
    for speed in (0., 18.):
      for phase in (0, 1):
        for wait in range(6):
          loop = RawLoop(lambda f: 0)
          loop.set_speed(speed)
          loop.camera_main(1)
          loop.run(20).press()
          loop.run(20 + phase)
          self.assertTrue(loop.on and loop.panda)
          loop.camera_main(0)
          loop.run(wait)
          loop.buttons(SET)
          loop.run(10)
          loop.buttons()
          for _ in range(30):
            loop.run(1)
            self.assertTrue(loop.agree, (speed, phase, wait))
          loop.press()
          self.assertTrue(loop.on and loop.panda, (speed, phase, wait))

  def test_the_cameras_main_comes_on_with_the_release(self):
    # a brake tap has dropped the press, and the release reaches the panda right before the camera's MAIN: it does not enter
    alone = 0
    for phase in (0, 1):
      loop = RawLoop(lambda f: f.address != 0x1CF)
      loop.run(20 + phase).buttons(SET)
      loop.run(6)
      loop.brake(True)
      loop.run(2)
      loop.brake(False)
      loop.run(6)
      loop.buttons()
      loop.camera_main(1)
      for _ in range(30):
        loop.run(1)
        self.assertTrue(loop.agree)
      alone += not loop.panda
      loop.press()
      self.assertTrue(loop.on and loop.panda)
    self.assertGreater(alone, 0)

  def test_a_door_or_belt_opened_while_the_panda_is_asked(self):
    for signals in (dict(DRIVER_DOOR=1), dict(DRIVER_SEATBELT=0)):
      loop = StopLoop()
      while loop.bench.counter % 10 != 1:
        loop.run(1)
      loop.buttons(SET)
      loop.run(9)
      loop.buttons()
      loop.run(1)  # the next report is 9 frames away
      self.assertFalse(loop.cs.buttonEvents)
      before = dict(loop.bench.values["DOORS_SEATBELTS"])
      loop.bench.values["DOORS_SEATBELTS"].update(signals)
      loop.run(2)
      self.assertTrue(loop.cs.doorOpen or loop.cs.seatbeltUnlatched)
      loop.bench.values["DOORS_SEATBELTS"].update(before)
      loop.run(20)
      self.assertFalse(loop.on, signals)
      loop.press()
      self.assertTrue(loop.on and loop.panda)

  def test_the_panda_off_while_the_button_frames_are_missing(self):
    loop = StopLoop().press()
    self.assertTrue(loop.on and loop.panda)
    frames = loop.bench.frames
    loop.bench.frames = lambda: [f for f in frames() if (f.address, f.src) != (0x1CF, 0)]
    loop.run(5)
    loop.lib.set_controls_allowed(False)
    loop.run(12)
    self.assertFalse(loop.on)

  def test_an_exit_after_the_answer(self):
    # openpilot is on, and the panda turns off for a reason of its own: seen in its next report
    loop = self.refused(18.)
    loop.run(100)
    loop.press()
    self.assertTrue(loop.on and loop.panda)
    loop.lib.set_controls_allowed(False)
    n = 0
    while not loop.engage_state.panda_off:
      loop.run(1)
      n += 1
      self.assertLessEqual(n, 12)
    self.assertFalse(loop.on)
    loop.run(3).press()
    self.assertTrue(loop.on and loop.panda)

  def test_the_cameras_faults_stay_when_its_frames_are_late(self):
    # CCNC_0x162 carries the camera's faults: the parser keeps the last one through updates without it, so none seems to come or go
    from opendbc.car import Bus
    loop = StopLoop()
    parser = loop.CI.can_parsers[Bus.cam]
    _, dat, _ = loop.bench.pt.make_can_msg("CCNC_0x162", 2, {"FAULT_SCC": 2})
    parser.update([(loop.bench.t + 1, [(0x162, bytes(dat), 2)])])
    loop.run(1)
    self.assertEqual(bytes(dat), loop.CI.CS.cluster_cars_dat)
    loop.run(300)
    self.assertEqual(bytes(dat), loop.CI.CS.cluster_cars_dat)
    self.assertEqual(2, parser.vl["CCNC_0x162"]["FAULT_SCC"])


class TestStandstillEngageLogic(unittest.TestCase):
  RELEASE = car.CarState.ButtonEvent(pressed=False, type=ButtonType.decelCruise)

  def setUp(self):
    self.s = StandstillEngage(True)
    self.ns = 0

  def update(self, *buttons, main=0, camera=False, stopped=True, brake=False, blocked=False):
    self.ns += 10_000_000
    braking = brake if isinstance(brake, list) else [brake]
    self.s.update(camera, [not stopped], braking, list(buttons), [main] * len(buttons), self.ns, blocked)
    return self.s.active

  def released(self):
    for b in (NONE, SET, NONE):
      self.assertFalse(self.update(b))
    self.assertEqual([], self.s.button_events([self.RELEASE]), "kept back")

  def test_disabled(self):
    self.s.enabled = False
    for b in (NONE, SET, NONE):
      self.update(b)
    self.s.panda_state(True, self.ns + 1)
    self.assertFalse(self.update(NONE) or self.s.refused)

  def test_the_answer(self):
    for allowed in (True, False):
      self.setUp()
      self.s.panda_state(not allowed, 1)
      self.released()
      self.assertFalse(self.update(NONE) or self.s.refused, "a report from before the release is no answer")
      self.assertEqual([], self.s.button_events([]))
      self.s.panda_state(allowed, self.ns + 1)
      self.assertEqual(allowed, self.update(NONE))
      self.assertEqual((allowed, not allowed), (self.s.started, self.s.refused))
      self.assertEqual([self.RELEASE], self.s.button_events([]))
      self.update(NONE)
      self.assertFalse(self.s.started or self.s.refused, "once")
      self.assertEqual([], self.s.button_events([]))

  def test_no_answer(self):
    self.s.panda_state(True, 1)
    self.released()
    for _ in range(MAX_WAIT_FRAMES - 1):
      self.assertFalse(self.update(NONE) or self.s.refused)
      self.assertEqual([], self.s.button_events([]))
    self.assertFalse(self.update(NONE))
    self.assertTrue(self.s.refused)
    self.assertEqual([self.RELEASE], self.s.button_events([]))

  def test_anything_before_the_answer_refuses(self):
    # the answer may be from before it
    pressed = car.CarState.ButtonEvent(pressed=True, type=ButtonType.decelCruise)
    for buttons, kw in (((NONE,), dict(brake=True)), ((NONE,), dict(brake=[True, False])), ((NONE,), dict(main=1)), ((CANCEL,), {}), ((SET,), {}),
                        ((SET, NONE), {})):
      self.setUp()
      self.released()
      self.s.panda_state(True, self.ns + 1)
      self.assertFalse(self.update(*buttons, **kw), (buttons, kw))
      self.assertTrue(self.s.refused)
      self.assertEqual([self.RELEASE, pressed], self.s.button_events([pressed]), "in the order they happened")

  def test_an_exit_with_the_release_refuses(self):
    for buttons, kw in (((NONE,), dict(brake=[False, True])), ((NONE,), dict(brake=[True, False])), ((NONE,), dict(main=1)), ((CANCEL, NONE), {})):
      self.setUp()
      for b in (NONE, SET):
        self.update(b)
      self.assertFalse(self.update(*buttons, **kw))
      self.assertTrue(self.s.refused)
      self.assertEqual([self.RELEASE], self.s.button_events([self.RELEASE]))
      self.s.panda_state(True, self.ns + 1)
      for _ in range(40):
        self.assertFalse(self.update(NONE, brake=self.s._braking), (buttons, kw))
      self.assertEqual([], self.s.button_events([]))

  def test_something_in_the_way_before_the_answer(self):
    # gone again: refused here. Still there: selfdrived refuses and says why, as for any press
    for still in (False, True):
      self.setUp()
      self.released()
      self.update(NONE, blocked=True)
      self.s.panda_state(True, self.ns + 1)
      self.assertEqual(still, self.update(NONE, blocked=still))
      self.assertEqual(not still, self.s.refused)
    self.setUp()
    self.update(NONE, blocked=True)  # before the press: over
    self.released()
    self.s.panda_state(True, self.ns + 1)
    self.assertTrue(self.update(NONE))

  def test_the_cameras_main_before_the_answer(self):
    for allowed in (True, False):
      self.setUp()
      self.released()
      self.s.panda_state(allowed, self.ns + 1)
      self.assertFalse(self.update(NONE, camera=True), "the camera's MAIN is the gate again")
      self.assertEqual(not allowed, self.s.refused)

  def test_no_question_with_the_cameras_main_on_or_openpilot_on(self):
    for b in (NONE, SET, NONE):
      self.update(b, camera=True)
    self.assertEqual([self.RELEASE], self.s.button_events([self.RELEASE]))
    self.setUp()
    self.released()
    self.s.panda_state(True, self.ns + 1)
    self.assertTrue(self.update(NONE))
    self.s.button_events([])
    self.s.openpilot(True)
    for b in (SET, NONE):  # the set speed
      self.assertTrue(self.update(b))
    self.assertEqual([self.RELEASE], self.s.button_events([self.RELEASE]))

  def test_panda_off_waits_for_the_frames_it_had(self):
    self.released()
    self.s.panda_state(True, self.ns + 1)
    self.assertTrue(self.update(NONE))
    self.s.panda_state(False, self.ns + 1)
    self.assertFalse(self.s.panda_off, "a brake press may be on its way")
    self.update(NONE)
    self.assertTrue(self.s.panda_off)
    self.update(NONE, brake=True)
    self.assertFalse(self.s.panda_off or self.s.active)

  def test_a_brake_tap_within_one_update(self):
    self.released()
    self.s.panda_state(True, self.ns + 1)
    self.assertTrue(self.update(NONE))
    self.update(brake=[True, False])
    self.assertFalse(self.s.active, "it exits, as in the panda")


if __name__ == "__main__":
  unittest.main()
