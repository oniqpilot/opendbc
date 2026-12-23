"""Standstill engage (hyundai_canfd.h): one physical SET / RES press at a full stop enters controls with the camera's MAIN off."""
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
import opendbc.safety.tests.common as common
from opendbc.safety.tests.hyundai_common import Buttons
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_angle import TestHyundaiCanfdAngleSteeringLong, cluster_copy, cluster_frame

MODE = CarParams.SafetyModel.hyundaiCanfd
PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.LONG | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
STANDSTILL = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE
MOVING_RAW = 13  # one above HYUNDAI_STANDSTILL_THRSLD, 0.03125 kph


class Bench:
  """The car's frames at their real rates on the safety clock: everything the RX checks need, in 10 ms steps"""

  def __init__(self, param=PARAM, alt_exp=STANDSTILL, t0=1000):
    self.lib = libsafety_py.libsafety
    self.lib.init_tests()
    self.lib.safety_alternative_experience(alt_exp)
    assert self.lib.set_safety_hooks(MODE, param) == 0
    self.packer, self.camera = common.CANPackerSafety("hyundai_canfd_generated"), common.CANPackerSafety("hyundai_canfd_generated")
    self.now, self.n, self.counter = t0, 0, 0
    self.camera_main, self.button, self.main, self.brake, self.speed = 0, Buttons.NONE, 0, 0, 0
    self.off = set()  # frames that stopped
    self.lib.set_timer(t0)

  def rx(self, name, bus, values, packer=None, corrupt=False):
    msg = (packer or self.packer).make_can_msg_safety(name, bus, values)
    if corrupt:
      msg.data[0] ^= 0xFF
    return self.lib.safety_rx_hook(msg)

  def wheels(self, **kw):
    speeds = self.speed if isinstance(self.speed, tuple) else (self.speed,) * 4
    return self.rx("WHEEL_SPEEDS", 0, {f"WHL_Spd{p}Val": s * 0.03125 for p, s in zip(("FL", "FR", "RL", "RR"), speeds, strict=True)}, **kw)

  def scc(self, **kw):
    return self.rx("SCC_CONTROL", 2, {"MainMode_ACC": self.camera_main}, self.camera, **kw)

  def buttons(self, bus=0):
    self.counter = (self.counter + 1) % 15  # as the car's, never 15
    return self.rx("CRUISE_BUTTONS", bus, {"CRUISE_BUTTONS": self.button, "ADAPTIVE_CRUISE_MAIN_BTN": self.main, "COUNTER": self.counter})

  def step(self, ticks=1):
    for _ in range(ticks):
      self.now = (self.now + 10000) % 2**32
      self.lib.set_timer(self.now)
      if "wheels" not in self.off:
        self.wheels()
      if "mdps" not in self.off:
        self.rx("MDPS", 0, {})
      if "gas" not in self.off:
        self.rx("ACCELERATOR", 0, {})
      if self.n % 2 == 0:
        if "scc" not in self.off:
          self.scc()
        if "lfa" not in self.off:
          self.rx("LFA_ALT", 2, {}, self.camera)
        if "tcs" not in self.off:
          self.rx("TCS", 0, {"DriverBraking": self.brake})
        if "buttons" not in self.off:
          self.buttons()
      self.n += 1
    return self

  def press(self, button=Buttons.SET, ticks=8):
    self.button = button
    self.step(ticks)
    self.button = Buttons.NONE
    return self.step(2)

  @property
  def on(self):
    return bool(self.lib.get_controls_allowed())

  @property
  def driver_main(self):
    return bool(self.lib.safety_a.state.hyundai_driver_main)


class TestStandstillEngage(unittest.TestCase):
  def bench(self, **kw):
    return Bench(**kw).step(20)

  def engaged(self, button=Buttons.SET):
    b = self.bench().press(button)
    self.assertTrue(b.on)
    self.assertTrue(b.driver_main)
    return b

  def assert_off(self, b, msg=None):
    self.assertFalse(b.on, msg)
    b.step(1)
    self.assertFalse(b.driver_main, msg)
    self.assertFalse(b.on, msg)

  def tearDown(self):
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)

  def test_wheels_stop_and_return_during_the_press(self):
    # last wheel frame at 0 ms, SET at 80 and 98 ms while it is still fresh, the next wheel frame at back ms, the release at 117 ms
    for back, on in ((99, True), (100, False), (110, False)):
      for turn in (False, True):  # the saved tick two older, as after a whole turn of the timer: at 99 ms only it tells
        with self.subTest(back=back, turn=turn):
          b = self.bench()
          t0 = b.now

          def at(ms, b=b, t0=t0):
            b.now = t0 + ms * 1000
            b.lib.set_timer(b.now)
          b.wheels()
          for ms, button in ((20, Buttons.NONE), (40, Buttons.NONE), (60, Buttons.NONE), (80, Buttons.SET), (98, Buttons.SET)):
            at(ms)
            b.scc()
            b.button = button
            b.buttons()
          if turn:
            for side in (b.lib.safety_a, b.lib.safety_b):
              side.state.hyundai_standstill_wheel_tick = (side.state.hyundai_standstill_wheel_tick - 2) % 2**32
          at(back)
          b.wheels()
          at(117)
          b.scc()
          b.button = Buttons.NONE
          b.buttons()
          self.assertEqual(on and not turn, b.on)

  def test_press_over_any_counter(self):
    for phase in range(15):  # held 160 ms to 400 ms, over the wrap from 14 to 0 or not
      for ticks in (16, 40):
        with self.subTest(phase=phase, ticks=ticks):
          b = Bench()
          b.step(20 + 2 * phase)
          self.assertTrue(b.press(ticks=ticks).on)

  def test_one_press_engages(self):
    for button in (Buttons.SET, Buttons.RESUME):
      b = self.bench()
      b.button = button
      b.step(8)
      self.assertFalse(b.on, "held, not released")
      b.button = Buttons.NONE
      b.step(2)
      self.assertTrue(b.on, button)
      self.assertTrue(b.driver_main)
      self.assertFalse(b.lib.get_acc_main_on(), "the camera's MAIN stays what the camera says")
      b.speed = 400  # it drives off and stays on, the camera's MAIN still off
      b.step(500)
      self.assertTrue(b.on)

  def test_brake_held_at_the_stop(self):
    # as with the camera's MAIN: a brake held since before the press does not refuse, its next press exits
    b = self.bench()
    b.brake = 1
    b.step(20).press()
    self.assertTrue(b.on)
    b.brake = 0
    b.step(20)
    self.assertTrue(b.on)
    b.brake = 1
    b.step(2)
    self.assert_off(b)

  def test_off_without_the_flag_or_the_exact_mode(self):
    H = HyundaiSafetyFlags
    for param, alt_exp in ((PARAM, 0), (PARAM, STANDSTILL ^ 0x7FFF),  # every other experience bit
                           ):
      self.assertFalse(self.bench(param=param, alt_exp=alt_exp).press().on, (int(param), alt_exp))
    # no angle steering: no MAIN gate, the press enters controls as it always did, not by this rule
    for alt_exp in (0, STANDSTILL):
      b = self.bench(param=PARAM & ~H.CANFD_ANGLE_STEERING, alt_exp=alt_exp).press()
      self.assertTrue(b.on)
      self.assertFalse(b.driver_main)
    # alt buttons: 0x1AA carries the buttons, never this rule
    b = self.bench(param=PARAM | H.CANFD_ALT_BUTTONS)
    for button in (Buttons.NONE, Buttons.SET, Buttons.NONE):
      b.rx("CRUISE_BUTTONS_ALT", 0, {"CRUISE_BUTTONS": button})
      b.step(2)
    self.assertFalse(b.on)
    # stock longitudinal: controls follow the camera's cruise only
    self.assertFalse(self.bench(param=PARAM & ~H.LONG).press().on)

  def test_moving_refuses(self):
    # one wheel over the threshold at the press, while held, or at the release
    for wheel in range(4):
      rolling = tuple(MOVING_RAW if i == wheel else 0 for i in range(4))
      b = self.bench()
      b.speed = rolling
      b.step(2).press()
      self.assertFalse(b.on, "moving throughout")
      b = self.bench()
      b.speed = rolling
      b.step(2)
      b.button = Buttons.SET
      b.step(4)
      b.speed = 0
      b.step(4)
      b.button = Buttons.NONE
      b.step(2)
      self.assertFalse(b.on, "pressed while moving, released at the stop")
      b = self.bench()
      b.button = Buttons.SET
      b.step(4)
      b.speed = rolling
      b.step(2)
      b.button = Buttons.NONE
      b.step(2)
      self.assertFalse(b.on, "released while moving")
      b = self.bench()
      b.button = Buttons.SET
      b.step(4)
      b.speed = rolling
      b.step(2)
      b.speed = 0
      b.step(2)
      b.button = Buttons.NONE
      b.step(2)
      self.assertFalse(b.on, "moved while held")
      b.press()
      self.assertTrue(b.on, "a new press at the stop")
    b = self.bench()
    b.speed = MOVING_RAW - 1
    self.assertTrue(b.step(2).press().on, "at the standstill threshold")

  def test_anything_between_two_button_frames_drops_the_press(self):
    def moved(b):
      b.speed = (0, 0, MOVING_RAW, 0)
      b.wheels()
      b.speed = 0
      b.wheels()

    def main_blink(b):
      b.camera_main = 1
      b.scc()
      b.camera_main = 0
      b.scc()

    def bad_scc(b):
      b.scc(corrupt=True)
      b.scc()

    def bad_wheels(b):
      b.wheels(corrupt=True)
      b.wheels()

    def stale_mdps(b):
      for _ in range(10):
        b.rx("MDPS", 0, {})
      b.scc()

    def brake(b):
      b.rx("TCS", 0, {"DriverBraking": 1})

    def missing_frame(b):
      b.counter = (b.counter + 1) % 15  # a frame the panda never gets

    def nothing(b):
      b.wheels()
      b.scc()

    for between in (nothing, moved, main_blink, bad_scc, bad_wheels, stale_mdps, brake, missing_frame):
      for when in ("idle", "held"):
        with self.subTest(between=between.__name__, when=when):
          b = self.bench()
          b.step(1)
          b.button = Buttons.NONE
          b.buttons()
          if when == "idle":
            between(b)
          b.button = Buttons.SET
          b.buttons()
          if when == "held":
            between(b)
          b.button = Buttons.NONE
          b.buttons()
          # with no button down there is no press to drop, but the frame before it must still count
          self.assertEqual(between is nothing, b.on)
          self.assertEqual(b.on, b.driver_main)

  def test_exits_outside_the_rx_hook(self):
    b = self.engaged()
    for _ in range(3):
      self.assertTrue(b.driver_main)
      b.lib.safety_heartbeat_check()
    self.assertFalse(b.on or b.driver_main)
    b = self.engaged()
    b.lib.set_timer(b.now + 1_000_001)
    b.lib.safety_tick()
    self.assertFalse(b.on or b.driver_main)

  def test_press_must_be_fresh(self):
    # a button already held when the frames start, or since before the stop, is no press
    b = Bench()
    b.button = Buttons.SET
    b.step(20)
    b.button = Buttons.NONE
    b.step(2)
    self.assertFalse(b.on)
    self.assertTrue(b.press().on)

  def test_button_changes_drop_the_press(self):
    for seq in ((Buttons.SET, Buttons.RESUME), (Buttons.RESUME, Buttons.SET), (Buttons.CANCEL, Buttons.SET),
                (Buttons.SET, Buttons.CANCEL), (3, Buttons.SET), (Buttons.SET, 3), (Buttons.SET, 7), (3,), (5,), (6,), (7,)):
      b = self.bench()
      for button in seq:
        b.button = button
        b.step(4)
      b.button = Buttons.NONE
      b.step(2)
      self.assertFalse(b.on, seq)
      self.assertTrue(b.press().on, seq)

  def test_main_button_drops_the_press(self):
    for when in ("before", "with", "after"):
      b = self.bench()
      b.main = int(when == "before")
      b.button = Buttons.NONE if when == "before" else Buttons.SET
      b.step(4)
      if when != "before":
        b.main = 1
        b.step(2)
        b.main = 0
      else:
        b.button, b.main = Buttons.SET, 0
      if when != "after":
        b.step(4)
      b.button = Buttons.NONE
      b.step(2)
      self.assertFalse(b.on, when)
    b = self.bench()
    b.button = Buttons.SET
    b.step(4)
    b.button, b.main = Buttons.NONE, 1  # released into MAIN
    b.step(2)
    b.main = 0
    b.step(2)
    self.assertFalse(b.on)

  def test_gap_in_the_button_frames_drops_the_press(self):
    # frame spacing at the press, while held and at the release: 100 ms ends it
    for state in ("idle", "held"):
      for gap_us, granted in ((99999, True), (100000, False)):
        b = self.bench()
        b.off = {"buttons", "wheels", "scc", "mdps"}
        t = b.now

        def at(us, button, b=b):
          for name in ("wheels", "scc"):
            b.lib.set_timer(us - 1000)
            getattr(b, name)()
          b.lib.set_timer(us)
          b.button = button
          b.buttons()
        at(t + 10000, Buttons.NONE)
        first = gap_us if state == "idle" else 20000
        # keep the camera inside its own 100 ms while the buttons are silent
        b.lib.set_timer(t + 10000 + first // 2)
        b.scc()
        at(t + 10000 + first, Buttons.SET)
        second = gap_us if state == "held" else 20000
        b.lib.set_timer(t + 10000 + first + second // 2)
        b.scc()
        at(t + 10000 + first + second, Buttons.NONE)
        self.assertEqual(granted, b.on, (state, gap_us))

  def test_gap_as_long_as_the_timer_wraps(self):
    # 2**32 us later the microsecond timer reads the same: the 1 Hz tick count still ends the press
    b = self.bench()
    b.button = Buttons.SET
    b.step(4)
    b.lib.safety_tick()
    b.lib.safety_tick()
    b.button = Buttons.NONE
    b.step(2)
    self.assertFalse(b.on)

  def test_wheel_speeds_must_be_live_and_valid(self):
    # the stop is only known from recent, valid wheel speeds
    for age_us, granted in ((99999, True), (100000, False)):
      b = self.bench()
      b.step(1)
      b.off = {"wheels", "buttons"}
      b.wheels()
      t = b.now
      for us, button in ((0, Buttons.NONE), (50000, Buttons.SET), (age_us, Buttons.NONE)):
        b.lib.set_timer(t + us)
        b.scc()
        b.button = button
        b.buttons()
      self.assertEqual(granted, b.on, age_us)
    b = self.bench()
    b.button = Buttons.SET
    b.step(4)
    b.wheels(corrupt=True)
    b.button = Buttons.NONE
    b.buttons()
    self.assertFalse(b.on, "invalid wheel speeds")
    # never seen since the mode was set: vehicle_moving is false by default
    b = Bench()
    b.off = {"wheels"}
    b.step(20).press()
    self.assertFalse(b.lib.get_vehicle_moving())
    self.assertFalse(b.on)

  def test_camera_main_must_be_known_off(self):
    b = Bench()
    b.off = {"scc"}
    self.assertFalse(b.step(20).press().on, "camera never seen")
    # it went silent: stale by the clock and by the MDPS frames
    for off in ({"scc"}, {"scc", "mdps"}):
      b = self.bench()
      b.off = off
      b.step(12)
      self.assertFalse(b.press().on, off)
      b.off = set()
      b.step(2)
      self.assertTrue(b.press().on, "the camera is back")
    # an invalid frame while the button is held
    b = self.bench()
    b.button = Buttons.SET
    b.step(4)
    b.scc(corrupt=True)
    b.button = Buttons.NONE
    b.buttons()
    self.assertFalse(b.on)

  def test_stale_by_mdps_frames_alone(self):
    # ten MDPS frames without the camera, inside its 100 ms on the clock
    b = self.bench()
    b.off = {"scc", "buttons"}
    b.button = Buttons.SET
    b.buttons()
    for _ in range(10):
      b.rx("MDPS", 0, {})
    b.button = Buttons.NONE
    b.buttons()
    self.assertFalse(b.on)
    b = self.engaged()
    b.scc()
    for _ in range(9):
      b.rx("MDPS", 0, {})
    self.assertTrue(b.on)
    b.rx("MDPS", 0, {})
    self.assertFalse(b.driver_main)
    self.assert_off(b)

  def test_every_exit_ends_it(self):
    def cancel(b):
      b.button = Buttons.CANCEL
      b.step(2)
      b.button = Buttons.NONE

    def main(b):
      b.main = 1
      b.step(2)
      b.main = 0

    def brake(b):
      b.brake = 1
      b.step(2)
      b.brake = 0

    def silent(name):
      def f(b):
        b.off = {name}
        b.step(12)
        b.off = set()
      return f

    def lagging(name):
      def f(b):
        b.off = {name}
        b.step(110)
        b.lib.safety_tick()
        b.off = set()
      return f

    def heartbeat(b):
      b.lib.safety_heartbeat(False)
      for _ in range(3):
        b.lib.safety_heartbeat_check()

    def bad(name):
      return lambda b: getattr(b, name)(corrupt=True)

    exits = dict(cancel=cancel, main=main, brake=brake, camera_silent=silent("scc"), heartbeat=heartbeat, bad_scc=bad("scc"),
                 bad_wheels=bad("wheels"), **{f"{n}_lagging": lagging(n) for n in ("wheels", "gas", "tcs", "buttons", "mdps", "lfa")})
    for name, leave in exits.items():
      for speed in (0, 400):
        with self.subTest(name=name, speed=speed):
          b = self.engaged()
          b.speed = speed
          b.step(10)
          self.assertTrue(b.on)
          leave(b)
          self.assert_off(b, (name, speed))
          b.step(20)
          self.assertFalse(b.on, "it stays off")
          if speed:
            self.assertFalse(b.press().on, "moving: not without the camera's MAIN")
          else:
            self.assertTrue(b.press().on, "the next press at the stop")

  def test_exit_and_press_between_frames(self):
    # controls end outside the RX hook (heartbeat) and nothing but a moving release follows: no way back in
    b = self.engaged()
    b.speed = 400
    b.step(4)
    for _ in range(3):
      b.lib.safety_heartbeat_check()
    b.button = Buttons.SET
    b.buttons()
    b.button = Buttons.NONE
    b.buttons()
    self.assertFalse(b.on)
    self.assertFalse(b.driver_main)

  def test_a_new_press_while_engaged(self):
    b = self.engaged()
    for speed in (0, 400):  # +/- on the set speed
      b.speed = speed
      b.step(4)
      for button in (Buttons.SET, Buttons.RESUME):
        b.press(button)
        self.assertTrue(b.on)
        self.assertTrue(b.driver_main)

  def test_the_cameras_main_takes_over(self):
    # MAIN pressed while driving: controls exit at the press, the camera turns its MAIN on, SET enters under the camera's gate
    b = self.engaged()
    b.speed = 400
    b.step(4)
    b.main = 1
    b.step(2)
    self.assertFalse(b.on)
    b.main, b.camera_main = 0, 1
    b.step(4)
    self.assertFalse(b.on)
    self.assertTrue(b.press().on)
    self.assertFalse(b.driver_main)
    b.camera_main = 0
    b.step(2)
    self.assertFalse(b.on)
    # the camera's MAIN coming on by itself: it is the gate from then on
    b = self.engaged()
    b.camera_main = 1
    b.step(2)
    self.assertTrue(b.on)
    self.assertFalse(b.driver_main)
    b.camera_main = 0
    b.step(2)
    self.assertFalse(b.on)

  def test_main_on_is_unchanged(self):
    b = Bench()
    b.camera_main = 1
    b.step(20)
    b.speed = 400
    b.step(4).press()
    self.assertTrue(b.on)
    self.assertFalse(b.driver_main)
    b.main = 1  # the camera's MAIN decides, not the button
    b.step(2)
    self.assertTrue(b.on)
    b.main, b.camera_main = 0, 0
    b.step(2)
    self.assertFalse(b.on)

  def test_only_the_cars_button_frame(self):
    # the other buses: no press
    for bus in (1, 2):
      b = self.bench()
      b.off = {"buttons"}
      for button in (Buttons.NONE, Buttons.SET, Buttons.NONE):
        b.button = button
        b.buttons(bus)
        b.step(1)
      self.assertFalse(b.on, bus)

  def test_openpilot_never_grants_controls(self):
    # Carrot's panda enters controls on an engaged host SCC_CONTROL; this one never does, pressed or not
    b = self.bench()
    for held in (Buttons.NONE, Buttons.SET):
      b.button = held
      b.step(4)
      for mode in range(8):
        for accel in (0, -1.0, 1.0):
          msg = b.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": mode, "aReqRaw": accel, "aReqValue": accel, "MainMode_ACC": 1})
          self.assertEqual(mode == 0 and accel == 0, bool(b.lib.safety_tx_hook(msg)), (held, mode, accel))
          self.assertFalse(b.on)
      for button in range(8):
        self.assertFalse(b.lib.safety_tx_hook(b.packer.make_can_msg_safety("CRUISE_BUTTONS", 2, {"CRUISE_BUTTONS": button})))
      self.assertFalse(b.on)

  def test_accel_limits_are_the_same(self):
    b = self.engaged()
    for accel, ok in ((2.0, True), (2.01, False), (-3.5, True), (-3.51, False)):
      msg = b.packer.make_can_msg_safety("SCC_CONTROL", 0, {"ACCMode": 1, "aReqRaw": accel, "aReqValue": accel})
      self.assertEqual(ok, bool(b.lib.safety_tx_hook(msg)), accel)

  def test_cluster_copy_follows_it(self):
    # white and gray need MAIN: the driver's press stands in for it while its controls last, then one grace copy
    def copy(b, counter, color):
      cam = cluster_frame(counter, {"SETSPEED": 0, "SETSPEED_HUD": 0, "SETSPEED_SPEED": 0, "LFA_ICON": 0})
      b.lib.safety_rx_tx_hook(libsafety_py.make_CANPacket(0x161, 2, cam), libsafety_py.ffi.new("CANPacket_t *"))
      return bool(b.lib.safety_tx_hook(cluster_copy(cam, setspeed=color, hud=color, speed=40)))

    b = self.bench()
    self.assertFalse(copy(b, 0, 1))
    b.press()
    self.assertTrue(copy(b, 1, 1), "gray: brake still held")
    self.assertTrue(copy(b, 2, 3), "white")
    b.main = 1
    b.step(2)
    b.main = 0
    self.assertTrue(copy(b, 3, 3), "the blocked frame's copy")
    self.assertFalse(copy(b, 4, 3))
    self.assertFalse(copy(b, 5, 1))

  def test_reset_by_init(self):
    b = self.engaged()
    b.lib.set_safety_hooks(MODE, PARAM)
    self.assertFalse(b.on)
    self.assertFalse(b.driver_main)
    # and a held button does not survive it
    b.button = Buttons.SET
    b.step(4)
    b.lib.set_safety_hooks(MODE, PARAM)
    b.step(4)
    b.button = Buttons.NONE
    b.step(2)
    self.assertFalse(b.on)


class TestHyundaiCanfdAngleSteeringLongStandstill(TestHyundaiCanfdAngleSteeringLong):
  """every angle-steering rule of the mode, with the opt-in on"""

  def setUp(self):
    super().setUp()
    self.safety.safety_alternative_experience(STANDSTILL)
    self._reset_safety_hooks()  # reads the opt-in
    self.safety.init_tests()


if __name__ == "__main__":
  unittest.main()
