"""The four panda opt-ins together (standstill engage, lead smoothing, lane change icons, the watched chime) beside the angle steering restart
(angle_echo.py), with both cluster frames live: they send nothing on 0xCB, so with
lost and refused commands every command and verdict is the one without them."""
import unittest

from opendbc.car.hyundai.hyundaicanfd import _field
from opendbc.car.hyundai.tests.test_angle_echo import LossyLoop, lane_change, longest_without_steering, turn
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import CCNC
from opendbc.car.hyundai.tests.test_lead_smooth import CARS, CarsLoop
from opendbc.car.hyundai.values import Buttons
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

OPT_INS = (ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH |
           ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_WATCHED_CHIME)


class BundleLoop(LossyLoop, CarsLoop):
  def __init__(self, kph, seed=0, on=True, press_kph=None):
    self.on, self.press_kph = on, press_kph  # SET at that speed with the camera's MAIN off
    self.copies: list[bytes] = []  # openpilot's 0x161 copies the panda let through
    super().__init__(kph, seed)

  def rx(self, dt=10_000_000, cam_delay=None):
    if self.cs is None and self.on:  # before the first frame, as card
      self.CI.CS.standstill_engage.enabled = self.CI.CS.lead_smooth.enabled = self.CI.CC.lca_icon = self.CI.CC.driver_attentive = True
      self.CI.CC.lca_gray = (False, False)  # card says that both sides may be green
    if self.bench.pt.counters.get(0x1CF) == 15:
      self.bench.pt.counters[0x1CF] = 0  # the car's button counter runs 0-14
    return super().rx(dt, cam_delay)

  def start_cars(self, opt_ins):
    super().start_cars(opt_ins)
    lib = self.lib

    class Lib:
      def __getattr__(_, name):
        return getattr(lib, name)

      def safety_tx_hook(_, pkt):
        ok = lib.safety_tx_hook(pkt)
        if pkt.addr in (CARS, CCNC):
          assert ok
          if pkt.addr == CCNC:
            self.copies.append(bytes(pkt.data[0:32]))
        return ok
    self.lib = Lib()

  def frame(self, request, lose=False, steer=True):
    self.lead = 0 if self.now % 100 < 20 else 2  # the camera loses the lead for 0.2 s every second
    out = super().frame(request, lose, steer)
    self.CI.CS.standstill_engage.openpilot(steer)
    self.CI.CS.standstill_engage.panda_state(self.lib.get_controls_allowed(), self.bench.t + 1)
    return out

  def engage(self):
    # the display frames from here on, in both arms, before controls
    self.start_cars(OPT_INS if self.on else 0)
    for _ in range(100):
      self.frame(0., steer=False)
    if self.press_kph is None:
      super().engage()
      return
    # the camera's MAIN off: one SET press, then on to the drive's speed
    speed = self.cs.vEgoRaw
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    self.set_speed(self.press_kph / 3.6)
    for button in (Buttons.NONE,) * 20 + (Buttons.SET_DECEL,) * 20 + (Buttons.NONE,) * 2:
      self.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      self.frame(0., steer=False)
    self.set_speed(speed)


class TestPandaOptIns(unittest.TestCase):
  def tearDown(self):
    libsafety_py.libsafety.set_alternative_experience(0)

  def drive(self, kph, request, lost=(), refused=(), frames=330, **kw):
    loop = BundleLoop(kph, seed=len(lost), **kw)
    loop.log.clear()
    loop.shown.clear()
    loop.copies.clear()
    for i in range(frames):
      loop.refuse = lambda level, i=i: level == 2 and i in refused
      loop.frame(request(kph, i), lose=i in lost)
    return loop

  def test_restart_is_the_one_without_them(self):
    for kph in (5, 46, 120):
      for request in (lane_change, turn):
        for lost, refused in (((), ()), (range(20, 21), ()), (range(40, 43), ()), (range(60, 68), ()), ((), range(30, 36)), (range(50, 52), range(52, 58))):
          with self.subTest(kph=kph, request=request.__name__, lost=lost, refused=refused):
            on, off = (self.drive(kph, request, lost, refused, on=x) for x in (True, False))
            self.assertEqual(off.log, on.log)
            self.assertEqual(off.copies_refused, on.copies_refused)
            # both features were at work meanwhile: the lead never left the cluster, and the icons were on
            # (None: the camera's own 0x162 once, when openpilot's was lost with a long burst)
            gone = {None} if len(lost) == 8 else set()
            self.assertEqual(({4} | gone, {0, 4} | gone), (set(on.shown), set(off.shown)))
            self.assertEqual(({2}, {0, 2}), tuple({_field(d, (184, 5)) for d in x.copies} for x in (on, off)))
            self.assertEqual(({(2, 2)}, {(0, 0)}), tuple({(_field(d, (228, 3)), _field(d, (232, 3))) for d in x.copies} for x in (on, off)))

  def test_restart_after_a_main_off_press(self):
    for kph, press_kph in ((5, 0), (20, 0), (46, 0), (80, 0), (5, 5), (46, 46), (80, 80)):
      for burst in (0, 1, 3, 8):
        with self.subTest(kph=kph, press_kph=press_kph, burst=burst):
          loop = self.drive(kph, turn, range(60, 60 + burst), press_kph=press_kph)
          self.assertTrue(loop.lib.get_controls_allowed())
          self.assertFalse(loop.lib.get_acc_main_on())
          self.assertTrue(loop.cs.cruiseState.available)
          self.assertLessEqual(longest_without_steering(loop.log), burst + 5 if burst else 0)
          self.assertEqual((2, 1), loop.log[-1][1:3])
          self.assertLess(abs(loop.log[-1][3] - turn(kph, 330)), 1.)


if __name__ == "__main__":
  unittest.main()
