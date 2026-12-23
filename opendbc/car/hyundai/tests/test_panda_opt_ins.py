"""The three panda opt-ins together (standstill engage, lead smoothing, lane change icons) beside the angle steering restart
(angle_echo.py): they send nothing on 0xCB, so with lost and refused commands every command and verdict is the one without them."""
import unittest

from opendbc.car.hyundai.standstill_engage import STOPPED_FRAMES
from opendbc.car.hyundai.tests.test_angle_echo import LossyLoop, lane_change, longest_without_steering, turn
from opendbc.car.hyundai.values import Buttons
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

OPT_INS = (ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH |
           ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON)


class BundleLoop(LossyLoop):
  def __init__(self, kph, seed=0, on=True, at_a_stop=False):
    self.on, self.at_a_stop = on, at_a_stop
    libsafety_py.libsafety.set_alternative_experience(OPT_INS if on else 0)
    super().__init__(kph, seed)

  def rx(self, dt=10_000_000, cam_delay=None):
    if self.cs is None and self.on:  # before the first frame, as card
      self.CI.CS.standstill_engage.enabled = self.CI.CS.lead_smooth.enabled = self.CI.CC.lca_icon = True
    if self.bench.pt.counters.get(0x1CF) == 15:
      self.bench.pt.counters[0x1CF] = 0  # the car's button counter runs 0-14
    return super().rx(dt, cam_delay)

  def frame(self, request, lose=False, steer=True):
    out = super().frame(request, lose, steer)
    self.CI.CS.standstill_engage.openpilot(steer)
    return out

  def engage(self):
    if not self.at_a_stop:
      super().engage()
      return
    # the camera's MAIN off, stopped: one SET press, then pull away
    speed = self.cs.vEgoRaw
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    self.set_speed(0.)
    for button in (Buttons.NONE,) * (2 * STOPPED_FRAMES) + (Buttons.SET_DECEL,) * 20 + (Buttons.NONE,) * 2:
      self.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      self.frame(0., steer=False)
    self.set_speed(speed)


class TestPandaOptIns(unittest.TestCase):
  def tearDown(self):
    libsafety_py.libsafety.set_alternative_experience(0)

  def drive(self, kph, request, lost=(), refused=(), frames=330, **kw):
    loop = BundleLoop(kph, seed=len(lost), **kw)
    loop.log.clear()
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

  def test_restart_after_a_standstill_press(self):
    for kph in (5, 20, 46, 80):
      for burst in (0, 1, 3, 8):
        with self.subTest(kph=kph, burst=burst):
          loop = self.drive(kph, turn, range(60, 60 + burst), at_a_stop=True)
          self.assertTrue(loop.lib.get_controls_allowed())
          self.assertFalse(loop.lib.get_acc_main_on())
          self.assertTrue(loop.cs.cruiseState.available)
          self.assertLessEqual(longest_without_steering(loop.log), burst + 5 if burst else 0)
          self.assertEqual((2, 1), loop.log[-1][1:3])
          self.assertLess(abs(loop.log[-1][3] - turn(kph, 330)), 1.)


if __name__ == "__main__":
  unittest.main()
