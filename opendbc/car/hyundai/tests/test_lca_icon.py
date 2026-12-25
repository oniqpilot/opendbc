import itertools
import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.hyundaicanfd import _field, create_ccnc_copy
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import Loop
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE

LEFT, RIGHT = (228, 3), (232, 3)
LFA = (224, 3)
CAN = SimpleNamespace(ECAN=0, CAM=2)


class LcaLoop(Loop):
  def __init__(self, on=True, alpha_long=True):
    super().__init__(alpha_long=alpha_long)
    self.lib.set_alternative_experience(ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON if on else 0)
    assert self.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.CP.safetyConfigs[-1].safetyParam) == 0
    self.lib.init_tests()
    self.CI.CC.lca_icon = on
    self.CI.CC.lca_gray = (False, False)
    self.cluster_values = {}
    self.set_speed(10.)
    for _ in range(10):
      self.step()

  def drive(self):
    self.engage()
    self.start_steering(set_speed_kph=40.)

  def blindspot(self, left, right):
    self.bench.cam_values["ADAS_CMD_50_50ms"] = {"BCW_LtIndSta": left, "BCW_RtIndSta": right}

  def icons(self, n=20, **kw):
    """the lane change icons the cluster receives over n steps, after the frame already on its way"""
    start = len(self.cluster)
    for _ in range(n):
      self.step(**{"set_speed_kph": 40., "angle": self.measured(), **kw})
    return [(_field(d, LEFT), _field(d, RIGHT)) for _, d in self.cluster[start + 1:]]


STEER = {"enabled": True, "lat_active": True, "long_active": True}


class TestLcaIcon(unittest.TestCase):
  def tearDown(self):
    self.loop.lib.set_alternative_experience(0)

  def test_only_the_icons_change(self):
    self.loop = LcaLoop()
    cam = bytes(range(32, 61)) + bytes([0x35, 62, 63])
    for blind in itertools.product((False, True), repeat=2):
      for engaged, steering in ((True, True), (True, False)):
        base = create_ccnc_copy(CAN, cam, engaged, True, 40, steering).dat
        dat = create_ccnc_copy(CAN, cam, engaged, True, 40, steering, lca_gray=blind).dat
        diff = int.from_bytes(base[2:], "little") ^ int.from_bytes(dat[2:], "little")
        self.assertEqual(0, diff & ~((7 << 212) | (7 << 216)))
        self.assertEqual(tuple(1 if b else 2 for b in blind), (_field(dat, LEFT), _field(dat, RIGHT)))

  def test_bit_above_the_icon(self):
    # the camera sets bit 231 or 235: that side stays as it is, and the panda takes the copy
    self.loop = loop = LcaLoop()
    loop.drive()
    for left, right in ((8, 0), (0, 12), (9, 15)):
      loop.cluster_values = {"LCA_LEFT_ICON": left, "LCA_RIGHT_ICON": right}
      loop.icons(6, **STEER)
      start = len(loop.cluster)
      loop.icons(40, **STEER)
      shown = {(_field(d, (228, 4)), _field(d, (232, 4))) for _, d in loop.cluster[start:]}
      self.assertEqual({(left or 2, right or 2)}, shown)
    self.assertEqual([], loop.refused)

  def test_on_while_driving(self):
    for alpha_long in (True, False):
      self.loop = loop = LcaLoop(alpha_long=alpha_long)
      self.assertEqual({(0, 0)}, set(loop.icons()))
      loop.drive()
      self.assertEqual({(2, 2)}, set(loop.icons(100, **STEER)))
      for left, right in ((1, 0), (0, 2), (1, 1), (0, 0)):
        loop.blindspot(left, right)
        self.assertEqual({(1 if left else 2, 1 if right else 2)}, set(loop.icons(**STEER)))
      # engaged but not steering for another reason than a stop: off
      self.assertEqual({(0, 0)}, set(loop.icons(40, enabled=True, long_active=True)[3:]))
      self.assertEqual([], loop.refused)

  def test_gray_as_card_says(self):
    self.assertEqual((True, True), Loop().CI.CC.lca_gray)  # until card has said anything
    self.loop = loop = LcaLoop()
    loop.drive()
    for gray in ((True, False), (False, True), (True, True), (False, False)):
      loop.CI.CC.lca_gray = gray
      self.assertEqual({tuple(1 if g else 2 for g in gray)}, set(loop.icons(**STEER)))
    loop.blindspot(1, 0)  # seen here before card hears of it from modeld
    self.assertEqual({(1, 2)}, set(loop.icons(**STEER)))
    self.assertEqual([], loop.refused)

  def test_off_through_a_stop(self):
    # as the LFA icon: the user asked for both marks to go together
    self.loop = loop = LcaLoop()
    loop.drive()
    paused = {"enabled": True, "long_active": True}  # controlsd stops steering from 0.3 m/s down
    for speed in (0.25, 0., 0.25):
      loop.set_speed(speed)
      loop.icons(200, **paused)  # vEgo is filtered, for controlsd too
      self.assertEqual({(0, 0)}, set(loop.icons(60, **paused)))
    self.assertNotIn(2, {_field(d, LFA) for _, d in loop.cluster[-10:]})
    # pulling away: on with the wheel, once the start is no longer held
    loop.set_speed(10.)
    frames = len(loop.cluster)
    loop.icons(12, **STEER | {"angle": loop.measured() + 20})
    self.assertFalse(loop.CI.CC.lat_active_sent)
    loop.start_steering(set_speed_kph=40.)
    self.assertEqual({(2, 2)}, set(loop.icons(60, **STEER)))
    shown = [(_field(d, LFA) == 2, _field(d, LEFT) == 2, _field(d, RIGHT) == 2) for _, d in loop.cluster[frames:]]
    self.assertEqual([(False,) * 3, (True,) * 3], [k for k, _ in itertools.groupby(shown)])  # all three at once
    self.assertEqual({1}, {(b[2] - a[2]) & 0xFF for a, b in itertools.pairwise([d for _, d in loop.cluster[frames:]])})  # every camera frame, once
    self.assertEqual({(0, 0)}, set(loop.icons()))  # disengaged
    self.assertEqual([], loop.refused)

  def test_off_on_a_steering_fault(self):
    # the copy that sees the fault shows the camera's, though the request, a loop old, still asks to steer
    first = 0
    for phase in range(5):
      self.loop = loop = LcaLoop()
      loop.drive()
      self.assertEqual({(2, 2)}, set(loop.icons(**STEER)))
      for _ in range(phase):  # of the camera's 5 frame period: one of them has its copy on the frame that sees the fault
        loop.step(**STEER, set_speed_kph=40., angle=loop.measured())
      loop.bench.values['MDPS']['MDPS_LkaFailSta'] = 1
      for _ in range(10):
        start = len(loop.cluster)
        loop.step(**STEER, set_speed_kph=40., angle=loop.measured())
        if loop.cs.steerFaultTemporary:
          break
      self.assertTrue(loop.cs.steerFaultTemporary)
      first += len(loop.cluster) - start
      loop.icons(60, **STEER)
      self.assertEqual({(0, 0)}, {(_field(d, LEFT), _field(d, RIGHT)) for _, d in loop.cluster[start:]})
      loop.bench.values['MDPS']['MDPS_LkaFailSta'] = 0
      loop.icons(10, **STEER)
      self.assertEqual({(2, 2)}, set(loop.icons(60, **STEER)))
      self.assertEqual([], loop.refused)
    self.assertEqual(1, first)  # one phase

  def test_off(self):
    self.loop = loop = LcaLoop(on=False)
    loop.drive()
    loop.blindspot(1, 0)
    self.assertEqual({(0, 0)}, set(loop.icons(**STEER)))
    loop.cluster_values = {"LCA_LEFT_ICON": 4, "LCA_RIGHT_ICON": 1}
    self.assertEqual({(4, 1)}, set(loop.icons(**STEER)))
    self.assertEqual([], loop.refused)


if __name__ == "__main__":
  unittest.main()
