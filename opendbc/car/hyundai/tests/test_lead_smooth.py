"""The lead display smoothing through the real car port and the panda: camera frames in, both cluster frames out."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import _field
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import CAM
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import CCNC, Loop
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

CARS = 0x162


class CarsLoop(Loop):
  """Loop with the camera's 0x162 and the panda's replacement"""

  def start_cars(self, opt_ins):
    config = self.CP.safetyConfigs[-1]
    config.safetyParam |= int(HyundaiSafetyFlags.CANFD_CLUSTER_CARS)
    self.lib.set_alternative_experience(opt_ins)
    assert self.lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, config.safetyParam) == 0
    self.lib.init_tests()
    self.cluster_values = {}
    self.lead = 0
    self.shown = []  # LEAD of the panda's 0x162 replacement, one per camera frame; None: the camera's own went
    frames = self.bench.frames

    def with_cars():
      out = frames()
      if self.bench.counter % 5 == 0:
        self.cluster_values = {**self.cluster_values, "DISTANCE_LEAD": self.lead}
        values = {"LEAD": self.lead, "LEAD_DISTANCE": 40. if self.lead else 204.6, "COUNTER": self.cluster_counter}
        out.append(CanData(CARS, bytes(self.bench.pt.make_can_msg("CCNC_0x162", CAM, values)[1]), CAM))
      return out
    self.bench.frames = with_cars
    hook = self.lib.safety_rx_hook

    class Lib:
      """the RX hook runs the rx_tx hook too, as the panda does (fdcan.h)"""
      def __getattr__(_, name):
        return getattr(libsafety_py.libsafety, name)

      def safety_rx_hook(_, pkt):
        ret = hook(pkt)
        if (pkt.addr, pkt.bus) == (CARS, CAM):
          to_send = libsafety_py.ffi.new("CANPacket_t *")
          self.shown.append(_field(bytes(to_send.data[0:32]), (64, 5)) if self.lib.safety_rx_tx_hook(pkt, to_send) else None)
        return ret
    self.lib = Lib()


class LeadLoop(CarsLoop):
  def __init__(self, enabled=True):
    super().__init__(alpha_long=True)
    self.CI.CS.lead_smooth.enabled = enabled
    self.start_cars(ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH if enabled else 0)

  def run(self, lead, frames, **kw):
    """camera frames with this lead; the lead shown in each 0x162 and in each 0x161 copy"""
    self.lead = lead
    n, m = len(self.shown), len(self.cluster)
    for _ in range(frames * 5):
      for addr, *_, allowed in self.step(**kw):
        assert allowed or addr not in (CARS, CCNC)
    return self.shown[n:], [_field(dat, (184, 5)) for _, dat in self.cluster[m:]]


class TestLeadSmoothPort(unittest.TestCase):
  def test_both_frames_together(self):
    loop = LeadLoop()
    loop.run(0, 10)
    cars, copies = loop.run(2, 15)
    self.assertEqual([0] * 10 + [4] * 5, cars)
    self.assertEqual({0, 2}, set(copies))
    self.assertEqual([2] * 4, copies[-4:])
    cars, copies = loop.run(0, 15)
    self.assertEqual([4] * 15, cars)
    self.assertEqual([2] * 15, copies)
    cars, copies = loop.run(0, 10)
    self.assertEqual([4] * 4 + [0] * 6, cars)
    self.assertEqual([0] * 4, copies[-4:])
    self.assertEqual([], loop.refused)

  def test_warning(self):
    loop = LeadLoop()
    loop.run(0, 10)
    loop.run(2, 15)
    loop.cluster_values = {"FCA_ICON": 1}
    # the 0x162 beside the first warning can go before it
    cars, copies = loop.run(0, 4)
    self.assertEqual([0] * 3, cars[1:])
    self.assertEqual([0] * 4, copies)
    self.assertEqual([], loop.refused)

  def test_lane_change_arrow(self):
    for arrow in ("LCA_LEFT_ARROW", "LCA_RIGHT_ARROW"):
      loop = LeadLoop()
      loop.run(0, 10)
      loop.run(2, 15)
      loop.cluster_values = {arrow: 1}
      cars, copies = loop.run(0, 4)
      self.assertEqual([0] * 3, cars[1:])
      self.assertEqual([0] * 4, copies)
      self.assertEqual([], loop.refused)

  def test_off(self):
    loop = LeadLoop(enabled=False)
    loop.run(0, 10)
    self.assertEqual(([4] * 3, [2] * 3), loop.run(2, 3))
    self.assertEqual(([0] * 3, [0] * 3), loop.run(0, 3))
    self.assertEqual([], loop.refused)


if __name__ == "__main__":
  unittest.main()
