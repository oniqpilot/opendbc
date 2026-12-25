import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.cruise_icon import HOLD_FRAMES, SHOW_FRAMES, CruiseIcon
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_DISTANCE_CAR, CLUSTER_DISTANCE_LEAD, _field, _set_field, create_ccnc_copy

CAN = SimpleNamespace(ECAN=0, CAM=2)


class TestCruiseIcon(unittest.TestCase):
  def test_colors(self):
    for engaged, override, expected in ((True, False, (2, 2)), (True, True, (2, 1)), (False, False, (1, 1)), (False, True, (1, 1))):
      self.assertEqual(expected, CruiseIcon().update(True, engaged, override, True))
      self.assertEqual((expected[0], 0), CruiseIcon().update(True, engaged, override, False))
      self.assertIsNone(CruiseIcon().update(False, engaged, override, True))

  def test_the_car_ahead_does_not_blink(self):
    icon = CruiseIcon()

    def icon_after(lead, n):
      return [icon.update(True, True, False, lead)[1] for _ in range(n)]
    self.assertEqual([0], icon_after(False, 1))
    self.assertEqual([0] * (SHOW_FRAMES - 1), icon_after(True, SHOW_FRAMES - 1))
    self.assertEqual([0], icon_after(False, 1))  # gone for a frame: the time starts over
    self.assertEqual([0] * (SHOW_FRAMES - 1) + [2], icon_after(True, SHOW_FRAMES))
    self.assertEqual([2] * (HOLD_FRAMES - 1), icon_after(False, HOLD_FRAMES - 1))
    self.assertEqual([2], icon_after(True, 1))
    self.assertEqual([2] * (HOLD_FRAMES - 1) + [0], icon_after(False, HOLD_FRAMES))
    # a new engagement starts from what is there now
    icon.update(False, True, False, True)
    self.assertEqual([2], icon_after(True, 1))
    icon.update(False, True, False, False)
    self.assertEqual([0], icon_after(False, 1))

  def test_only_in_place_of_the_cameras_zero(self):
    for car in range(8):
      for lead in (0, 1, 2, 31):
        cam = bytearray(range(32, 64))
        _set_field(cam, CLUSTER_DISTANCE_CAR, car)
        _set_field(cam, CLUSTER_DISTANCE_LEAD, lead)
        base = create_ccnc_copy(CAN, bytes(cam), True, True, 40, True).dat
        dat = create_ccnc_copy(CAN, bytes(cam), True, True, 40, True, cruise_icon=(2, 1)).dat
        self.assertEqual((car or 2, lead or 1), (_field(dat, CLUSTER_DISTANCE_CAR), _field(dat, CLUSTER_DISTANCE_LEAD)))
        self.assertEqual(base[2:23] + base[24:], dat[2:23] + dat[24:])


if __name__ == "__main__":
  unittest.main()
