import unittest

from opendbc.car.hyundai.hyundaicanfd import _field, _set_field, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

MODE = CarParams.SafetyModel.hyundaiCanfd
ANGLE = HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
LONG = ANGLE | HyundaiSafetyFlags.LONG
LCA = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON
OTHERS = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH
LEFT, RIGHT = (228, 3), (232, 3)
LFA_BITS = {224, 225, 226}  # LFA_ICON, openpilot's own while controls are allowed
ICON_BITS = {*range(228, 231), *range(232, 235)}


def checked(dat):
  dat[:2] = hkg_can_fd_checksum(0x161, None, dat).to_bytes(2, "little")
  return bytes(dat)


class TestLcaIcon(unittest.TestCase):
  def tearDown(self):
    self.safety.set_alternative_experience(0)

  def start(self, param=LONG, alt=LCA, controls=True):
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(alt)
    self.assertEqual(0, self.safety.set_safety_hooks(MODE, param))
    self.safety.init_tests()
    self.t, self.n = 1_000_000, 0
    self.safety.set_controls_allowed(controls)

  def camera(self, fields=None):
    self.t += 50_000
    self.n += 1
    self.safety.set_timer(self.t)
    dat = bytearray(32)
    dat[2] = self.n & 0xFF
    for field, value in (fields or {}).items():
      _set_field(dat, field, value)
    self.cam = checked(dat)
    msg = libsafety_py.make_CANPacket(0x161, 2, self.cam)
    forwarded = self.safety.safety_fwd_hook(2, 0x161) != -1
    self.safety.safety_rx_hook(msg)
    self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *"))
    return forwarded

  def copy(self, fields, flip=None):
    dat = bytearray(self.cam)
    for field, value in fields.items():
      _set_field(dat, field, value)
    if flip is not None:
      dat[flip // 8] ^= 1 << flip % 8
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, checked(dat))))

  def test_every_value(self):
    for param in (ANGLE, LONG):
      for alt in (0, OTHERS, LCA, LCA | OTHERS):
        for controls in (False, True):
          for icon in (LEFT, RIGHT):
            icon = (icon[0], 4)  # with the bit above it, always the camera's
            for cam in range(16):
              for value in range(16):
                self.start(param, alt, controls)
                self.camera({icon: cam})
                # stock longitudinal has no copy without controls
                want = (value == cam or (bool(alt & LCA) and controls and cam < 8 and value in (1, 2))) and (controls or param == LONG)
                self.assertEqual(want, self.copy({icon: value}), (param, alt, controls, icon, cam, value))

  def test_each_side_is_checked(self):
    self.start()
    for left in range(8):
      for right in range(8):
        self.camera()
        self.assertEqual({left, right} <= {0, 1, 2}, self.copy({LEFT: left, RIGHT: right}), (left, right))

  def test_no_other_bit(self):
    # the lane change arrows (57-62), bits 227, 231 and 235 beside the icons, every warning, sound and fault stay the camera's
    for base in ({}, {(24, 3): 1, (51, 3): 2, (57, 3): 2, (128, 6): 11, (160, 4): 3, LEFT: 4, RIGHT: 4}):
      for alt in (0, LCA):
        self.start(alt=alt)
        icons = {LEFT: 2, RIGHT: 1} if alt else {}
        self.camera(base)
        self.assertTrue(self.copy(icons))
        for bit in set(range(16, 256)) - ICON_BITS - LFA_BITS:
          self.camera(base)
          self.assertFalse(self.copy(icons, flip=bit), (base, alt, bit))

  def test_controls_exit_grace_is_one_frame(self):
    # accepted residual (display only, as the set speed color and LFA_ICON): a refused copy would cost the cluster a whole
    # frame, so the copy of the one frame the last copy blocked may still show the icons. One copy, and it blocks nothing
    icons = {LEFT: 2, RIGHT: 1}
    for alt in (LCA, LCA | OTHERS):
      for blocked in (False, True):  # controls end before or after the camera's next frame is blocked
        self.start(alt=alt)
        self.camera()
        self.assertTrue(self.copy(icons))
        if blocked:
          self.assertFalse(self.camera())
        self.safety.set_controls_allowed(False)
        if not blocked:
          self.assertFalse(self.camera())
        self.assertFalse(self.copy({LEFT: 4}))  # the grace is for 1 and 2 only
        self.assertTrue(self.copy(icons))
        self.assertFalse(self.copy(icons))  # not twice for the same frame
        for _ in range(5):
          self.assertTrue(self.camera())
          self.assertFalse(self.copy(icons))
        # copies without the icons block frames again, but do not open it again
        self.assertTrue(self.copy({}))
        for _ in range(5):
          self.assertFalse(self.camera())
          self.assertFalse(self.copy(icons))
          self.assertTrue(self.copy({}))

  def test_needs_angle_steering(self):
    self.start(HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.EV_GAS)
    self.camera()
    self.assertFalse(self.copy({LEFT: 2}))
    self.assertEqual(0, _field(self.cam, LEFT))


if __name__ == "__main__":
  unittest.main()
