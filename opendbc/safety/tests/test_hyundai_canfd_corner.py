import unittest

from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_angle import cluster_copy, cluster_frame, deliver_cluster

REQUEST = bytes.fromhex("00 00 80 8a 32 30 01 00")
CLEAR = bytes([255]) * 8


class TestCornerRadar(unittest.TestCase):
  def configure(self, param):
    self.safety = libsafety_py.libsafety
    self.assertEqual(self.safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param), 0)
    self.safety.set_timer(1)

  def test_opt_in_and_forwarding(self):
    for param in (0xac0d, 0xec0d, 0x240d, 0x640d, 0x2409, 0x6409, 0x8800, 0x8c0d, 0xcc0d, 0x040d, 0x440d, 0xac09, 0xac1d, 0xa40d, 0x2c0d, 0xffff, 0x240d):
      self.configure(param)
      enabled = param in (0x8c0d, 0xac0d, 0xcc0d, 0xec0d)
      self.assertEqual(self.safety.safety_fwd_hook(0, 0x4b9), -1 if enabled else 2)
      self.assertEqual(self.safety.safety_fwd_hook(2, 0x4b9), 0)
      self.assertEqual(self.safety.safety_fwd_hook(0, 0x4b8), 2)
      for allowed in (False, True):
        self.safety.set_controls_allowed(allowed)
        for payload in (REQUEST, CLEAR):
          for bus in (0, 1, 2):
            msg = libsafety_py.make_CANPacket(0x4b9, bus, payload)
            self.assertEqual(self.safety.safety_tx_hook(msg), enabled and bus == 2, hex(param))

  def test_wrong_payload_format_and_length(self):
    self.configure(0xac0d)
    for size in (0, 4, 7, 12, 16, 32, 64):
      self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x4b9, 2, bytes([255]) * size, fill=255)))
    for payload in (REQUEST, CLEAR):
      msg = libsafety_py.make_CANPacket(0x4b9, 2, payload)
      msg.extended = 1
      self.assertFalse(self.safety.safety_tx_hook(msg))
      for bit in range(64):
        changed = bytearray(payload)
        changed[bit // 8] ^= 1 << (bit % 8)
        self.assertFalse(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x4b9, 2, changed)))

  def test_gap_byte(self):
    cam = cluster_frame(17, {"DISTANCE": 4, "DISTANCE_SPACING": 3})
    self.assertEqual(cam[24], 0x43)
    for param in (0x240d, 0xec0d, 0x2409):
      self.configure(param)
      self.safety.set_controls_allowed(True)
      for gap in range(256):
        deliver_cluster(self.safety, cam)
        changed = bytearray(cam)
        changed[24] = gap
        valid = gap == cam[24] or (param != 0x2409 and gap in (0x13, 0x23, 0x33))
        self.assertFalse(self.safety.safety_tx_hook(cluster_copy(bytes(changed), checksum=False)))
        self.assertFalse(self.safety.safety_tx_hook(cluster_copy(bytes(changed), flip_bit=191)))
        self.assertEqual(self.safety.safety_tx_hook(cluster_copy(bytes(changed))), valid, (hex(param), gap))

  def test_stock_radar_bus_cannot_satisfy_camera_main(self):
    self.configure(0)
    self.safety.set_rx_checks_received(-1, 0)
    self.safety.set_controls_allowed(True)
    self.safety.check_hyundai_camera_main()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cluster_field_ends_at_last_byte(self):
    self.configure(0x040d)
    self.assertEqual(self.safety.get_hyundai_cluster_last_field(bytes(31) + b'\xa8'), 21)

  def test_cluster_glyphs_with_corner_opt_in(self):
    from opendbc.safety.tests.test_hyundai_canfd_cluster_cars import camera_rx, host_copy, packet, with_crc
    cam = with_crc(bytes(32))
    self.configure(0xac0d)
    self.assertEqual(camera_rx(self.safety, cam), (cam, False))
    self.assertFalse(self.safety.safety_tx_hook(packet(host_copy(cam), 0)))
    self.configure(0xec0d)
    for invalid in (packet(cam[:24], 2), packet(cam, 2), packet(bytes(32), 2)):
      invalid.extended = int(bytes(invalid.data[0:32]) == cam)
      self.assertFalse(self.safety.safety_rx_tx_hook(invalid, libsafety_py.ffi.new("CANPacket_t *")))
    for index in (8, 14, 15, 17, 18, 21, 24, 25):
      for code in (0, 1, 2, 32):
        data = bytearray(32)
        data[index] = code
        cam = with_crc(data)
        result, replaced = camera_rx(self.safety, cam)
        self.assertEqual(result, host_copy(cam) if replaced else cam)
        copy = packet(host_copy(cam), 0)
        copy.extended = 1
        self.assertFalse(self.safety.safety_tx_hook(copy))
        copy.extended = 0
        self.assertFalse(self.safety.safety_tx_hook(packet(bytes(32), 0)))
        self.assertTrue(self.safety.safety_tx_hook(copy))
        self.assertFalse(self.safety.safety_tx_hook(copy))
    self.safety.set_timer(150001)
    self.assertEqual(camera_rx(self.safety, cam), (cam, False))
    self.safety.set_timer(300001)
    self.assertFalse(self.safety.safety_tx_hook(packet(host_copy(cam), 0)))
