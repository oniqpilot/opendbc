#!/usr/bin/env python3
"""The three display opt-ins of the stock HDA (hyundai_canfd.h): the camera's HDA off message and its text asking for OK before the
stock lane change may go from openpilot's cluster copy, and the car ahead is drawn with the camera's MAIN off too"""
import itertools
import unittest

from opendbc.car.hyundai.hyundaicanfd import _field, _set_field, create_cluster_cars, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_lca_icon import LONG, ANGLE, MODE, checked
from opendbc.safety.tests.test_hyundai_canfd_lead_smooth import Bench, CARS, BUS, DISTANCE, LATERAL, LEAD, SMOOTH, WARN_162, frame

HDA_OFF = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HIDE_HDA_OFF
PRESS_OK = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HIDE_PRESS_OK
BIG = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_BIG_LEAD
ALERTS_2, ALERTS_5, SOUNDS_2, SOUNDS_4, LKA_ICON = (134, 5), (152, 5), (164, 4), (172, 3), (30, 3)
NO_GRASP = 1  # ALERTS_5
# everything that speaks beside a text: FCA, BCA, LCA icons and arrows, ALERTS_1, 3, 4, 5, SOUNDS_1, 3
OTHERS = [(24, 3), (27, 3), (42, 3), (51, 3), (54, 3), (57, 3), (60, 3), (128, 6), (139, 5), (144, 8), ALERTS_5, (160, 4), (168, 4)]
STEER = 50  # real MDPS frames
TEXT_4 = {ALERTS_2: 4, SOUNDS_2: 6}
TEXT_6 = {ALERTS_2: 6}


class TestNotices(unittest.TestCase):
  def tearDown(self):
    self.safety.set_alternative_experience(0)
    self.assertFalse(self.safety.safety_redundancy_fault)

  def start(self, alt, param=LONG, controls=True, steering=True):
    self.safety = libsafety_py.libsafety
    self.safety.init_tests()
    self.safety.set_alternative_experience(alt)
    self.assertEqual(0, self.safety.set_safety_hooks(MODE, param))
    self.t, self.n = 1_000_000, 0
    self.safety.set_controls_allowed(controls)
    self.steer(STEER if steering else 0)

  def steer(self, frames):
    for copy in (self.safety.safety_a, self.safety.safety_b):
      copy.state.hyundai_hda_off_fresh = frames

  def hidden(self, fields, cleared=(ALERTS_2, SOUNDS_2, SOUNDS_4), change=None):
    """may a copy of a camera frame with these fields have those at 0"""
    self.t += 50_000
    self.n += 1
    self.safety.set_timer(self.t)
    dat = bytearray(32)
    dat[2] = self.n & 0xFF
    for field, value in {LKA_ICON: 3, **fields}.items():
      _set_field(dat, field, value)
    msg = libsafety_py.make_CANPacket(0x161, 2, checked(dat))
    self.safety.safety_fwd_hook(2, 0x161)
    self.safety.safety_rx_hook(msg)
    self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *"))
    copy = bytearray(dat)
    for field, value in {**dict.fromkeys(cleared, 0), **(change or {})}.items():
      _set_field(copy, field, value)
    ok = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, checked(copy))))
    if not ok:  # the camera's frame itself always may
      self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, checked(dat))))
    return ok

  def test_each_opt_in_for_its_own_text(self):
    for alt in (0, HDA_OFF, PRESS_OK, HDA_OFF | PRESS_OK):
      for controls, steering in itertools.product((False, True), repeat=2):
        self.start(alt, controls=controls, steering=steering)
        self.assertEqual(self.hidden(TEXT_4), controls and steering and bool(alt & HDA_OFF), (alt, controls, steering))
        self.assertEqual(self.hidden(TEXT_6), controls and steering and bool(alt & PRESS_OK), (alt, controls, steering))

  def test_every_other_text_stays(self):
    self.start(HDA_OFF | PRESS_OK)
    for a2, s2, s4 in itertools.product(range(32), (0, 3, 6), (0, 2)):
      # 1 and 2 are the hands-off prompts with their own rules; 3 is the LFA cancel, whose window is not running
      expected = (a2 == 4 and s2 == 6 and s4 == 0) or (a2 == 6 and s2 == s4 == 0) or (a2 in (0, 1, 2) and s2 == 0) or (a2 == 2 and s2 == 3)
      self.assertEqual(self.hidden({ALERTS_2: a2, SOUNDS_2: s2, SOUNDS_4: s4}), expected, (a2, s2, s4))

  def test_only_alone(self):
    """every value of every other alert, sound and collision icon beside it: the text stays"""
    self.start(HDA_OFF | PRESS_OK)
    for text in (TEXT_4, TEXT_6):
      for field in OTHERS:
        for value in range(1, 1 << field[1]):
          stays_beside = (text, field, value) == (TEXT_4, ALERTS_5, NO_GRASP)
          self.assertEqual(self.hidden({**text, field: value}), stays_beside, (text, field, value))
      for s2 in range(16):
        self.assertEqual(self.hidden({**text, SOUNDS_2: s2}), s2 == text.get(SOUNDS_2, 0), s2)
      for s4 in range(8):
        self.assertEqual(self.hidden({**text, SOUNDS_4: s4}), s4 == 0, s4)
      # beside a hold prompt that goes too
      self.assertTrue(self.hidden({**text, ALERTS_5: 5}, cleared=(ALERTS_2, SOUNDS_2, SOUNDS_4, ALERTS_5)))

  def test_hda_off_beside_the_grasp_prompt(self):
    """the camera adds ALERTS_5 1 to its HDA off text: the text goes, that prompt stays, and so does a double chime beside it"""
    self.start(HDA_OFF | PRESS_OK)
    both = {**TEXT_4, ALERTS_5: NO_GRASP}
    self.assertTrue(self.hidden(both))
    self.assertFalse(self.hidden(both, cleared=(ALERTS_2, SOUNDS_2, SOUNDS_4, ALERTS_5)))
    self.assertFalse(self.hidden({**both, SOUNDS_4: 2}))
    self.steer(0)
    self.assertFalse(self.hidden(both))
    self.start(HDA_OFF | PRESS_OK)
    for copy in (self.safety.safety_a, self.safety.safety_b):
      copy.state.hyundai_lfa_cancel_fresh = STEER
    self.assertTrue(self.hidden({**TEXT_4, ALERTS_2: 3}))
    self.assertFalse(self.hidden({**both, ALERTS_2: 3}))  # the LFA cancel goes only alone, as before

  def test_whole_or_not_at_all(self):
    self.start(HDA_OFF | PRESS_OK)
    for cleared in itertools.chain.from_iterable(itertools.combinations((ALERTS_2, SOUNDS_2, SOUNDS_4), n) for n in range(4)):
      self.assertEqual(self.hidden(TEXT_4, cleared), (ALERTS_2 in cleared) == (SOUNDS_2 in cleared), cleared)
      self.assertEqual(self.hidden({**TEXT_4, SOUNDS_4: 2}, cleared), not cleared, cleared)  # a double chime stays, and the text with it
    for a2 in range(1, 32):  # another text in its place
      for text in (TEXT_4, TEXT_6):
        self.assertEqual(self.hidden(text, cleared=(), change={ALERTS_2: a2}), a2 == text[ALERTS_2], a2)
    for text in (TEXT_4, TEXT_6):
      for bit in range(24, 256):  # after the checksum and the counter
        if not any(s <= bit < s + w for s, w in (ALERTS_2, SOUNDS_2, SOUNDS_4, LKA_ICON)):
          field = (bit, 1)
          if not (181 <= bit < 216 or 224 <= bit < 227):  # openpilot's own display fields
            self.assertFalse(self.hidden(text, change={field: 1}), bit)
    self.assertFalse(self.hidden(TEXT_6, change={SOUNDS_2: 6}))
    for sound in (SOUNDS_2, SOUNDS_4):  # a sound beside the silent text keeps the text
      for value in range(1, 1 << sound[1]):
        self.assertFalse(self.hidden({**TEXT_6, sound: value}, cleared=(ALERTS_2,)), (sound, value))

  def test_steer_window(self):
    """50 real MDPS frames from an accepted steer request; a stop does not run it"""
    from opendbc.safety.tests.test_hyundai_canfd_angle import TestHyundaiCanfdAngleSteeringLong
    t = TestHyundaiCanfdAngleSteeringLong("test_cluster_lfa_cancel_window")
    t.setUp()
    self.safety = t.safety
    self.start(HDA_OFF | PRESS_OK, steering=False)
    for how, frames in itertools.product(("steer", "level 1", "refused", "stop"), (0, 1, 49, 50, 51)):
      self.start(HDA_OFF | PRESS_OK, steering=False)
      t._wheels(0 if how == "stop" else 10)
      t._reset_angle_measurement(0)
      self.safety.set_controls_allowed(True)
      self.safety.set_desired_angle_last(0)
      if how != "stop":
        self.assertEqual(how != "refused", t._tx(t._angle_cmd_msg(80 if how == "refused" else 0, how != "level 1", increment_timer=False)))
      for _ in range(frames):
        t._real_mdps(lv2=1, angle=0)
      self.safety.set_controls_allowed(True)
      for text in (TEXT_4, TEXT_6):
        self.assertEqual(self.hidden(text), how == "steer" and frames < STEER, (how, frames, text))

  def test_stock_longitudinal(self):
    self.start(HDA_OFF | PRESS_OK, param=ANGLE)
    self.assertTrue(self.hidden(TEXT_4))
    self.assertTrue(self.hidden(TEXT_6))


class TestBigLead(unittest.TestCase):
  def tearDown(self):
    libsafety_py.libsafety.set_alternative_experience(0)
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)

  def start(self, alt=BIG, param=LONG | CARS, driver_main=True):
    b = Bench(alt, param)
    for copy in (b.safety.safety_a, b.safety.safety_b):
      copy.state.hyundai_driver_main = driver_main
    b.safety.set_controls_allowed(driver_main)
    return b

  def sent(self, b, fields):
    """what the cluster gets for a camera frame with these fields, and the plain conversion of it that openpilot sends"""
    b.t += 50_000
    b.n += 1
    b.safety.set_timer(b.t)
    cam = frame(0x162, fields, b.n & 0xFF)
    out = b.rx(0x162, cam)
    plain = create_cluster_cars(BUS, cam).dat
    self.assertTrue(b.tx(0x162, plain))  # openpilot's own frame stays the plain conversion
    return out, plain

  def test_drawn_with_a_real_distance_only(self):
    for alt in (BIG, BIG | SMOOTH):
      b = self.start(alt)
      for distance in (0, 1, 7, 8, 400, 2045, 2046, 2047):
        out, plain = self.sent(b, {DISTANCE: distance, LATERAL: 9})
        drawn = 0 < distance < 2046
        self.assertEqual(_field(out, LEAD), 4 if drawn else 0, distance)
        expected = bytearray(plain)
        _set_field(expected, LEAD, 4 if drawn else 0)
        expected[:2] = hkg_can_fd_checksum(0x162, None, expected).to_bytes(2, "little")
        self.assertEqual(out, bytes(expected))

  def test_only_on_his_press_and_with_the_opt_in(self):
    for alt, param, driver_main in itertools.product((0, BIG), (LONG | CARS, ANGLE | CARS), (False, True)):
      b = self.start(alt, param, driver_main)
      out, plain = self.sent(b, {DISTANCE: 400})
      self.assertEqual(_field(out, LEAD), 4 if alt and driver_main else 0)
      if not (alt and driver_main):
        self.assertEqual(out, plain)
    b = self.start()
    b.safety.set_controls_allowed(True)
    b.safety.safety_rx_hook(libsafety_py.make_CANPacket(0x1A0, 2, bytes(32)))  # an invalid frame ends controls and his press
    self.assertEqual(_field(self.sent(b, {DISTANCE: 400})[0], LEAD), 0)

  def test_camera_code_stays(self):
    b = self.start()
    for code in range(1, 32):
      out, plain = self.sent(b, {LEAD: code, DISTANCE: 400})
      self.assertEqual(out, plain, code)

  def test_not_beside_a_fault(self):
    b = self.start()
    for start, width in WARN_162:
      for bit in range(start, start + width):
        out, plain = self.sent(b, {DISTANCE: 400, (bit, 1): 1})
        self.assertEqual(out, plain, bit)

  def test_needs_the_replacement(self):
    b = Bench.__new__(Bench)
    b.safety = libsafety_py.libsafety
    b.safety.set_alternative_experience(BIG)
    b.safety.set_safety_hooks(MODE, LONG)
    self.assertFalse(b.safety.safety_a.setup.hyundai_canfd_big_lead)
    self.assertTrue(HyundaiSafetyFlags.CANFD_CLUSTER_CARS & CARS)


if __name__ == "__main__":
  unittest.main()
