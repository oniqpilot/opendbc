#!/usr/bin/env python3
"""The camera's bare hands-off chime (CCNC_0x161 SOUNDS_2 3 with no text, right after the red prompt): a copy may silence it only
with controls, in the bounded tail of that prompt, and while the wheel's own touch sensor (0x2AF) reads a hand, or with the opt-in
that openpilot's driver monitoring watches the driver."""
import random
import unittest

from opendbc.car.hyundai.hyundaicanfd import _field, _set_field, hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

MODE = CarParams.SafetyModel.hyundaiCanfd
ANGLE = HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
LONG = ANGLE | HyundaiSafetyFlags.LONG
WATCHED = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_WATCHED_CHIME
OTHERS = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH | \
  ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LCA_ICON

# mirrors of the #defines in hyundai_canfd.h
TAIL_FRAMES = 600     # 30 s of camera frames after the last red one
CAMERA_GAP_US = 200_000
HAND_FRAMES = 3       # 0x2AF frames in a row with a hand
HAND_HOLD_FRAMES = 5  # and without one, before it is gone
HAND_GAP_US = 300_000

A1, A2, A3, A4, A5 = (128, 6), (134, 5), (139, 5), (144, 8), (152, 5)
S1, S2, S3, S4 = (160, 4), (164, 4), (168, 4), (172, 3)
LEFT, RIGHT = (80, 4), (90, 4)  # LANELINE_LEFT, LANELINE_RIGHT
COLLISION = tuple((start, 3) for start in (24, 27, 42, 51, 54, 57, 60))
RED = {A2: 2, S2: 3}
TAIL = {S2: 3}


def hod(counter: int, state: int, flip: int | None = None) -> bytes:
  """The wheel's touch sensor frame (0x2AF) as the car sends it: CRC-8 (0x1D, final XOR 0x32) over bytes 1-7, counter 0-14"""
  dat = bytearray((0, counter << 4, state, 0, 13, 14, 1, 0))
  crc = 0
  for byte in dat[1:]:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else crc << 1
  dat[0] = crc ^ 0x32
  if flip is not None:
    dat[flip // 8] ^= 1 << flip % 8
  return bytes(dat)


class TestHandsChime(unittest.TestCase):
  def setUp(self):
    self.start()

  def tearDown(self):
    self.safety.set_alternative_experience(0)

  def start(self, param=LONG, alt=0, controls=True):
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(alt)
    self.assertEqual(0, self.safety.set_safety_hooks(MODE, param))
    self.safety.init_tests()
    self.t, self.n, self.h = 1_000_000, 0, 0
    self.safety.set_controls_allowed(controls)

  def rx(self, addr, bus, dat):
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    self.safety.safety_fwd_hook(bus, addr)
    self.safety.safety_rx_hook(msg)
    self.assertFalse(self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")))

  def wait(self, us):
    self.t += us
    self.safety.set_timer(self.t % 2 ** 32)

  def camera(self, fields, dt=50_000, bad=False, length=32):
    self.wait(dt)
    self.n += 1
    dat = bytearray(length)
    dat[2] = self.n & 0xFF
    for field, value in fields.items():
      _set_field(dat, field, value)
    dat[:2] = hkg_can_fd_checksum(0x161, None, dat).to_bytes(2, "little")
    dat[0] ^= bad
    self.cam = bytes(dat)
    self.rx(0x161, 2, self.cam)

  def copy(self, **kw):
    """is the camera's last frame accepted with SOUNDS_2 0 (or sound=)"""
    dat = bytearray(self.cam)
    for field, value in ({A2: 0, S2: kw.get("sound", 0)} | kw.get("fields", {})).items():
      _set_field(dat, field, value)
    dat[:2] = hkg_can_fd_checksum(0x161, None, dat).to_bytes(2, "little")
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, bytes(dat))))

  def untouched(self):
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, self.cam)))

  def sensor(self, state=1, n=1, step=1, dt=0, bus=0, **kw):
    for _ in range(n):
      self.wait(dt)
      self.h = (self.h + step) % 15
      self.rx(0x2AF, bus, hod(self.h, state, **kw))

  def tail(self, fields=None, state=1):
    """a hand on the wheel, one red frame, then one bare chime"""
    self.sensor(state, HAND_FRAMES)
    self.camera(RED)
    self.camera(TAIL | (fields or {}))

  # *** the tail ***
  def test_every_tail_frame_up_to_the_limit(self):
    for param in (ANGLE, LONG):
      for alt in (0, WATCHED):
        self.start(param, alt)
        if not alt:
          self.sensor(n=HAND_FRAMES)
        self.camera(RED)
        self.assertTrue(self.copy())
        for i in range(TAIL_FRAMES + 3):
          if not alt and i % 2:
            self.sensor()
          self.camera(TAIL)
          self.assertEqual(i < TAIL_FRAMES, self.copy(), i)
          if i >= TAIL_FRAMES:
            self.assertTrue(self.untouched())
        # only another red prompt starts it again
        self.camera({})
        self.camera(TAIL)
        self.assertFalse(self.copy())
        self.sensor()
        self.camera(RED)
        self.camera(TAIL)
        self.assertTrue(self.copy())

  def test_only_straight_after_red(self):
    self.sensor(n=HAND_FRAMES)
    self.camera(TAIL)
    self.assertFalse(self.copy())
    for before in ({}, {A2: 1}, {A2: 1, S2: 3}, {A2: 2}, {A2: 2, S2: 6}, {A2: 3, S2: 3}, {S2: 6}):
      for between in ((), (RED,), (RED, TAIL)):
        for fields in (*between, before, TAIL):
          self.camera(fields)
        self.assertFalse(self.copy(), (before, between))
        self.assertTrue(self.untouched())

  def test_nothing_else_in_the_frame(self):
    # with each other alert, sound or collision field the chime stays, and it stays from there on. Every value of each
    for field in (A1, A3, A4, A5, S1, S3, S4, *COLLISION):
      for value in range(1, 1 << field[1]):
        if (field, value) in ((A5, 5), (S4, 2)):
          continue
        for where in ("red", "tail"):
          self.start()
          self.sensor(n=HAND_FRAMES)
          self.camera(RED | ({field: value} if where == "red" else {}))
          self.camera(TAIL | ({field: value} if where == "tail" else {}))
          self.assertFalse(self.copy(), (field, value, where))
          self.assertTrue(self.untouched())
          self.camera(TAIL)
          self.assertFalse(self.copy(), (field, value, where))

  def test_a_lane_departure_beside_it(self):
    # an orange line or the double chime: that frame's sound stays, whatever the copy does with the rest, and the run goes on
    for sign in ({LEFT: 4}, {RIGHT: 4}, {S4: 2}, {LEFT: 4, RIGHT: 4, S4: 2}):
      self.start()
      self.tail(sign)
      self.assertFalse(self.copy(), sign)
      self.assertFalse(self.copy(fields={S4: 0}), sign)
      self.assertTrue(self.untouched())
      self.camera(TAIL)
      self.assertTrue(self.copy(), sign)
      self.start()  # beside the red text, as before
      self.sensor(n=HAND_FRAMES)
      self.camera(RED | sign)
      self.camera(TAIL)
      self.assertTrue(self.copy(), sign)
    for field in (LEFT, RIGHT):
      for value in set(range(16)) - {4}:
        self.start()
        self.tail({field: value})
        self.assertTrue(self.copy(), (field, value))

  def test_a_lane_departure_counts_towards_the_limit(self):
    self.start(alt=WATCHED)
    self.camera(RED)
    for i in range(TAIL_FRAMES):
      self.camera(TAIL | ({LEFT: 4} if i % 2 else {}))
      self.assertEqual(i % 2 == 0, self.copy())
    self.camera(TAIL)
    self.assertFalse(self.copy())

  def test_the_scc_hold_prompt_beside_it(self):
    # it ends nothing, but the chime goes only in a frame where that prompt goes too: with openpilot longitudinal
    for param in (ANGLE, LONG):
      self.start(param)
      self.tail({A5: 5})
      self.assertFalse(self.copy())
      self.assertEqual(param == LONG, self.copy(fields={A5: 0}))
      self.camera(TAIL)
      self.assertTrue(self.copy())

  def test_only_silence_and_only_this_chime(self):
    for value in range(1, 16):
      self.tail()
      self.assertEqual(value == 3, self.copy(sound=value), value)
    for value in range(16):
      if value not in (0, 3):
        self.tail()
        self.camera({S2: value})
        self.assertFalse(self.copy(), value)
    # and no other field changes beside it
    for field in (A1, A3, A4, S1, S3, S4, *COLLISION):
      self.tail()
      self.assertFalse(self.copy(fields={field: 1}), field)

  # *** controls ***
  def test_needs_controls(self):
    self.tail()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self.copy())
    self.assertTrue(self.untouched())
    # one frame's grace: the copy of a frame that the copy before has kept from the car
    self.start()
    self.tail()
    self.assertTrue(self.copy())
    self.camera(TAIL)
    self.safety.set_controls_allowed(False)
    self.assertTrue(self.copy())
    self.camera(TAIL)
    self.assertFalse(self.copy())
    # on again: the tail has run on meanwhile
    self.safety.set_controls_allowed(True)
    self.assertTrue(self.copy())
    self.safety.set_controls_allowed(False)
    for i in range(TAIL_FRAMES - 3):
      self.camera(TAIL)
      if i == TAIL_FRAMES - 5:
        self.safety.set_controls_allowed(True)
        self.sensor(n=HAND_FRAMES)
        self.assertTrue(self.copy())
    self.camera(TAIL)
    self.assertFalse(self.copy())

  # *** the camera's stream ***
  def test_broken_camera_stream(self):
    self.tail()
    self.camera(TAIL, bad=True)
    self.assertFalse(self.copy())
    self.camera(TAIL)
    self.assertFalse(self.copy())
    self.tail()
    self.camera(TAIL, length=24)
    self.camera(TAIL)
    self.assertFalse(self.copy())
    self.sensor(n=HAND_FRAMES)
    self.camera(RED, bad=True)
    self.camera(TAIL)
    self.assertFalse(self.copy())
    for gap, ok in ((CAMERA_GAP_US - 1, True), (CAMERA_GAP_US, False)):
      self.tail()
      self.sensor(dt=0)
      self.camera(TAIL, dt=gap)
      self.assertEqual(ok, self.copy(), gap)
      self.sensor()
      self.camera(TAIL)
      self.assertEqual(ok, self.copy(), gap)

  def test_a_red_frame_after_a_gap_starts_anew(self):
    self.sensor(n=HAND_FRAMES)
    self.camera(RED, dt=CAMERA_GAP_US + 1)
    self.camera(TAIL)
    self.assertTrue(self.copy())

  def test_reset_by_init(self):
    self.tail()
    self.assertEqual(0, self.safety.set_safety_hooks(MODE, LONG))
    self.safety.set_controls_allowed(True)
    self.sensor(n=HAND_FRAMES)
    self.camera(TAIL)
    self.assertFalse(self.copy())
    self.assertEqual(0, self.safety.set_safety_hooks(MODE, LONG))
    self.safety.set_controls_allowed(True)
    self.camera(RED)
    self.camera(TAIL)
    self.assertFalse(self.copy())  # the hand too
    self.sensor(n=HAND_FRAMES - 1)
    self.assertFalse(self.copy())
    self.sensor()
    self.assertTrue(self.copy())

  # *** the hand ***
  def bare(self):
    self.camera(RED, dt=1000)
    self.camera(TAIL, dt=1000)

  def hand(self):
    self.bare()
    return self.copy()

  def test_a_hand_for_some_frames(self):
    self.assertFalse(self.hand())
    for state in range(8):
      self.start()
      for i in range(1, HAND_FRAMES + 3):
        self.sensor(state)
        self.assertEqual(state in (1, 2, 3, 4) and i >= HAND_FRAMES, self.hand(), (state, i))
    # broken off before: from the start again
    for state in (0, 5, 6, 7):
      self.start()
      self.sensor(n=HAND_FRAMES - 1)
      self.sensor(state)
      self.sensor(n=HAND_FRAMES - 1)
      self.assertFalse(self.hand(), state)
      self.sensor()
      self.assertTrue(self.hand(), state)
    # touch and grip are both a hand
    self.start()
    for state in (1, 3, 4)[:HAND_FRAMES]:
      self.sensor(state)
    self.assertTrue(self.hand())

  def test_a_hand_let_go(self):
    for state in (0, 5, 6, 7):
      self.start()
      self.sensor(n=HAND_FRAMES)
      for i in range(1, HAND_HOLD_FRAMES + 3):
        self.sensor(state)
        self.assertEqual(i <= HAND_HOLD_FRAMES, self.hand(), (state, i))
      # gone: it takes the whole time again
      self.sensor(n=HAND_FRAMES - 1)
      self.assertFalse(self.hand())
      self.sensor()
      self.assertTrue(self.hand())
      # back within the time: it was never gone, and the time starts over
      self.sensor(state, HAND_HOLD_FRAMES)
      self.sensor()
      self.assertTrue(self.hand())
      self.sensor(state, HAND_HOLD_FRAMES)
      self.assertTrue(self.hand())
      self.sensor(state)
      self.assertFalse(self.hand())

  def test_a_broken_sensor_is_no_hand(self):
    # a flipped bit, a counter that stands still, skips or runs back, another length, another bus
    for flip in range(64):
      self.start()
      self.sensor(n=HAND_FRAMES)
      self.sensor(flip=flip)
      self.assertFalse(self.hand(), flip)
      self.sensor(n=HAND_FRAMES - 1)
      self.assertFalse(self.hand(), flip)
      self.sensor()
      self.assertTrue(self.hand(), flip)
    for step in (0, 2, 3, 7, 14):
      self.start()
      self.sensor(n=HAND_FRAMES)
      self.sensor(step=step)
      self.assertFalse(self.hand(), step)
      self.sensor(n=HAND_FRAMES - 2)
      self.assertFalse(self.hand(), step)
      self.sensor()  # the frame after the jump was the first of a new run
      self.assertTrue(self.hand(), step)
      self.sensor(step=step, n=5)
      self.assertFalse(self.hand(), step)
    self.start()
    for i in range(1, 8):
      self.rx(0x2AF, 0, hod(i, 1) + bytes(4))
    self.assertFalse(self.hand())
    for bus in (1, 2):
      self.start()
      self.sensor(n=5, bus=bus)
      self.assertFalse(self.hand(), bus)

  def test_the_counter_wraps(self):
    self.sensor(n=HAND_FRAMES)
    for i in range(40):
      self.sensor()
      self.assertTrue(self.hand(), i)
    # it never shows 15: that is no next one, and 0 does not follow it
    self.start()
    for counter in (13, 14, 15):
      self.rx(0x2AF, 0, hod(counter, 1))
    self.assertFalse(self.hand())
    for counter in (0, 1):
      self.rx(0x2AF, 0, hod(counter, 1))
    self.assertFalse(self.hand())
    self.rx(0x2AF, 0, hod(2, 1))
    self.assertTrue(self.hand())

  def test_a_silent_sensor(self):
    # both the copy and the next frame look at the time
    for gap, ok in ((HAND_GAP_US - 1, True), (HAND_GAP_US, False)):
      self.start()
      self.sensor(n=HAND_FRAMES)
      self.bare()
      self.camera(TAIL, dt=gap - 2000)
      self.camera(RED, dt=0)
      self.camera(TAIL, dt=0)
      self.assertEqual(ok, self.copy(), gap)
      self.start()
      self.sensor(n=HAND_FRAMES)
      self.sensor(dt=gap)
      self.assertEqual(ok, self.hand(), gap)
      if not ok:
        self.sensor(n=HAND_FRAMES - 2)
        self.assertFalse(self.hand())
        self.sensor()
        self.assertTrue(self.hand())
    # one timer turn later (71.6 min) nothing is fresh
    self.start()
    self.sensor(n=HAND_FRAMES)
    for _ in range(3):
      self.safety.safety_tick()
    self.safety.set_controls_allowed(True)
    self.wait(2 ** 32 - 2000)
    self.assertFalse(self.hand())

  def test_the_sensor_changes_nothing_else(self):
    # no hand, no opt-in: the red text and its chime go as before, and controls never depend on the sensor
    self.camera(RED)
    self.assertTrue(self.copy())
    for kw in ({"state": 0}, {"state": 7}, {"flip": 3}, {"step": 0}):
      self.sensor(**kw)
      self.assertTrue(self.safety.get_controls_allowed())
      self.camera(RED)
      self.assertTrue(self.copy())

  # *** the opt-in ***
  def test_watched_opt_in(self):
    for param in (ANGLE, LONG):
      for alt in (0, OTHERS, WATCHED, WATCHED | OTHERS):
        for state in (0, 1):
          self.start(param, alt)
          self.tail(state=state)
          self.assertEqual(bool(alt & WATCHED) or state == 1, self.copy(), (param, alt, state))
          self.start(param, alt, controls=False)
          self.tail(state=state)
          self.assertFalse(self.copy(), (param, alt, state))
    # it widens nothing but this
    self.start(LONG, WATCHED)
    self.camera(TAIL)
    self.assertFalse(self.copy())
    self.tail({A1: 11})
    self.assertFalse(self.copy())

  def test_other_configurations(self):
    for param in (LONG & ~HyundaiSafetyFlags.CANFD_ANGLE_STEERING, ANGLE & ~HyundaiSafetyFlags.CAMERA_SCC):
      self.start(param, WATCHED)
      self.tail()
      self.assertFalse(self.copy(), param)

  def test_random_streams(self):
    # against the rule written once more
    rng = random.Random(1)
    muted = 0
    for alt in (0, WATCHED):
      self.start(LONG, alt)
      count, run, off, hand, last_h, counter, last_c = 0, 0, 0, False, -10 ** 9, None, self.t
      for i in range(12_000):
        if i % 2 == 0:
          state = rng.choice((0, 0, 0, 1, 3)) if i // 40 % 3 else rng.choice((1, 1, 1, 1, 2, 0))
          fault = rng.random()
          flip = rng.randrange(64) if fault < .01 else None
          step = 1 if fault < .98 else rng.choice((0, 2))
          self.sensor(state, step=step, flip=flip)
          if flip is not None:
            run, hand, counter = 0, False, None
          else:
            follows = counter is not None and (counter + 1) % 15 == self.h and self.t - last_h < HAND_GAP_US
            hand = hand and follows
            run = (run + 1 if follows else 1) if 1 <= state <= 4 else 0
            off = 0 if run else off + 1
            hand = run >= HAND_FRAMES or (hand and off <= HAND_HOLD_FRAMES)
            counter = self.h
          last_h = self.t if flip is None else last_h
        kind = rng.random()
        fields = RED if i % 60 < 5 else TAIL
        fields = {} if kind < .005 else fields | {rng.choice((A1, A3, S1, COLLISION[2])): 1} if kind < .01 else fields
        bad = kind > .995
        dt = rng.choice((190_000, 210_000)) if .5 < kind < .505 else 50_000
        self.camera(fields, dt=dt, bad=bad)
        fresh = self.t - last_c < CAMERA_GAP_US
        last_c = self.t
        ok = False
        if bad or len(fields) not in (1, 2) or (len(fields) == 2 and fields is not RED):
          count = 0
        elif fields is RED:
          count = TAIL_FRAMES
        else:
          ok = count > 0 and fresh
          count = count - 1 if ok else 0
        want = ok and (bool(alt) or (hand and self.t - last_h < HAND_GAP_US))
        if fields.get(S2) == 3 and A2 not in fields:
          self.assertEqual(want, self.copy(), (alt, i))
          muted += want
    self.assertGreater(muted, 4000)

  def test_field_mirror(self):
    self.camera(RED)
    self.assertEqual((2, 3), (_field(self.cam, A2), _field(self.cam, S2)))


if __name__ == "__main__":
  unittest.main()
