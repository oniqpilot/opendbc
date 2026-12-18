#!/usr/bin/env python3
"""SPAS2 (0x16A) blinker piggyback on the Ioniq 9 camera-SCC harness (HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK).

The parking ECU sends SPAS2 at 50 Hz on bus 0 and never stops. openpilot's SPAS2 is never queued: the tx hook keeps its
BLINKER_CONTROL as a request (CanMsg.held) and the rx_tx hook sends one frame right behind the next stock SPAS2: the stock
frame with only BLINKER_CONTROL set, the stock counter + 1 and the checksum redone. Ported from Carrot's
test_hyundai_canfd_spas_piggyback.py, plus the Ioniq 9 E0 gates (2026-12-17): copy the stock frame, never follow one with
a parking function active (byte 3 != 0x01 or byte 7 != 0) or with the parking ECU's own lamp request.
"""
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py

SPAS2, SPAS2_LEN = 0x16A, 32
LEFT, RIGHT = 3, 4
PIGGYBACK = int(HyundaiSafetyFlags.CANFD_SPAS_PIGGYBACK)
IONIQ_9 = int(HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING)

# mirrors of the #defines in hyundai_canfd.h
STOCK_RUN = 10
STOCK_FRESH_US = 100_000
REQUEST_US = 50_000
STOCK_PERIOD_US = 20_000  # 50 Hz

# Ioniq 9 stock SPAS2, bytes 3.. (E0 2026-12-17): idle with byte 15 = 0x03 (route A) or 0x01 (route B, after a power
# cycle), and the PDW / park view frame (bytes 3, 7 and 15 change)
IDLE_A = bytes.fromhex("0101000000000000000000000303000000001000") + bytes(9)
IDLE_B = bytes.fromhex("0101000000000000000000000301000000001000") + bytes(9)
PDW = bytes.fromhex("0a01000083000000000000000313000000001000") + bytes(9)


def spas2(counter: int, body: bytes = IDLE_A, blink: int | None = None) -> bytes:
  dat = bytearray(3) + bytearray(body)
  assert len(dat) == SPAS2_LEN
  dat[2] = counter % 256
  if blink is not None:
    dat[16] = (dat[16] & 0x1F) | (blink << 5)
  crc = hkg_can_fd_checksum(SPAS2, None, dat)
  dat[0:2] = crc.to_bytes(2, "little")
  return bytes(dat)


def request(blink: int, counter: int = 0) -> bytes:
  return spas2(counter, bytes(SPAS2_LEN - 3), blink)


class TestSpasPiggybackBase(common.SafetyTestBase):
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd
  SAFETY_PARAM = IONIQ_9 | PIGGYBACK

  def setUp(self):
    super().setUp()
    self.t = 1_000_000
    self.safety.set_timer(self.t)
    self.counter = 0

  def advance(self, us: int):
    self.t += us
    self.safety.set_timer(self.t % 2**32)  # the panda's 32-bit microsecond timer

  def tx(self, dat: bytes, bus: int = 0, addr: int = SPAS2) -> tuple[bool, bool]:
    """(allowed, held): held frames are never queued by the panda"""
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    allowed = bool(self.safety.safety_tx_hook(msg))
    return allowed, allowed and bool(self.safety.safety_tx_held(msg))

  def rx(self, dat: bytes, bus: int = 0, addr: int = SPAS2) -> bytes | None:
    """a frame arrives as the panda's RX interrupt sees it: what goes out right behind it, or None"""
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    self.safety.safety_fwd_hook(bus, addr)
    self.safety.safety_rx_hook(msg)
    out = libsafety_py.ffi.new("CANPacket_t *")
    if not self.safety.safety_rx_tx_hook(msg, out):
      return None
    self.assertEqual((out[0].addr, out[0].bus, out[0].fd, out[0].extended), (addr, bus, msg[0].fd, 0))
    self.assertEqual((out[0].returned, out[0].rejected), (0, 0))
    return bytes(out[0].data)[:SPAS2_LEN]

  def stock(self, body: bytes = IDLE_A, blink: int | None = None, step: bool = True) -> bytes | None:
    """the next stock frame, 20 ms after the last one"""
    if step:
      self.advance(STOCK_PERIOD_US)
    self.counter = (self.counter + 1) % 256
    return self.rx(spas2(self.counter, body, blink))

  def sent(self, out: bytes | None) -> bytes:
    """the frame the panda sent behind the stock one (fails the test when none)"""
    self.assertIsNotNone(out)
    assert out is not None
    return out

  def run_stock(self, n: int = STOCK_RUN, body: bytes = IDLE_A):
    for _ in range(n):
      self.assertIsNone(self.stock(body))


class TestSpasPiggyback(TestSpasPiggybackBase):

  def test_held_and_sent_right_behind_the_next_stock_frame(self):
    self.run_stock()
    self.advance(7_000)
    self.assertEqual((True, True), self.tx(request(LEFT)))  # accepted, held instead of queued
    out = self.stock()
    # the stock frame with only BLINKER_CONTROL set, the stock counter + 1, checksum redone
    self.assertEqual(spas2(self.counter + 1, IDLE_A, LEFT), out)
    self.assertIsNone(self.stock())  # one request, one frame

  def test_copies_the_stock_frame(self):
    # the idle frame differs between boots (byte 15): whatever the stock frame holds is kept
    for body in (IDLE_A, IDLE_B, bytes(range(1, 30))):
      body = bytes([0x01]) + body[1:4] + bytes([0]) + body[5:13] + bytes([body[13] & 0x1F]) + body[14:]
      self.setUp()
      self.run_stock(body=body)
      for blink in (LEFT, RIGHT):
        self.tx(request(blink))
        out = self.stock(body)
        self.assertEqual(spas2(self.counter + 1, body, blink), out)

  def test_only_blinker_control_differs(self):
    self.run_stock()
    self.tx(request(RIGHT))
    self.advance(STOCK_PERIOD_US)
    stock = spas2(self.counter + 1, IDLE_A)
    out = self.sent(self.rx(stock))
    diff = [i for i in range(SPAS2_LEN) if out[i] != stock[i]]
    self.assertEqual({0, 1, 2, 16}, set(diff) | {0, 1})  # checksum, counter, BLINKER_CONTROL
    self.assertEqual(stock[16] & 0x1F, out[16] & 0x1F)
    self.assertEqual(RIGHT, out[16] >> 5)
    self.assertEqual((stock[2] + 1) % 256, out[2])
    self.assertEqual(hkg_can_fd_checksum(SPAS2, None, bytearray(out)), int.from_bytes(out[:2], "little"))

  def test_counter_wraps(self):
    for start in (253, 254, 255):
      self.setUp()
      self.counter = start - STOCK_RUN
      self.run_stock()
      self.tx(request(LEFT))
      out = self.sent(self.stock())
      self.assertEqual((self.counter + 1) % 256, out[2])
      self.assertEqual(spas2(self.counter + 1, IDLE_A, LEFT), out)

  def test_newest_request_wins(self):
    self.run_stock()
    self.tx(request(LEFT))
    self.tx(request(RIGHT))
    self.assertEqual(RIGHT, self.sent(self.stock())[16] >> 5)

  def test_cancel_clears_a_pending_request(self):
    self.run_stock()
    self.tx(request(LEFT))
    self.assertEqual((True, True), self.tx(request(0)))  # held too: never queued
    self.assertIsNone(self.stock())

  def test_continuous_request_follows_every_stock_frame(self):
    # openpilot sends at 100 Hz, the stock stream is 50 Hz: every stock frame is followed, counters continue the stock ones
    self.run_stock()
    for _ in range(50):
      self.advance(10_000)
      self.tx(request(LEFT))
      self.advance(10_000)
      self.tx(request(LEFT))
      out = self.stock(step=False)
      self.assertEqual(spas2(self.counter + 1, IDLE_A, LEFT), out)

  def test_stale_request_is_dropped(self):
    for age, sent in ((REQUEST_US - 1, True), (REQUEST_US, False)):
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.advance(age)
      self.assertEqual(sent, self.stock(step=False) is not None)
      self.assertIsNone(self.stock())  # used or dropped, never deferred

  def test_needs_a_running_stock_stream(self):
    # STOCK_RUN valid frames in a row with advancing counters before a request is taken
    self.assertEqual((False, False), self.tx(request(LEFT)))  # nothing seen
    self.run_stock(STOCK_RUN - 1)
    self.assertEqual((False, False), self.tx(request(LEFT)))
    self.run_stock(1)
    self.assertEqual((True, True), self.tx(request(LEFT)))
    self.assertIsNotNone(self.stock())
    # the run stays capped and keeps going
    self.run_stock(300)
    self.assertEqual((True, True), self.tx(request(LEFT)))

  def test_stock_stream_must_be_fresh(self):
    for gap, allowed in ((STOCK_FRESH_US - 1, True), (STOCK_FRESH_US, False)):
      self.setUp()
      self.run_stock()
      self.advance(gap)
      self.assertEqual((allowed, allowed), self.tx(request(LEFT)))

  def test_silence_ends_the_run(self):
    # review r1: a stock silence over STOCK_FRESH_US ends the run even when the counter resumes in sequence
    for gap, kept in ((STOCK_FRESH_US - 1, True), (STOCK_FRESH_US, False)):
      self.setUp()
      self.run_stock()
      self.advance(gap - 30_000)
      self.assertEqual((True, True), self.tx(request(LEFT)))  # the stock frame is still fresh here
      self.advance(30_000)
      self.assertEqual(kept, self.stock(step=False) is not None, gap)
      self.assertEqual(STOCK_RUN if kept else 1, self.safety.safety_a.state.hyundai_spas_stock_run)
    self.run_stock(STOCK_RUN - 1)  # a fresh run again after the silence
    self.assertEqual((True, True), self.tx(request(LEFT)))

  def test_windows_expire_on_any_frame(self):
    # the run and the request expire on whatever frame comes next, not only on the next SPAS2
    for frame in ("rx", "tx"):
      for wait, expired in ((REQUEST_US - 1, False), (REQUEST_US, True)):
        self.setUp()
        self.run_stock()
        self.tx(request(LEFT))
        self.advance(wait)
        if frame == "rx":
          self.rx(bytes(24), bus=2, addr=0x1A0)
        else:
          self.tx(bytes(16), addr=0x12A)
        for copy in ("safety_a", "safety_b"):
          self.assertEqual(0 if expired else LEFT, getattr(self.safety, copy).state.hyundai_spas_request, (frame, wait))
      self.advance(STOCK_FRESH_US - REQUEST_US)
      self.rx(bytes(24), bus=2, addr=0x1A0) if frame == "rx" else self.tx(bytes(16), addr=0x12A)
      self.assertEqual(0, self.safety.safety_a.state.hyundai_spas_stock_run)

  def tick(self, n: int, us: int = 0):
    for _ in range(n):
      self.advance(us)
      self.safety.safety_tick()

  def test_timer_wrap(self):
    # review r1: after a silence of a whole 32-bit microsecond timer cycle the timestamps look fresh again; the 1 Hz safety
    # tick (always running on the panda) ends the run and the request anyway
    self.run_stock()
    self.assertEqual((True, True), self.tx(request(LEFT)))
    t0 = self.t
    self.tick(4294, 1_000_000)  # 71.6 min of silence, the safety tick running every second
    self.tick(1, t0 + 2**32 + 10_000 - self.t)
    self.assertEqual(10_000, (self.t - t0) % 2**32)  # the timer reads 10 ms after the request
    self.assertIsNone(self.stock(step=False))  # counter in sequence: still not sent
    self.assertEqual(1, self.safety.safety_a.state.hyundai_spas_stock_run)
    self.assertEqual((False, False), self.tx(request(LEFT)))

  def test_ticks_between_frames(self):
    # one safety tick between frames is normal (it runs every second); two ticks mean over a second has passed
    for ticks, kept in ((1, True), (2, False)):
      self.setUp()
      self.run_stock()
      self.tick(ticks)
      self.assertEqual(kept, self.tx(request(LEFT)) == (True, True), ticks)
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.tick(ticks)
      self.assertEqual(kept, self.stock() is not None, ticks)

  def test_no_stock_frame_nothing_sent(self):
    # held, never sent on its own: without a stock frame nothing goes out (no direct send while the ECU is silent)
    self.run_stock()
    self.tx(request(LEFT))
    for addr, bus in ((0x165, 0), (0xEA, 0), (SPAS2, 1), (SPAS2, 2)):
      self.assertIsNone(self.rx(spas2(self.counter + 1), bus=bus, addr=addr))
    self.assertIsNotNone(self.stock())

  def test_counter_jump_restarts_the_run(self):
    self.run_stock()
    self.counter += 1  # a lost stock frame
    self.assertIsNone(self.stock())
    self.assertEqual((False, False), self.tx(request(LEFT)))
    self.run_stock(STOCK_RUN - 1)
    self.assertEqual((True, True), self.tx(request(LEFT)))

  def test_counter_jump_with_a_pending_request(self):
    # a lost stock frame right before the request is due: the jumped frame is not followed, the request is dropped
    self.run_stock()
    self.tx(request(LEFT))
    self.counter += 1
    self.assertIsNone(self.stock())
    self.run_stock(STOCK_RUN - 1)
    self.tx(request(LEFT))
    self.assertIsNotNone(self.stock())

  def test_invalid_stock_frame(self):
    # a bad checksum or a wrong length neither releases the request nor counts as stock
    for bad in ("checksum", "length"):
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.advance(STOCK_PERIOD_US)
      dat = bytearray(spas2(self.counter + 1))
      if bad == "checksum":
        dat[0] ^= 1
      else:
        dat = dat[:24]
      self.assertIsNone(self.rx(bytes(dat)))
      self.assertIsNone(self.stock())  # the request was dropped with the bad frame, and the run starts again
      self.assertEqual((False, False), self.tx(request(LEFT)))

  def test_parking_function_active(self):
    # E0: the PDW / park view changes bytes 3, 7 and 15. Byte 3 != 0x01 or byte 7 != 0: not followed, request dropped
    for body in (PDW, bytes([0x0A]) + IDLE_A[1:], IDLE_A[:4] + bytes([0x83]) + IDLE_A[5:], bytes([0x00]) + IDLE_A[1:]):
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.assertIsNone(self.stock(body))
      self.assertIsNone(self.stock())  # not deferred to the next idle frame

  def test_parking_ecu_lamp_request(self):
    # the parking ECU's own BLINKER_CONTROL is never overridden
    for blink in (1, 2, 3, 4, 7):
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.assertIsNone(self.stock(blink=blink))

  def test_request_shape(self):
    self.run_stock()
    good = bytearray(request(LEFT))
    for i in range(3, SPAS2_LEN):
      for val in (0x01, 0x80) if i != 16 else (0x61, 0x70):
        dat = bytearray(good)
        dat[i] = val
        crc = hkg_can_fd_checksum(SPAS2, None, dat)
        dat[0:2] = crc.to_bytes(2, "little")
        self.assertEqual((False, False), self.tx(bytes(dat)), f"byte {i} = {val:#x}")
    for blink in range(8):
      allowed = blink in (0, LEFT, RIGHT)
      self.assertEqual((allowed, allowed), self.tx(request(blink)), f"{blink=}")
    bad = bytearray(good)
    bad[1] ^= 1
    self.assertEqual((False, False), self.tx(bytes(bad)))  # checksum
    for counter in (0, 1, 255):
      self.assertEqual((True, True), self.tx(request(LEFT, counter)))  # the counter is the panda's
    # only the 32 bytes of the frame are read, not the buffer past them
    msg = libsafety_py.make_CANPacket(SPAS2, 0, request(LEFT), fill=0xAA)
    self.assertTrue(self.safety.safety_tx_hook(msg))

  def test_bus_and_length(self):
    self.run_stock()
    for bus in (1, 2, 3):
      self.assertEqual((False, False), self.tx(request(LEFT), bus=bus))
    self.assertEqual((False, False), self.tx(request(LEFT)[:24]))
    self.assertEqual((False, False), self.tx(request(LEFT) + bytes(16)))
    self.assertIsNone(self.stock())  # nothing was taken

  def test_no_controls_allowed_needed(self):
    # the lamp is not an actuator: the parked test runs unengaged
    for controls_allowed in (False, True):
      self.safety.set_controls_allowed(controls_allowed)
      self.run_stock()
      self.tx(request(LEFT))
      self.assertIsNotNone(self.stock())

  def test_relay_malfunction(self):
    self.run_stock()
    self.tx(request(LEFT))
    self.safety.set_relay_malfunction(True)
    self.assertIsNone(self.stock())
    self.assertEqual((False, False), self.tx(request(LEFT)))

  def test_stock_spas2_trips_no_relay_check(self):
    # the parking ECU's SPAS2 is always on bus 0: over many safety ticks it must not count as a relay malfunction
    for _ in range(3):
      self.run_stock(50)
      self.safety.safety_tick()
    self.assertFalse(self.safety.get_relay_malfunction())
    self.assertEqual(2, self.safety.safety_fwd_hook(0, SPAS2))  # stock SPAS2 still reaches the camera
    self.assertEqual(0, self.safety.safety_fwd_hook(2, SPAS2))

  def test_tx_hook_alone_takes_no_request(self):
    # firmware without the rx_tx call (a stock panda with this safety): the stock stream is never seen, nothing accepted
    for _ in range(STOCK_RUN * 3):
      self.advance(STOCK_PERIOD_US)
      self.counter += 1
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(SPAS2, 0, spas2(self.counter)))
    self.assertEqual((False, False), self.tx(request(LEFT)))

  def test_only_spas2_is_held(self):
    self.safety.set_controls_allowed(True)
    for addr, bus, length in ((0x12A, 0, 16), (0x1E0, 0, 16), (0xCB, 0, 24), (0xEA, 2, 24), (0x1CF, 2, 8)):
      self.assertFalse(self.safety.safety_tx_held(libsafety_py.make_CANPacket(addr, bus, bytes(length))))
    self.assertTrue(self.safety.safety_tx_held(libsafety_py.make_CANPacket(SPAS2, 0, bytes(SPAS2_LEN))))


class TestSpasPiggybackLong(TestSpasPiggyback):
  """bundle-3 review r1 (4): with openpilot longitudinal the panda takes its TX table from the long branch of init; every
  piggyback test above runs again there (a valid request accepted, held and sent behind the next stock frame)"""
  SAFETY_PARAM = IONIQ_9 | int(HyundaiSafetyFlags.LONG) | PIGGYBACK

  def test_long_mode_is_set(self):
    self.assertTrue(self.safety.safety_a.setup.hyundai_longitudinal)
    self.assertTrue(self.safety.safety_a.setup.hyundai_canfd_spas_piggyback)


class TestSpasPiggybackRedundancy(TestSpasPiggybackBase):

  def _assert_fault(self):
    self.assertTrue(self.safety.safety_redundancy_fault)
    self.assertEqual(common.state_buffer("safety_a")[:], common.state_buffer("safety_b")[:])
    self.safety.safety_redundancy_fault = False

  def test_copies_send_different_frames(self):
    self.run_stock()
    self.tx(request(LEFT))
    self.safety.safety_b.state.hyundai_spas_request = RIGHT
    self.assertIsNone(self.stock())
    self._assert_fault()

  def test_one_copy_sends(self):
    for a, b in ((LEFT, 0), (0, LEFT)):
      self.setUp()
      self.run_stock()
      self.tx(request(LEFT))
      self.safety.safety_a.state.hyundai_spas_request = a
      self.safety.safety_b.state.hyundai_spas_request = b
      self.assertIsNone(self.stock())
      self._assert_fault()

  def test_request_refused_by_one_copy_is_never_sent(self):
    # review r1: copy B refuses the request (its run is short), copy A takes it, and the fault resyncs B from A: the
    # disagreement must cancel it, not carry it into both copies and out behind the next stock frame
    for short in ("safety_a", "safety_b"):
      self.setUp()
      self.run_stock()
      getattr(self.safety, short).state.hyundai_spas_stock_run = STOCK_RUN - 1
      self.tx(request(LEFT))
      self.assertTrue(self.safety.safety_redundancy_fault)
      self.assertIsNone(self.stock())
      self.run_stock(STOCK_RUN)
      self.tx(request(LEFT))
      self.assertIsNone(self.stock())  # nothing at all after a redundancy fault
      self._assert_fault()

  def test_held_mismatch_fails_closed(self):
    # if either copy holds a frame it is not queued
    msg = libsafety_py.make_CANPacket(SPAS2, 0, request(LEFT))
    for copy in ("safety_a", "safety_b"):
      self.setUp()
      getattr(self.safety, copy).setup.current_safety_config.tx_msgs_len = 0
      self.assertTrue(self.safety.safety_tx_held(msg))
      self._assert_fault()


class TestSpasPiggybackOffBase(common.SafetyTestBase):
  """Without the flag, or without angle steering on the camera-SCC harness: SPAS2 is refused, never held or sent"""
  SAFETY_MODEL = CarParams.SafetyModel.hyundaiCanfd

  def test_nothing_taken_or_sent(self):
    self.safety.set_controls_allowed(True)
    t = 1_000_000
    for counter in range(3 * STOCK_RUN):
      t += STOCK_PERIOD_US
      self.safety.set_timer(t)
      for bus in range(3):
        msg = libsafety_py.make_CANPacket(SPAS2, bus, spas2(counter))
        self.safety.safety_rx_hook(msg)
        self.assertFalse(self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")))
        for blink in (0, LEFT, RIGHT):
          req = libsafety_py.make_CANPacket(SPAS2, bus, request(blink))
          self.assertFalse(self.safety.safety_tx_hook(req))
          self.assertFalse(self.safety.safety_tx_held(req))
    self.assertEqual(0, self.safety.safety_a.state.hyundai_spas_stock_run)
    self.assertFalse(self.safety.safety_a.setup.hyundai_canfd_spas_piggyback)


class TestSpasPiggybackOffAngle(TestSpasPiggybackOffBase):
  SAFETY_PARAM = IONIQ_9


class TestSpasPiggybackOffAngleLong(TestSpasPiggybackOffBase):
  SAFETY_PARAM = IONIQ_9 | HyundaiSafetyFlags.LONG


class TestSpasPiggybackFlagNoAngle(TestSpasPiggybackOffBase):
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | PIGGYBACK


class TestSpasPiggybackFlagRadarSCC(TestSpasPiggybackOffBase):
  SAFETY_PARAM = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_ANGLE_STEERING | PIGGYBACK


class TestSpasPiggybackFlagLKASteering(TestSpasPiggybackOffBase):
  SAFETY_PARAM = IONIQ_9 | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG | PIGGYBACK


class TestSpasPiggybackFlagOnly(TestSpasPiggybackOffBase):
  SAFETY_PARAM = PIGGYBACK


class TestRxTxHookOtherModes(common.SafetyTestBase):
  """Modes without an rx_tx hook send nothing behind a frame and hold nothing"""
  SAFETY_MODEL = None

  def test_no_rx_tx_hook(self):
    for mode, param in ((CarParams.SafetyModel.noOutput, 0), (CarParams.SafetyModel.allOutput, 0),
                        (CarParams.SafetyModel.hyundai, 0), (CarParams.SafetyModel.toyota, 73)):
      self.safety.set_safety_hooks(mode, param)
      self.safety.init_tests()
      self.safety.set_controls_allowed(True)
      for bus in range(3):
        msg = libsafety_py.make_CANPacket(SPAS2, bus, spas2(1))
        self.assertFalse(self.safety.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")))
        self.assertFalse(self.safety.safety_tx_held(msg))


if __name__ == "__main__":
  unittest.main()
