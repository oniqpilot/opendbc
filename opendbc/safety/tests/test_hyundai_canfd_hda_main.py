#!/usr/bin/env python3
"""The camera's MAIN for the stock HDA (hyundai_canfd.h, ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HDA_MAIN): openpilot asks for it, the
panda presses it into the car's own button frames on their way to the camera and takes it back once openpilot is gone. The camera
here takes a press and answers as the Ioniq 9's did in the stored drives."""
import itertools
import unittest

from opendbc.car.crc import CRC8J1850
from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.hyundai_common import Buttons
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_standstill import Bench, PARAM, STANDSTILL

HDA = STANDSTILL | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HDA_MAIN
REQUEST = bytes.fromhex("5c00082000000000")
NO_PRESS, MAIN_ON, MAIN_OFF, LFA = range(4)  # HYUNDAI_PRESS_*
MAIN_BIT, NORMAL_MAIN_BIT, LFA_BIT = 0x08, 0x20, 0x80
SPAS, CORNER = 8192, 0x8800
CLOSES = 5  # HEARTBEAT_IGNITION_CNT_ON of the panda's main.c


def button_frame(counter: int, bits: int = 0) -> bytes:
  """the car's 0x1CF; bits: byte 2"""
  body = bytes([counter << 4, bits, 0x20, 0, 0, 0, 0])
  crc = 0
  for b in body:
    crc = CRC8J1850[crc ^ b]
  return bytes([crc ^ 0x97]) + body


class Camera:
  """Its MAIN changes `main_delay` ticks after a press begins, its LFA `lfa_delay` ticks after the release of a press"""

  def __init__(self, main_delay=6, lfa_delay=20, lfa_with_main=True):
    self.main, self.lfa = 0, 0
    self.main_delay, self.lfa_delay, self.lfa_with_main = main_delay, lfa_delay, lfa_with_main
    self.deaf = 0  # presses it still ignores
    self.held = 0
    self.main_presses: list[int] = []  # the tick each began
    self.lfa_presses: list[int] = []
    self.lengths: list[int] = []  # frames of each press
    self.todo: list[tuple[int, str]] = []

  def buttons(self, n: int, dat: bytes):
    bits = dat[2]
    for bit, presses in ((MAIN_BIT, self.main_presses), (LFA_BIT, self.lfa_presses)):
      if bits & bit:
        if not self.held & bit:
          presses.append(n)
          self.lengths.append(0)
          if bit == MAIN_BIT:
            self.answer(n + self.main_delay, "main")
        self.lengths[-1] += 1
      elif self.held & bit and bit == LFA_BIT:
        self.answer(n + self.lfa_delay, "lfa")
    self.held = bits

  def answer(self, at, what):
    if self.deaf:
      self.deaf -= 1
    else:
      self.todo.append((at, what))

  def tick(self, n: int):
    for at, what in [t for t in self.todo if t[0] <= n]:
      self.todo.remove((at, what))
      if what == "main":
        self.main ^= 1
        if self.main and self.lfa_with_main and not self.lfa:
          self.todo.append((n + 10, "lfa_on"))
      elif what == "lfa_on":
        self.lfa = self.lfa or 2
      else:
        self.lfa = 0 if self.lfa else 1


class Car(Bench):
  """The bench of the standstill engage with the forward path of the button frames, the camera behind it and pandad's heartbeat"""

  def __init__(self, alt_exp=HDA, param=PARAM, t0=1000, **camera):
    self.cam = Camera(**camera)
    self.lfa_button = self.normal_main = 0
    self.heartbeat, self.missed = True, 0
    self.sent: list[tuple[bytes, bytes]] = []  # the car's button frame and what the camera got
    self.allowed: list[bool] = []
    self.break_frame = None
    super().__init__(param, alt_exp, t0)
    self.lib.safety_heartbeat(True)

  def bits(self):
    return self.button | self.main * MAIN_BIT | self.normal_main * NORMAL_MAIN_BIT | self.lfa_button * LFA_BIT

  def through(self, msg, bus):
    """as fdcan.h: the forward, the RX hook, then the frame that replaces the forwarded one"""
    dest = self.lib.safety_fwd_hook(bus, msg.addr)
    self.lib.safety_rx_hook(msg)
    out = libsafety_py.ffi.new("CANPacket_t *")
    n = len(bytes(msg.data[0:8]))
    send = self.lib.safety_rx_tx_hook(msg, out)
    if send:
      assert (dest, out.bus, out.addr, out.data_len_code, out.extended) == (2, 2, msg.addr, msg.data_len_code, msg.extended)
    return dest, bytes((out if send else msg).data[0:n])

  def buttons(self, bus=0):
    self.counter = (self.counter + 1) % 15
    dat = button_frame(self.counter, self.bits())
    if self.break_frame is not None:
      dat, self.break_frame = self.break_frame(dat), None
    dest, got = self.through(libsafety_py.make_CANPacket(0x1CF, bus, dat), bus)
    assert dest == 2
    self.sent.append((dat, got))
    if got == button_frame(got[1] >> 4, got[2]):  # a broken frame is none to the camera
      self.cam.buttons(self.n, got)

  def lfa_frame(self, corrupt=False):
    msg = self.camera.make_can_msg_safety("LFAHDA_CLUSTER", 2, {"LFA_ICON": self.cam.lfa})
    if corrupt:
      msg.data[0] ^= 0xFF
    self.lib.safety_fwd_hook(2, 0x1E0)
    self.lib.safety_rx_hook(msg)
    assert not self.lib.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *"))

  def step(self, ticks=1):
    for _ in range(ticks):
      self.cam.tick(self.n)
      self.camera_main = self.cam.main
      if self.n % 5 == 0 and "lfa_icon" not in self.off:
        self.lfa_frame()
      super().step(1)
      if self.n % 10 == 0 and self.heartbeat:
        self.lib.safety_heartbeat(True)
        self.missed = 0
      if self.n % 100 == 0:  # the panda's 1 Hz tick
        self.lib.safety_tick()
        self.missed += 1
        self.lib.safety_heartbeat_check()
      self.allowed.append(self.on)
    return self

  def until(self, done, ticks=600):
    for _ in range(ticks):
      if done():
        return self
      self.step(1)
    raise AssertionError("did not come")

  def pressing(self, press=MAIN_OFF):
    return self.until(lambda: self.state("hyundai_press") == press)

  def ask(self, dat=REQUEST, bus=0, extended=0):
    msg = libsafety_py.make_CANPacket(0x1CF, bus, dat)
    msg.extended = extended
    ok = self.lib.safety_tx_hook(msg)
    if ok and bus == 0:
      assert self.lib.safety_tx_held(msg)  # never on the car's bus
    return ok

  def engage(self, button=Buttons.SET):
    self.press(button)
    assert self.on
    return self.step(40)

  def state(self, name):
    return getattr(self.lib.safety_a.state, name)


def car(**kw):
  return Car(**kw).step(40)


def with_main(**kw):
  """engaged, and the camera's MAIN on by the panda's press"""
  c = car(**kw).engage()
  assert c.ask()
  c.step(60)
  assert c.cam.main == 1 and c.on
  return c


class TestHdaMain(unittest.TestCase):
  def tearDown(self):
    self.assertFalse(libsafety_py.libsafety.safety_redundancy_fault)

  # *** MAIN on

  def test_openpilot_keeps_controls_while_main_comes_on(self):
    for speed, delay, phase in itertools.product((192, 1472, 4160), (3, 4, 6, 9), range(4)):
      with self.subTest(speed=speed, delay=delay, phase=phase):
        c = car(main_delay=delay)
        c.speed = speed
        c.engage().step(phase)
        start = len(c.allowed)
        self.assertTrue(c.driver_main)
        self.assertTrue(c.ask())
        c.step(300)
        self.assertEqual(c.cam.main, 1)
        self.assertEqual(len(c.cam.main_presses), 1)
        self.assertLessEqual(c.cam.lengths[0], 5)
        self.assertTrue(all(c.allowed[start:]))
        self.assertFalse(c.driver_main)  # the camera's MAIN is the gate again

  def test_frames_to_the_camera(self):
    c = car().engage()
    self.assertTrue(all(a == b for a, b in c.sent))
    self.assertTrue(c.ask())
    start = len(c.sent)
    c.step(60)
    pressed = [i for i, (a, b) in enumerate(c.sent[start:]) if a != b]
    self.assertEqual(pressed, list(range(len(pressed))))  # in a row, from the next frame on
    for a, b in c.sent[start:start + len(pressed)]:
      self.assertEqual(b, button_frame(a[1] >> 4, MAIN_BIT))  # the same frame, one bit and its checksum
    self.assertIn((button_frame(0), REQUEST), [(button_frame(0), button_frame(0, MAIN_BIT))])  # as a recorded one

  def test_request_only_when_a_press_can_only_turn_main_on(self):
    """every state against the request"""
    def refused(c, **kw):
      self.assertFalse(c.ask(**kw))
      self.assertEqual(c.state("hyundai_press"), NO_PRESS)
      before = len(c.cam.main_presses)
      self.assertFalse(any(a != b for a, b in c.sent[-2:]))
      self.assertEqual(len(c.cam.main_presses), before)

    self.assertTrue(car().engage().ask())
    refused(car())  # not engaged
    refused(with_main())  # on already
    for bit in range(64):
      dat = bytearray(REQUEST)
      dat[bit // 8] ^= 1 << (bit % 8)
      refused(car().engage(), dat=bytes(dat))
    refused(car().engage(), extended=1)
    refused(car().engage(), bus=1)
    refused(car().engage(), bus=2)
    for frame in ("gas", "brake"):
      c = car().engage()
      for copy in (c.lib.safety_a, c.lib.safety_b):
        setattr(copy.state, f"{frame}_pressed", True)
      refused(c)
    c = car().engage()
    c.lib.safety_a.state.hyundai_camera_main_known = c.lib.safety_b.state.hyundai_camera_main_known = False
    refused(c)
    c = car().engage()
    c.off.add("buttons")  # the button frames stopped
    c.step(2)
    self.assertTrue(c.on)
    self.assertTrue(c.ask())
    c = car().engage()
    c.off.add("buttons")
    c.step(6)
    self.assertTrue(c.on)
    refused(c)

  def test_driver_button_before_the_request(self):
    for button in (Buttons.RESUME, Buttons.SET, 3):  # and the gap button
      c = car().engage()
      c.button = button
      c.step(4)
      self.assertFalse(c.ask())
      c.button = Buttons.NONE
      c.step(28)
      self.assertFalse(c.ask())
      c.step(6)
      self.assertTrue(c.ask(), button)

  def test_pedal_after_the_request(self):
    """gas or brake at any moment from the request on: no frame with MAIN after it"""
    for pedal, wait in itertools.product(("gas", "brake"), range(8)):
      with self.subTest(pedal=pedal, wait=wait):
        c = car(main_delay=12).engage()
        self.assertTrue(c.ask())
        c.step(wait)
        setattr(c, pedal, 100 if pedal == "gas" else 1)
        c.step(1 if pedal == "gas" else 2)  # its own frame, which the button frame may have gone before
        start = len(c.sent)
        c.step(12)
        self.assertTrue(all(a == b for a, b in c.sent[start:]))
    c = car(main_delay=12).engage()
    self.assertTrue(c.ask())
    c.gas = 100
    c.step(60)
    self.assertTrue(c.on and all(a == b for a, b in c.sent))

  def test_three_requests_in_an_engagement(self):
    c = car().engage()
    c.cam.deaf = 9
    for _ in range(3):
      self.assertTrue(c.ask())
      c.step(20)
      self.assertFalse(c.ask())  # the look
      c.step(20)
      self.assertEqual(c.cam.main, 0)
    self.assertFalse(c.ask())
    self.assertEqual(len(c.cam.main_presses), 3)
    self.assertTrue(c.on)
    self.assertEqual(c.cam.lengths, [5] * 3)
    c.press(Buttons.CANCEL)
    c.engage()
    self.assertTrue(c.ask())

  def test_no_second_main_after_it_was_on(self):
    """MAIN that went off in an engagement is not pressed on again in it. The exit of every MAIN off is the gate; should controls
    be allowed right after by a SET between two button frames, the press stays out too"""
    c = with_main()
    self.assertTrue(c.state("hyundai_press_main_seen"))
    c.cam.main = 0
    c.step(2)
    self.assertFalse(c.on)
    c = with_main()
    for _ in range(3):  # also after button frames that saw it off
      for s in (c.lib.safety_a.state, c.lib.safety_b.state):
        s.acc_main_on, s.hyundai_driver_main, s.hyundai_camera_main_known = False, True, True
      self.assertTrue(c.on)
      self.assertFalse(c.ask())
      c.off |= {"scc"}
      c.step(2)
    # the next engagement has its own
    c = with_main()
    c.brake = 1
    c.step(200)
    c.brake = 0
    c.step(40).engage()
    self.assertTrue(c.ask())

  # *** MAIN off

  def ends(self):
    def brake(c):
      c.brake = 1

    def cancel(c):
      c.button = Buttons.CANCEL

    def refused(c):  # openpilot itself ends: the panda's own heartbeat mismatch
      c.lib.set_controls_allowed(False)
    return {"brake": brake, "cancel": cancel, "openpilot": refused}

  def test_taken_back_after_every_end(self):
    for name, end in self.ends().items():
      for phase in range(4):
        with self.subTest(end=name, phase=phase):
          c = with_main().step(phase)
          end(c)
          c.step(8)
          c.button = Buttons.NONE
          at = c.n
          c.step(200)
          self.assertFalse(c.on)
          self.assertEqual(c.cam.main, 0)
          self.assertEqual(len(c.cam.main_presses), 2)
          self.assertGreaterEqual(c.cam.main_presses[1] - at, 20)
          self.assertLess(c.cam.main_presses[1] - at, 36)
          self.assertEqual(c.cam.lfa, 0)
          self.assertEqual(len(c.cam.lfa_presses), 1)

  def test_taken_back_when_the_driver_turned_it_on(self):
    c = car()
    c.main = 1
    c.step(10)
    c.main = 0
    c.step(20)
    self.assertEqual(c.cam.main, 1)
    c.step(200)
    self.assertEqual((c.cam.main, c.cam.lfa), (0, 0))
    self.assertEqual(len(c.cam.main_presses), 2)  # his and the panda's
    c.engage()
    self.assertEqual(c.cam.main, 0)

  def test_three_tries_then_quiet(self):
    c = with_main()
    c.cam.deaf = 99
    c.brake = 1
    c.step(1000)
    self.assertEqual(c.cam.main, 1)
    off = c.cam.main_presses[1:]
    self.assertEqual(len(off), 3)
    self.assertEqual(c.cam.lfa_presses, [])  # never with MAIN on
    self.assertTrue(all(30 <= b - a <= 34 for a, b in itertools.pairwise(off)), off)
    # again once controls were back, or once MAIN was seen off
    c.brake = 0
    c.step(5)
    c.press(Buttons.SET)
    self.assertTrue(c.on)
    c.step(40)
    c.brake = 1
    c.step(200)
    self.assertEqual(len(c.cam.main_presses), 7)
    c.cam.main = 0
    c.step(10)
    c.cam.main, c.cam.deaf = 1, 0
    c.step(100)
    self.assertEqual(len(c.cam.main_presses), 8)
    self.assertEqual(c.cam.main, 0)

  def test_one_press_is_never_two(self):
    """over every answer time, whatever ends the engagement and whenever: the camera's MAIN ends off after one press"""
    for delay in range(2, 26, 3):
      for after in range(0, 40, 3):  # the end comes while the press for MAIN on is out, looked at, or over
        c = car(main_delay=delay).engage()
        self.assertTrue(c.ask())
        c.step(after)
        c.brake = 1
        c.step(200)
        self.assertEqual(c.cam.main, 0, (delay, after))
        self.assertLessEqual(len(c.cam.main_presses), 2)
        gaps = [b - a for a, b in itertools.pairwise(c.cam.main_presses)]
        self.assertTrue(all(g >= 30 for g in gaps), (delay, after, gaps))

  def test_driver_button_ends_a_press(self):
    """his press at the same moment: nothing of ours beside it, and none for a while after it"""
    for what, (kind, button), phase in itertools.product(("on", "off"), (("button", Buttons.RESUME), ("button", Buttons.SET), ("button", 3),
                                                         ("main", 1), ("normal_main", 1), ("lfa_button", 1)), range(0, 10, 2)):
      with self.subTest(what=what, kind=kind, button=button, phase=phase):
        c = car(main_delay=12).engage() if what == "on" else with_main(main_delay=12)
        if what == "on":
          self.assertTrue(c.ask())
        else:
          c.brake = 1
          c.pressing()
        c.step(phase)
        setattr(c, kind, button)
        start = len(c.sent)
        c.step(12)
        setattr(c, kind, 0)
        c.step(28)
        self.assertTrue(all(a == b for a, b in c.sent[start:]))

  def test_set_beside_a_take_back(self):
    """SET or RES at any moment after the brake: openpilot ends up on with MAIN off, or off; never a second change of MAIN"""
    for wait in range(60):
      c = with_main()
      c.brake = 1
      c.step(4)
      c.brake = 0
      c.step(wait)
      c.press(Buttons.RESUME)
      c.step(150)
      self.assertEqual(c.on, c.cam.main == 1 or c.driver_main, wait)
      if not c.on:
        self.assertEqual(c.cam.main, 0)
        c.press(Buttons.RESUME)
        self.assertTrue(c.on, wait)
      self.assertLessEqual(len(c.cam.main_presses), 2)

  def test_no_controls_while_a_take_back_press_is_out(self):
    """SET let go while the camera has the press and has not answered would engage and end at once. Once its MAIN is off, or the
    three tries are over, SET engages"""
    for deaf in (0, 9):
      c = with_main(main_delay=10)
      c.brake = 1
      c.step(4)
      c.brake = 0
      c.cam.deaf = deaf
      c.pressing()
      c.step(3)
      c.button = Buttons.SET
      c.step(2)
      self.assertEqual(1, c.cam.main)
      c.button = 0
      while c.state("hyundai_press") == MAIN_OFF and c.cam.main:
        c.step(1)
        self.assertFalse(c.on)
      c.step(150 if deaf else 4)
      self.assertEqual(int(deaf > 0), c.cam.main)
      c.press(Buttons.SET)
      for _ in range(60):
        self.assertTrue(c.step(1).on)

  def test_unknown_camera_state_is_no_press(self):
    c = with_main()
    c.off.add("scc")
    c.step(300)
    self.assertFalse(c.on)
    self.assertEqual(len(c.cam.main_presses), 1)
    c.off.clear()
    c.step(100)
    self.assertEqual(len(c.cam.main_presses), 2)
    self.assertEqual(c.cam.main, 0)
    # while a press is out
    c = with_main()
    c.brake = 1
    c.pressing()
    c.off.add("scc")
    c.step(200)
    self.assertLessEqual(c.cam.lengths[-1], 5)
    self.assertEqual(len(c.cam.main_presses), 2)

  def test_bad_button_frame_ends_a_press(self):
    def crc(dat):
      return bytes([dat[0] ^ 1]) + dat[1:]

    c = with_main(main_delay=12)
    c.brake = 1
    c.pressing()
    c.break_frame = crc
    c.step(20)
    self.assertEqual(c.cam.lengths[-1], 1)
    self.assertTrue(all(a == b for a, b in c.sent[-10:]))
    c.step(20)
    self.assertEqual(c.cam.main, 0)
    # a silence of the button frames
    c = with_main(main_delay=12)
    c.brake = 1
    c.pressing()
    c.off.add("buttons")
    c.step(6)
    c.off.clear()
    c.step(10)
    self.assertEqual(c.cam.lengths[-1], 1)

  def test_repeated_or_missing_counter_ends_a_press(self):
    """the car's counter stands still or jumps: that frame goes as it is, and no press for a while; 14 is followed by 0"""
    for what, change, phase in itertools.product((MAIN_ON, MAIN_OFF, LFA), (-1, 1, 7), (0, 2, 4)):
      with self.subTest(what=what, change=change, phase=phase):
        c = car(main_delay=12).engage() if what == MAIN_ON else with_main(main_delay=12)
        if what == MAIN_ON:
          self.assertTrue(c.ask())
        else:
          c.brake = 1
          c.pressing(what)
        c.step(phase)
        c.counter = (c.counter + change) % 15
        start = len(c.sent)
        c.step(28)
        self.assertEqual(14, len(c.sent[start:]))
        self.assertTrue(all(a == b for a, b in c.sent[start:]))
        c.step(200)
        self.assertEqual((1, 2) if what == MAIN_ON and phase else (0, 0), (c.cam.main, c.cam.lfa))
    for phase in range(15):
      c = car().engage().step(2 * phase)
      c.cam.deaf = 9
      self.assertTrue(c.ask())
      c.step(20)
      self.assertEqual([5], c.cam.lengths, phase)

  def test_bad_button_frame_keeps_the_next_press_away(self):
    """a bad frame, or a gap, late in the look after a press"""
    def crc(dat):
      return bytes([dat[0] ^ 1]) + dat[1:]

    for how in ("none", "bad", "gap"):
      c = with_main()
      c.cam.deaf = 99
      c.brake = 1
      c.pressing()
      begun = len(c.cam.main_presses)
      c.step(22)
      if how == "bad":
        c.break_frame = crc
      elif how == "gap":
        c.off.add("buttons")
        c.step(6)
        c.off.clear()
      c.step(2)
      end = c.n
      c.until(lambda c=c, begun=begun: len(c.cam.main_presses) > begun)
      self.assertEqual(c.cam.main_presses[-1] - end >= 28, how != "none", how)

  def test_bad_frame_with_lfa_is_not_his(self):
    c = with_main()
    c.break_frame = lambda dat: dat[:2] + bytes([LFA_BIT]) + dat[3:]
    c.step(40)
    c.brake = 1
    c.step(300)
    self.assertEqual((c.cam.main, c.cam.lfa), (0, 0))

  def test_other_length_or_id_is_forwarded(self):
    out = libsafety_py.ffi.new("CANPacket_t *")
    for dat, extended, bus, addr in ((button_frame(3) + bytes(8), 0, 0, 0x1CF), (button_frame(3)[:7], 0, 0, 0x1CF),
                                     (button_frame(3), 1, 0, 0x1CF), (button_frame(3), 0, 1, 0x1CF), (button_frame(3), 0, 2, 0x1CF),
                                     (button_frame(3), 0, 0, 0x1AA)):
      c = with_main()
      c.brake = 1
      c.pressing()
      msg = libsafety_py.make_CANPacket(addr, bus, dat)
      msg.extended = extended
      self.assertFalse(c.lib.safety_rx_tx_hook(msg, out), (len(dat), extended, bus, addr))

  def test_his_main_press_right_after_ours(self):
    """The camera may take his press and ours for one. Whatever he wanted, openpilot is off then and the camera's MAIN and LFA end off"""
    alone = 0
    for what, delay, offset, held in itertools.product((MAIN_ON, MAIN_OFF), (4, 6, 8), range(14), (6, 20)):
      c = car(main_delay=delay).engage() if what == MAIN_ON else with_main(main_delay=delay)
      if what == MAIN_ON:
        self.assertTrue(c.ask())
      else:
        c.brake = 1
        c.pressing()
      c.step(offset)
      c.main = 1
      c.step(held)
      c.main = 0
      for i in range(300):
        c.step(1)
        self.assertFalse(c.on)
        if c.cam.main:
          alone = max(alone, i + 1)
      self.assertEqual((0, 0), (c.cam.main, c.cam.lfa), (what, delay, offset, held))
    self.assertLess(alone, 50)  # from the end of his press: the wait, and the camera's answer

  def test_a_repeated_main_frame_is_no_press(self):
    """a MAIN frame of an earlier press comes once more after SET: openpilot stays on. His next press ends it"""
    for camera_main, age in itertools.product((False, True), (0, 1, 2, 7, 13)):
      with self.subTest(camera_main=camera_main, age=age):
        c = with_main() if camera_main else car().engage()
        c.cam.deaf = 99  # its MAIN stays as it is
        c.main = 1
        c.step(2)
        self.assertFalse(c.on)
        old, c.main = c.sent[-1][0], 0
        self.assertEqual(MAIN_BIT, old[2])
        c.step(6).engage()
        while c.counter != ((old[1] >> 4) + age) % 15:
          c.step(1)
        self.assertEqual((True, not camera_main), (c.on, c.driver_main))
        c.through(libsafety_py.make_CANPacket(0x1CF, 0, old), 0)
        self.assertTrue(c.on)
        self.assertTrue(c.step(40).on)
        c.main = 1
        c.step(4)
        self.assertFalse(c.on)

  def test_a_repeated_main_frame_with_the_setting_off(self):
    """as in 1.0.41: with the camera's MAIN off any MAIN frame ends controls"""
    c = car(alt_exp=HDA & ~ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HDA_MAIN).engage()
    c.through(libsafety_py.make_CANPacket(0x1CF, 0, button_frame((c.counter + 9) % 15, MAIN_BIT)), 0)
    self.assertFalse(c.on)

  def test_his_main_after_button_frames_went_missing(self):
    """the first frame after a gap is no press, the next one is"""
    c = with_main()
    c.cam.deaf = 99
    c.off.add("buttons")
    c.step(12)
    self.assertTrue(c.on)
    c.counter = (c.counter + 14) % 15
    c.off.clear()
    c.main = 1
    start = len(c.sent)
    for frames in (1, 2):
      while len(c.sent) < start + frames:
        c.step(1)
      self.assertEqual(frames == 1, c.on)

  def test_after_pandad_started_again(self):
    """pandad puts the panda through ELM327 and back: MAIN goes off. Whose LFA it is the panda no longer knows, so that stays"""
    c = with_main()
    param = c.lib.get_current_safety_param()
    self.assertEqual(0, c.lib.set_safety_hooks(CarParams.SafetyModel.elm327, 1))
    self.assertEqual(0, c.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param))
    c.step(200)
    self.assertEqual((False, 0, 2), (c.on, c.cam.main, c.cam.lfa))
    self.assertEqual(2, len(c.cam.main_presses))

  # *** LFA

  def test_lfa_only_if_it_came_with_main(self):
    for before, his in itertools.product((0, 1, 2, 3), (False, True)):
      with self.subTest(before=before, his=his):
        c = Car(lfa_with_main=True)
        c.cam.lfa = before
        c.step(40).engage()
        self.assertTrue(c.ask())
        c.step(60)
        if his:  # he turns it off and on himself
          for _ in range(2):
            c.lfa_button = 1
            c.step(10)
            c.lfa_button = 0
            c.step(40)
        lfa, presses = c.cam.lfa, len(c.cam.lfa_presses)
        c.brake = 1
        c.step(300)
        self.assertEqual(c.cam.main, 0)
        ours = before == 0 and not his
        self.assertEqual(len(c.cam.lfa_presses) - presses, int(ours))
        self.assertEqual(c.cam.lfa, 0 if ours else lfa)

  def test_lfa_stays_ours_over_a_gap_of_main(self):
    """SCC_CONTROL gone for a moment, in any part of it: MAIN is not known then, which is not off. No press while it lasts, and after
    it both go off. An LFA press of his in the gap makes it his"""
    def gap(c, ticks, his=False):
      c.off.add("scc")
      c.step(12)
      self.assertFalse(c.state("hyundai_camera_main_known"))
      presses = len(c.cam.main_presses + c.cam.lfa_presses)
      c.lfa_button = int(his)
      c.step(8)
      c.lfa_button = 0
      c.step(ticks)
      self.assertEqual(presses + his, len(c.cam.main_presses + c.cam.lfa_presses))
      c.off.clear()
      c.step(300)

    for part, ticks in itertools.product(("engaged", MAIN_OFF, LFA), (0, 300)):
      with self.subTest(part=part, ticks=ticks):
        c = with_main()
        if part != "engaged":
          c.brake = 1
          c.pressing(part)
        gap(c, ticks)
        self.assertEqual((False, 0, 0), (c.on, c.cam.main, c.cam.lfa))
    c = with_main()
    gap(c, 40, his=True)
    self.assertEqual((0, 0, 1), (c.cam.main, c.cam.lfa, len(c.cam.lfa_presses)))
    # and one that he turns on just before MAIN is known again did not come with MAIN
    c = with_main()
    for press in range(2):
      if press:
        c.off.add("scc")
        c.step(12)
      c.lfa_button = 1
      c.step(10)
      c.lfa_button = 0
      c.until(lambda on=press: c.cam.lfa == on)
    c.step(5)
    c.off.clear()
    c.step(40)
    self.assertTrue(c.state("hyundai_camera_main_known"))
    c.brake = 1
    c.step(300)
    self.assertEqual((0, 1, 2), (c.cam.main, c.cam.lfa, len(c.cam.lfa_presses)))
    # nor does a gap give three more tries
    c = with_main()
    c.cam.deaf, c.brake = 99, 1
    c.step(300)
    self.assertEqual(4, len(c.cam.main_presses))
    gap(c, 0)
    self.assertEqual((1, 4), (c.cam.main, len(c.cam.main_presses)))

  def test_lfa_of_either_kind_after_his_resume(self):
    """LFA shows 1 or 2; a RES of his in between is no LFA button"""
    for lfa in (1, 2):
      c = with_main()
      c.cam.lfa = lfa
      c.step(20)
      c.button = Buttons.RESUME
      c.step(10)
      c.button = 0
      c.step(40)
      c.brake = 1
      c.step(300)
      self.assertEqual((c.cam.main, c.cam.lfa, len(c.cam.lfa_presses)), (0, 0, 1), lfa)

  def test_lfa_that_shows_just_before_main(self):
    for lead, ours in ((3, True), (9, True), (30, False)):
      c = Car(lfa_with_main=False).step(40).engage()
      c.cam.lfa = 2
      c.step(lead - lead % 5 if lead < 30 else lead)
      c.cam.main = 1
      c.step(20)
      c.brake = 1
      c.step(300)
      self.assertEqual(c.cam.lfa == 0, ours, lead)

  def test_lfa_press_as_long_as_the_cameras_answer_needs(self):
    c = with_main()
    c.brake = 1
    c.step(300)
    self.assertEqual(c.cam.lengths[-1], 8)
    for a, b in c.sent:
      if b[2] & LFA_BIT:
        self.assertEqual(b, button_frame(a[1] >> 4, LFA_BIT))

  def test_lfa_three_tries_then_quiet(self):
    c = with_main()
    c.brake = 1
    c.until(lambda: not c.cam.main)
    c.cam.deaf = 99
    c.step(1000)
    self.assertEqual(len(c.cam.lfa_presses), 3)
    # again once LFA came on with MAIN anew
    c.cam.lfa, c.cam.deaf, c.brake = 0, 0, 0
    c.step(40).engage()
    self.assertTrue(c.ask())
    c.step(60)
    c.brake = 1
    c.step(300)
    self.assertEqual((c.cam.main, c.cam.lfa, len(c.cam.lfa_presses)), (0, 0, 4))
    del c.cam.lfa_presses[3:]
    self.assertTrue(all(60 <= b - a <= 64 for a, b in itertools.pairwise(c.cam.lfa_presses)))

  def test_lfa_stale_or_invalid(self):
    for how in ("stale", "corrupt"):
      c = with_main()
      c.brake = 1
      c.off.add("lfa_icon")
      if how == "corrupt":
        for _ in range(30):
          c.lfa_frame(corrupt=True)
          c.step(5)
      c.step(200)
      self.assertEqual(c.cam.main, 0)
      self.assertEqual(c.cam.lfa_presses, [], how)
      c.off.clear()
      c.step(100)
      self.assertEqual(len(c.cam.lfa_presses), 1)

  def test_lfa_press_ends_with_controls(self):
    c = with_main()
    c.brake = 1
    c.pressing(LFA)
    c.brake = 0
    c.lib.safety_a.state.hyundai_driver_main = c.lib.safety_b.state.hyundai_driver_main = True
    c.lib.set_controls_allowed(True)
    c.step(40)
    self.assertLess(c.cam.lengths[-1], 8)

  def test_lfa_not_known_as_main_came_on(self):
    """whose LFA it is cannot be told then, nor from a frame of another length"""
    for length in (None, 8):
      c = car().engage()
      c.off.add("lfa_icon")
      c.step(40)
      self.assertTrue(c.ask())
      for _ in range(60):
        if length:
          dat = bytearray(length)
          dat[:2] = (hkg_can_fd_checksum(0x1E0, None, dat) ^ 0x5F29).to_bytes(2, "little")  # as the panda sums a length it does not know
          msg = libsafety_py.make_CANPacket(0x1E0, 2, bytes(dat))
          self.assertFalse(c.lib.safety_rx_tx_hook(msg, libsafety_py.ffi.new("CANPacket_t *")))
        c.step(1)
      self.assertEqual((c.cam.main, c.cam.lfa), (1, 2))
      c.off.clear()
      c.brake = 1
      c.step(300)
      self.assertEqual((c.cam.main, c.cam.lfa, c.cam.lfa_presses), (0, 2, []), length)

  def test_lfa_known_at_the_first_frame(self):
    """MAIN and LFA on before the panda's mode began: LFA was his"""
    c = Car()
    c.cam.main, c.cam.lfa = 1, 2
    c.step(300)
    self.assertEqual((c.cam.main, c.cam.lfa), (0, 2))

  # *** the heartbeat

  def test_heartbeat_loss_takes_main_back_before_the_relay_closes(self):
    """openpilot engaged, pandad gone at any moment of the second: controls end and MAIN and LFA are off before the count that
    makes the panda silent, also when the camera misses two presses of MAIN"""
    for phase, deaf in itertools.product(range(0, 100, 7), (0, 2)):
      with self.subTest(phase=phase, deaf=deaf):
        c = with_main()
        c.step(phase)
        c.heartbeat, c.cam.deaf = False, deaf
        while c.missed < CLOSES:
          self.assertEqual(c.on, c.missed < 2)
          c.step(1)
        self.assertEqual((c.cam.main, c.cam.lfa), (0, 0))

  def test_heartbeat_loss_starts_without_the_wait(self):
    c = with_main()
    c.heartbeat = False
    c.until(lambda: not c.on)
    c.step(3)
    self.assertEqual(c.state("hyundai_press"), MAIN_OFF)
    # he presses SET while openpilot is gone: it is taken away again and the press goes on
    c = with_main()
    c.heartbeat = False
    c.until(lambda: not c.on)
    c.lib.set_controls_allowed(True)
    c.step(60)
    self.assertEqual(c.cam.main, 0)
    self.assertFalse(c.ask())

  def test_one_missed_check_is_nothing(self):
    c = with_main()
    for _ in range(5):
      c.heartbeat = False
      c.until(lambda: c.missed)
      c.heartbeat = True
      c.step(99)
    self.assertTrue(c.on)
    self.assertEqual(c.cam.main, 1)

  def test_heartbeat_count_is_capped_and_starts_over(self):
    c = car()
    for _ in range(300):
      c.lib.safety_heartbeat_check()
    self.assertEqual(c.state("heartbeat_missed"), 255)
    c.lib.safety_heartbeat(False)
    self.assertEqual(c.state("heartbeat_missed"), 0)
    c.lib.safety_heartbeat_check()
    c.lib.set_safety_hooks(c.lib.get_current_safety_mode(), c.lib.get_current_safety_param())
    self.assertEqual(c.state("heartbeat_missed"), 0)

  def test_heartbeat_rule_ends_with_the_mode(self):
    for alt_exp in (STANDSTILL, HDA):
      c = Car(alt_exp).step(40)
      self.assertEqual(0, c.lib.set_safety_hooks(CarParams.SafetyModel.toyota, 0))
      c.lib.safety_heartbeat(True)
      c.lib.set_controls_allowed(True)
      for _ in range(CLOSES):
        c.lib.safety_heartbeat_check()
      self.assertTrue(c.on, alt_exp)

  # *** without it, and the other button frames

  def test_off_is_as_before(self):
    """the same minute with and without the opt-in, in every mode without it: no frame changes, no request is taken, and a lost
    heartbeat is the panda's own business"""
    for alt_exp, param in ((STANDSTILL, PARAM), (STANDSTILL, PARAM | SPAS), (STANDSTILL, PARAM | CORNER), (STANDSTILL, PARAM | CORNER | SPAS),
                           (HDA & ~STANDSTILL, PARAM), (HDA, PARAM & ~4)):  # MAIN without the standstill engage, without openpilot longitudinal
      with self.subTest(alt_exp=alt_exp, param=param):
        c = Car(alt_exp, param)
        c.step(40)
        c.press()
        c.step(40)
        self.assertFalse(c.ask())
        c.main = 1
        c.step(10)
        c.main = 0
        c.step(50)
        self.assertEqual(c.cam.main, 1)
        c.press()
        self.assertFalse(c.ask())
        on = c.on
        c.heartbeat = False
        c.step(450)
        self.assertEqual(c.on, on)
        self.assertEqual(c.cam.main, 1)
        c.brake = 1
        c.step(300)
        self.assertEqual(c.cam.main, 1)
        self.assertTrue(all(a == b for a, b in c.sent))
        # nor were the panda to know of idle button frames
        c = Car(alt_exp, param).step(40)
        for s in (c.lib.safety_a.state, c.lib.safety_b.state):
          s.hyundai_press_rx_ts, s.hyundai_press_rx_tick = s.hyundai_standstill_ts, s.hyundai_standstill_tick
          s.hyundai_driver_main = s.hyundai_camera_main_known = s.controls_allowed = True
        self.assertFalse(c.ask())

  def test_request_with_every_list(self):
    for param in (PARAM, PARAM | SPAS, PARAM | CORNER, PARAM | CORNER | SPAS):
      self.assertTrue(Car(HDA, param).step(40).engage().ask(), param)

  def test_resume_and_cancel_alone(self):
    """openpilot's RES / CANCEL for the camera carry no other button: MAIN beside one would turn the camera's MAIN off or on"""
    for alt_exp in (STANDSTILL, HDA):
      c = car(alt_exp=alt_exp)
      for controls, button, extra in itertools.product((False, True), range(8), range(32)):
        bits = button | extra << 3
        c.lib.set_controls_allowed(controls)
        c.lib.set_cruise_engaged_prev(controls)
        ok = controls and button in (Buttons.RESUME, Buttons.CANCEL) and not bits & (MAIN_BIT | NORMAL_MAIN_BIT | LFA_BIT)
        self.assertEqual(c.ask(button_frame(3, bits), bus=2), ok, (controls, bits))
        self.assertFalse(c.ask(button_frame(3, bits)))


if __name__ == "__main__":
  unittest.main()
