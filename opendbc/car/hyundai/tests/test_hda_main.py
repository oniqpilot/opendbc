"""The stock HDA's MAIN (hda_main.py) in one loop: the real car port and controller, the real panda, and the safety tests' camera, which
answers the presses that reach it. The driver engages with SET while the camera's MAIN is off."""
import itertools
import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hda_main import ADDRESS, BETWEEN_FRAMES, ENGAGED_FRAMES, REQUEST, STUCK_FRAMES
from opendbc.car.hyundai.standstill_engage import StandstillEngage
from opendbc.car.hyundai.tests.test_standstill_engage import CANCEL, RES, SET, StopLoop
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_hyundai_canfd_hda_main import Camera, button_frame

OPT_INS = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_STANDSTILL_ENGAGE | ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HDA_MAIN
LFA_BIT = 0x80
TOWN = 50 / 3.6


class HdaLoop(StopLoop):
  def __init__(self, speed=TOWN, main=True, road=True, **camera):
    self.cam = Camera(**camera)
    self.asked: list[int] = []  # the frame of each request the panda took
    self.refused_asks = 0
    self.bits = 0  # of the driver, beside the cruise buttons
    self.now = 0
    self.again = b""  # an earlier button frame that comes once more, after the next one
    self.lfa_silent = self.main_silent = self.no_buttons = False
    super().__init__()
    self.hda = self.CI.CC.hda_main
    self.hda.enabled, self.hda.road = main, road
    self.engage_state.ask_with_main = main
    self.lib.safety_alternative_experience(OPT_INS if main else OPT_INS & ~ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HDA_MAIN)
    assert self.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.CP.safetyConfigs[-1].safetyParam) == 0
    self.lib.init_tests()
    self.lib.safety_heartbeat(False)
    frames = self.bench.frames

    def with_buttons():
      self.now += 1
      self.cam.tick(self.now)
      self.camera_main(self.cam.main)
      self.bench.cam_values['LFAHDA_CLUSTER'] = {'LFA_ICON': self.cam.lfa}
      out = [f for f in frames() if (f.address, f.src) != (ADDRESS, 0) and not (self.lfa_silent and f.address == 0x1E0) and
             not (self.main_silent and (f.address, f.src) == (0x1A0, 2))]
      if self.now % 2 == 0 and not self.no_buttons:  # 50 Hz
        button = self.bench.values['CRUISE_BUTTONS']
        main_bit = 0x08 if button.get('ADAPTIVE_CRUISE_MAIN_BTN') else 0
        out.append(CanData(ADDRESS, button_frame(self.now // 2 % 15, button['CRUISE_BUTTONS'] | main_bit | self.bits), 0))
        if self.again:
          out.append(CanData(ADDRESS, self.again, 0))
          self.again = b""
      return out
    self.bench.frames = with_buttons
    self.set_speed(speed)
    self.run(60)

  def after_rx(self, pkt):
    out = libsafety_py.ffi.new("CANPacket_t *")
    if (pkt.addr, pkt.bus) in ((ADDRESS, 0), (0x1E0, 2)):
      sent = self.lib.safety_rx_tx_hook(pkt, out)
      if pkt.addr == ADDRESS:
        self.cam.buttons(self.now, bytes((out if sent else pkt).data[0:8]))
      else:
        assert not sent

  def run(self, n=1, **kw):
    for _ in range(n):
      super().run(1, **kw)
      for addr, _bus, _dat, allowed in self.sends:
        if addr == ADDRESS:
          self.asked += [self.now] if allowed else []
          self.refused_asks += not allowed
    return self

  def brake(self, on):
    self.bench.values['TCS']['DriverBraking'] = int(on)


class TestHdaMain(unittest.TestCase):
  def tearDown(self):
    libsafety_py.libsafety.set_alternative_experience(0)

  def engaged(self, button=SET, **kw):
    loop = HdaLoop(**kw)
    loop.press(button)
    self.assertTrue(loop.on and loop.panda)
    return loop

  def with_main(self, **kw):
    loop = self.engaged(**kw)
    for _ in range(300):
      self.assertTrue(loop.run(1).on and loop.panda)
    self.assertEqual((1, 1, 0), (loop.cam.main, len(loop.asked), loop.refused_asks))
    return loop

  def test_openpilot_stays_on_while_main_comes_on(self):
    for button, speed, main_delay, before in itertools.chain(
        itertools.product((SET,), (TOWN,), (4, 5, 6, 7, 8), (0, 1, 3)), ((RES, TOWN, 6, 0), (SET, 20 / 3.6, 6, 2), (SET, 110 / 3.6, 6, 4))):
      loop = self.engaged(button, speed=speed, main_delay=main_delay)
      loop.run(before)
      for _ in range(200):
        loop.run(1)
        self.assertTrue(loop.on and loop.panda and loop.cs.cruiseState.available and loop.cs.canValid)
      self.assertEqual((1, 1), (loop.cam.main, len(loop.cam.main_presses)))
      self.assertEqual((1, 0), (len(loop.asked), loop.refused_asks))

  def test_waits_a_second(self):
    loop = HdaLoop()
    loop.press(SET, n=5)
    start = loop.now
    while not loop.on:
      start = loop.run(1).now
    loop.run(200)
    self.assertLessEqual(abs(loop.asked[0] - start - ENGAGED_FRAMES + loop.ANSWER), loop.ANSWER)

  def test_taken_back_after_every_end(self):
    ends = {"brake": lambda x: x.brake(True), "cancel": lambda x: x.buttons(CANCEL), "main": lambda x: x.buttons(main=1)}
    for name, end in ends.items():
      loop = self.with_main()
      end(loop)
      loop.run(6)
      loop.brake(False)
      loop.buttons()
      loop.run(300)
      self.assertEqual((False, 0, 0), (loop.on, loop.cam.main, loop.cam.lfa), name)
      self.assertFalse(loop.hda.stuck)
      count = len(loop.cam.main_presses)
      loop.run(500)
      self.assertEqual(count, len(loop.cam.main_presses), name)

  def test_his_main_right_after_ours(self):
    """The camera takes both for one press and its MAIN stays on: his still ends openpilot, here and in the panda, and MAIN goes off"""
    merged = 0
    for wait, held in itertools.product(range(12), (4, 20)):
      loop = self.engaged()
      while not loop.asked:
        loop.run(1)
      loop.run(wait)
      loop.buttons(main=1)
      loop.run(held)
      merged += loop.cam.main == 1
      self.assertEqual((False, False), (loop.on, loop.panda), (wait, held))
      loop.buttons()
      for _ in range(200):
        self.assertFalse(loop.run(1).on)
      self.assertEqual((0, 0), (loop.cam.main, loop.cam.lfa), (wait, held))
    self.assertGreater(merged, 5)

  def test_a_repeated_main_frame_is_no_press(self):
    """as in the panda: an earlier MAIN frame that comes once more ends nothing, whether the camera's MAIN is on or not"""
    for camera_main, age in itertools.product((False, True), (0, 3, 9)):
      loop = HdaLoop(road=False)
      loop.cam.main, loop.cam.deaf = int(camera_main), 100
      loop.run(200)  # the panda's three tries to take it back are over
      loop.press(SET)
      self.assertTrue(loop.on and loop.panda)
      loop.buttons(main=1)
      loop.run(4)
      self.assertFalse(loop.on or loop.panda)
      old = button_frame(loop.now // 2 % 15, 0x08)
      loop.buttons()
      loop.run(200)
      loop.press(SET)
      while loop.now // 2 % 15 != ((old[1] >> 4) + age) % 15:
        loop.run(1)
      self.assertEqual((True, True, not camera_main), (loop.on, loop.panda, loop.engage_state.active))
      loop.again = old
      for _ in range(60):
        self.assertTrue(loop.run(1).on and loop.panda, (camera_main, age))
      self.assertEqual(b"", loop.again)
      loop.buttons(main=1)
      loop.run(4)
      self.assertFalse(loop.on or loop.panda)

  def test_a_press_of_one_frame_at_every_counter(self):
    loop = HdaLoop(road=False)
    for counter in range(15):
      loop.press(SET)
      self.assertTrue(loop.on and loop.panda)
      while (loop.now + 1) % 2 or (loop.now + 1) // 2 % 15 != counter:
        loop.run(1)
      loop.buttons(main=1)
      self.assertFalse(loop.run(1).on or loop.panda, counter)
      loop.buttons()
      loop.run(60)
      loop.cam.main = 0
      loop.run(20)

  def test_more_button_frames_at_once_than_the_parser_has_times_for(self):
    """a first update after a long wait: the newest ones count"""
    for pressed in (False, True):
      loop = HdaLoop(road=False)
      loop.press(SET)
      self.assertTrue(loop.on)
      first = loop.now // 2 + 1
      frames = [(loop.bench.t + (i + 1) * 20_000_000, [CanData(ADDRESS, button_frame((first + i) % 15, 0x08 if pressed and i == 590 else 0), 0)])
                for i in range(600)]
      loop.CI.update(frames)
      self.assertEqual(pressed, loop.engage_state.refused)

  def test_a_repeated_main_frame_with_the_setting_off(self):
    """as in 1.0.41: with the camera's MAIN off any MAIN frame ends openpilot"""
    loop = HdaLoop(main=False)
    loop.press(SET)
    self.assertTrue(loop.on and loop.panda)
    while loop.now % 2 == 0 or loop.bench.counter % 10 > 4:  # a button frame is next, and no report of the panda that would end it as well
      loop.run(1)
    loop.again = button_frame((loop.now // 2 + 9) % 15, 0x08)
    self.assertFalse(loop.run(1).on or loop.panda)

  def test_his_main_after_button_frames_went_missing(self):
    loop = self.with_main()
    loop.cam.deaf = 100
    loop.no_buttons = True
    loop.run(30)  # the counter is where it would be by then: only the time tells
    self.assertTrue(loop.on and loop.panda)
    loop.no_buttons = False
    loop.buttons(main=1)
    ends = [(loop.run(1).on, loop.panda) for _ in range(6)]
    self.assertEqual([(True, True)] * 2 + [(False, False)] * 2, [e for i, e in enumerate(ends) if i in (0, 1, 4, 5)])
    self.assertTrue(all(on == panda for on, panda in ends))

  def test_his_main_with_the_setting_off(self):
    """as before: what the camera makes of it counts"""
    for setting in (False, True):
      loop = HdaLoop(main=setting)
      loop.cam.main = 1
      loop.run(20)
      loop.press(SET)
      self.assertTrue(loop.on and loop.panda)
      loop.cam.deaf = 100
      loop.buttons(main=1)
      loop.run(10)
      self.assertEqual((not setting, not setting), (loop.on, loop.panda))

  def test_set_at_any_moment_of_the_take_back(self):
    """A short SET while the camera has the press that turns its MAIN off: openpilot stays off, or comes on and stays"""
    counts = {True: 0, False: 0}
    for held, wait in itertools.product((2, 4), range(18, 34)):
      loop = self.with_main(main_delay=8)
      loop.brake(True)
      loop.run(6)
      loop.brake(False)
      loop.run(wait)
      loop.buttons(SET)
      loop.run(held)
      loop.buttons()
      states = [(loop.run(1).on, loop.panda) for _ in range(60)]
      for side in zip(*states, strict=True):
        self.assertEqual(sorted(side), list(side), (held, wait))  # never on and then off
      self.assertEqual(*states[-1])
      counts[loop.on] += 1
    self.assertTrue(all(counts.values()), counts)

  def test_set_with_main_on_waits_for_the_panda(self):
    loop = self.with_main()
    speed_changes = 0
    for _ in range(3):  # with openpilot on it is not held back
      loop.buttons(SET)
      loop.run(6)
      loop.buttons()
      for _ in range(3):
        speed_changes += sum(not b.pressed for b in loop.run(1).cs.buttonEvents)
    self.assertEqual((3, True), (speed_changes, loop.on))
    loop.cam.deaf = 100
    loop.brake(True)
    loop.run(10)
    loop.brake(False)
    loop.run(300)  # the three presses are over
    self.assertEqual(1, loop.cam.main)
    loop.buttons(SET)
    loop.run(6)
    loop.buttons()
    waited = next(i for i in range(50) if loop.run(1).on)
    self.assertLessEqual(waited, loop.ANSWER)
    self.assertTrue(loop.run(100).on and loop.panda)

  def test_what_the_panda_says_to_a_set_with_main_on(self):
    """The panda's word counts only if the camera's MAIN is as it was at the release. Without ask_with_main nobody is asked"""
    def answer(ask, allowed, main_after):
      rule = StandstillEngage(True)
      rule.ask_with_main = ask
      for i, button in enumerate((0, SET, 0)):
        rule.update(True, [False], [False], [button], [0], i + 1)
      waited = bool(rule._waiting)
      rule.panda_state(allowed, 10)
      rule.update(main_after, [False], [False], [0], [0], 11)
      return waited, rule.active, rule.refused
    self.assertEqual((True, False, False), answer(True, True, True))  # cruise is available by the camera's MAIN
    self.assertEqual((True, False, True), answer(True, False, True))
    self.assertEqual((True, False, True), answer(True, True, False))
    self.assertEqual((False, False, False), answer(False, True, True))

  def test_the_next_engagement_has_its_own(self):
    loop = self.with_main()
    loop.brake(True)
    loop.run(20)
    loop.brake(False)
    loop.run(150)
    self.assertEqual(0, loop.cam.main)
    loop.press(SET)
    for _ in range(300):
      self.assertTrue(loop.run(1).on)
    self.assertEqual((1, 2), (loop.cam.main, len(loop.asked)))

  def test_never_again_after_it_was_on(self):
    # the camera ends its HDA and its LFA after 50 s without hands and keeps its MAIN: openpilot drives on, and nothing is pressed
    loop = self.with_main()
    loop.cam.lfa = 0
    for _ in range(3 * BETWEEN_FRAMES):
      self.assertTrue(loop.run(1).on)
    self.assertEqual((1, 0, 1, []), (len(loop.asked), loop.refused_asks, len(loop.cam.main_presses), loop.cam.lfa_presses))
    # its MAIN going off by itself ends openpilot, as it did before
    loop.cam.main = 0
    self.assertFalse(loop.run(3 * BETWEEN_FRAMES).on)
    self.assertEqual((1, 1), (len(loop.asked), len(loop.cam.main_presses)))

  def test_three_asks_five_seconds_apart(self):
    loop = HdaLoop()
    loop.cam.deaf = 100
    loop.press(SET)
    loop.run(5 * BETWEEN_FRAMES)
    self.assertTrue(loop.on)
    self.assertEqual([BETWEEN_FRAMES] * 2, [b - a for a, b in zip(loop.asked, loop.asked[1:], strict=False)])
    self.assertEqual(0, loop.refused_asks)

  def test_when_not(self):
    cases = {"no road": dict(road=False), "slow": dict(speed=14 / 3.6), "off": dict(main=False)}
    for name, kw in cases.items():
      loop = self.engaged(**kw)
      loop.run(1000)
      self.assertEqual((True, [], 0), (loop.on, loop.asked, loop.refused_asks), name)
      self.assertEqual(0, loop.cam.main, name)
    loop = self.engaged()
    loop.cam.main = 1  # the driver was first
    loop.run(1000)
    self.assertEqual((True, [], 0), (loop.on, loop.asked, loop.refused_asks))

  def test_conditions_of_an_ask(self):
    """each alone holds it back, and it comes once the condition is gone"""
    from types import SimpleNamespace as NS

    from opendbc.car.hyundai.hda_main import MIN_SPEED, HdaMain
    from opendbc.car.structs import CarState
    drive, park = CarState.GearShifter.drive, CarState.GearShifter.park

    def asks(frames, hda=None, enabled=True, **change):
      rule = hda or HdaMain()
      rule.enabled, rule.road = change.pop("main", True), change.pop("road", True)
      cs = NS(camera_main=change.pop("camera_main", False), cruise_buttons=[change.pop("button", 0)], main_buttons=[change.pop("main_button", 0)],
              lda_button=change.pop("lda_button", 0), lfahda_dat=b"", lfahda_ts=0, camera_main_ts=0,
              out=NS(**dict(canValid=True, gearShifter=drive, vEgoRaw=MIN_SPEED, brakePressed=False, gasPressed=False, steerFaultTemporary=False,
                            steerFaultPermanent=False) | change))
      return rule, [m for _ in range(frames) for m in rule.update(NS(enabled=enabled), cs, NS(ECAN=0))]
    rule, sent = asks(ENGAGED_FRAMES - 1)
    self.assertEqual([], sent)
    self.assertEqual([(ADDRESS, REQUEST, 0)], [tuple(m) for m in asks(1, rule)[1]])
    for change in (dict(main=False), dict(road=False), dict(camera_main=True), dict(canValid=False), dict(gearShifter=park), dict(brakePressed=True),
                   dict(vEgoRaw=MIN_SPEED - 0.01), dict(gasPressed=True), dict(steerFaultTemporary=True), dict(steerFaultPermanent=True),
                   dict(button=1), dict(main_button=1), dict(lda_button=1), dict(enabled=False)):
      rule, sent = asks(2 * ENGAGED_FRAMES, **change)
      self.assertEqual([], sent, change)
      after = [] if change == dict(camera_main=True) else [REQUEST]  # it was on in this engagement
      self.assertEqual(after, [m[1] for m in asks(ENGAGED_FRAMES, rule)[1]], change)

  def test_stuck(self):
    loop = self.with_main()
    loop.cam.deaf = 100
    loop.brake(True)
    loop.run(10)
    loop.brake(False)
    first = next((i for i in range(2 * STUCK_FRAMES) if loop.run(1).hda.stuck), None)
    self.assertLess(abs(first - STUCK_FRAMES), 15)
    self.assertEqual(4, len(loop.cam.main_presses))  # one on, three off
    loop.press(SET)  # openpilot is on: it is no longer alone
    self.assertEqual((True, 1, False), (loop.on, loop.cam.main, loop.hda.stuck))
    loop.brake(True)
    loop.run(2 * STUCK_FRAMES)
    self.assertTrue(loop.hda.stuck)
    loop.cam.main = 0
    self.assertFalse(loop.run(2).hda.stuck)

  def test_main_gone_silent_is_not_known(self):
    """Only frames that come say that MAIN stays on. Without them nobody knows, and that is no "off" either"""
    def told(loop):
      return loop.hda.stuck, loop.hda.main_unknown

    loop = self.with_main()
    loop.cam.deaf = 100
    loop.brake(True)
    loop.run(60)
    loop.brake(False)
    self.assertEqual((1, (False, False)), (loop.cam.main, told(loop)))
    loop.main_silent = True
    loop.run(8)
    self.assertEqual((False, False), told(loop))  # its frames come every 20 ms: a late one is nothing
    loop.run(6)
    for _ in range(2 * STUCK_FRAMES):
      self.assertEqual((False, True), told(loop.run(1)))
    self.assertEqual((False, False), (loop.hda.lfa_stuck, loop.hda.lfa_unknown))  # one line at a time
    loop.main_silent = False
    self.assertEqual((False, False), told(loop.run(3)))
    first = next((i for i in range(2 * STUCK_FRAMES) if loop.run(1).hda.stuck), None)
    self.assertLess(abs(first - STUCK_FRAMES), 15)
    loop.main_silent = True  # after it was seen to stay
    self.assertEqual((False, True), told(loop.run(15)))
    loop.cam.main = 0
    loop.main_silent = False
    self.assertEqual((False, False), told(loop.run(3)))
    loop.main_silent = True  # seen off: that is how it ended
    self.assertEqual((False, False), told(loop.run(STUCK_FRAMES)))

    loop = self.with_main()  # silent while openpilot drives, and when it ends
    loop.main_silent = True
    for _ in range(30):
      self.assertEqual((False, False), (loop.run(1).hda.main_unknown, not loop.on))
    loop.brake(True)
    self.assertEqual((False, True), told(loop.run(30)))

  def test_lfa_that_stays(self):
    """The camera answers the press for its MAIN and none of the three for its LFA"""
    loop = self.with_main()
    loop.brake(True)
    while loop.cam.main:
      loop.run(1)
    loop.cam.deaf = 100
    first = next((i for i in range(2 * STUCK_FRAMES) if loop.run(1).hda.lfa_stuck), None)
    self.assertLess(abs(first - STUCK_FRAMES), 15)
    self.assertEqual((0, 2, 3, False), (loop.cam.main, loop.cam.lfa, len(loop.cam.lfa_presses), loop.hda.stuck))
    loop.cam.lfa = 1  # gray
    loop.brake(False)
    loop.run(100)
    self.assertTrue(loop.hda.lfa_stuck)
    loop.press(SET)
    self.assertEqual((True, False), (loop.on, loop.hda.lfa_stuck))
    loop.brake(True)
    loop.run(2 * STUCK_FRAMES)
    self.assertTrue(loop.hda.lfa_stuck)
    loop.cam.lfa = 0
    self.assertFalse(loop.run(10).hda.lfa_stuck)

  def test_lfa_gone_silent_is_not_known(self):
    """Only frames that come say that LFA stays on. Without them nobody knows, and that is no "off" either"""
    def alone():
      loop = self.with_main()
      loop.brake(True)
      while loop.cam.main:
        loop.run(1)
      loop.cam.deaf = 100
      return loop.run(60)

    def told(loop):
      return loop.hda.lfa_stuck, loop.hda.lfa_unknown

    loop = alone()
    self.assertEqual((False, False), told(loop))
    loop.lfa_silent = True
    loop.run(15)
    self.assertEqual((False, False), told(loop))  # its frames come every 50 ms: a late one is nothing
    loop.run(20)
    for _ in range(2 * STUCK_FRAMES):
      self.assertEqual((False, True), told(loop.run(1)))
    loop.lfa_silent = False
    self.assertEqual((False, False), told(loop.run(10)))
    first = next((i for i in range(2 * STUCK_FRAMES) if loop.run(1).hda.lfa_stuck), None)
    self.assertLess(abs(first - STUCK_FRAMES), 15)
    loop.lfa_silent = True  # after it was seen to stay
    self.assertEqual((False, True), told(loop.run(30)))
    loop.cam.lfa = 0
    loop.lfa_silent = False
    self.assertEqual((False, False), told(loop.run(10)))
    loop.lfa_silent = True  # seen off: that is how it ended
    self.assertEqual((False, False), told(loop.run(STUCK_FRAMES)))

    loop = self.engaged()  # silent before MAIN came on: "off" was the last word
    loop.lfa_silent = True
    while not loop.cam.main:
      loop.run(1)
    loop.brake(True)
    loop.run(200)
    self.assertEqual((0, 2, (False, True)), (loop.cam.main, loop.cam.lfa, told(loop)))
    loop.lfa_silent = False
    self.assertEqual((True, False), told(loop.run(STUCK_FRAMES + 20)))

    loop = self.with_main()  # silent while openpilot drives, and when it ends
    loop.lfa_silent = True
    loop.run(100)
    self.assertEqual((False, False), told(loop))
    loop.brake(True)
    loop.run(200)
    self.assertEqual((0, (False, True)), (loop.cam.main, told(loop)))

  def test_lfa_that_came_just_before_main(self):
    for lead, ours in ((1, True), (8, True), (15, False)):
      loop = self.engaged(main_delay=20)
      while not loop.cam.main:
        if loop.cam.todo and loop.cam.todo[0][0] - loop.now == lead:
          loop.cam.lfa = 2
        loop.run(1)
      loop.brake(True)
      while loop.cam.main:
        loop.run(1)
      loop.cam.deaf = 100
      self.assertEqual(ours, loop.run(STUCK_FRAMES + 50).hda.lfa_stuck, lead)

  def test_both_on_from_the_start_are_his(self):
    from types import SimpleNamespace as NS

    from opendbc.car.hyundai.hda_main import HdaMain
    hda = HdaMain()
    hda.enabled = True
    lfa_on = bytes(6) + b"\x01" + bytes(9)
    for frame in range(4 * STUCK_FRAMES):
      hda.update(NS(enabled=False), NS(camera_main=frame < 2 * STUCK_FRAMES, cruise_buttons=[0], main_buttons=[0], lda_button=0, lfahda_dat=lfa_on,
                                       lfahda_ts=frame, camera_main_ts=frame), None)
      self.assertFalse(hda.lfa_stuck or hda.lfa_unknown)

  def test_his_own_lfa_is_no_failure(self):
    def drive(before=0, press=False, after=False):
      loop = HdaLoop()
      loop.cam.lfa = before
      loop.run(20)
      loop.press(SET)
      loop.run(300)
      self.assertEqual(1, loop.cam.main)
      if press:  # off and on again
        for bits in (LFA_BIT, 0, LFA_BIT, 0):
          loop.bits = bits
          loop.run(40)
      loop.brake(True)
      for i in range(3 * STUCK_FRAMES):
        loop.bits = LFA_BIT if after and 200 <= i < 210 else 0  # both are off by then, and he wants LFA alone
        loop.run(1)
        self.assertFalse(loop.hda.stuck or loop.hda.lfa_stuck)
      self.assertEqual(0, loop.cam.main)
      return loop.cam
    cam = drive(before=1)
    self.assertEqual((1, []), (cam.lfa, cam.lfa_presses))
    self.assertEqual(2, len(drive(press=True).lfa_presses))
    self.assertEqual((1, 2), (drive(after=True).lfa, len(drive(after=True).lfa_presses)))

  def test_lfa_after_pandad_started_again(self):
    """The panda takes MAIN off again but no longer knows whose LFA it is: the line in the settings says that it stays"""
    loop = self.with_main()
    param = loop.CP.safetyConfigs[-1].safetyParam
    assert loop.lib.set_safety_hooks(CarParams.SafetyModel.elm327, 1) == 0
    loop.lib.safety_alternative_experience(OPT_INS)  # the loop's own start cleared it
    assert loop.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, param) == 0
    loop.run(2 * STUCK_FRAMES)
    self.assertEqual((False, 0, 2), (loop.on, loop.cam.main, loop.cam.lfa))
    self.assertEqual((False, True), (loop.hda.stuck, loop.hda.lfa_stuck))


if __name__ == "__main__":
  unittest.main()
