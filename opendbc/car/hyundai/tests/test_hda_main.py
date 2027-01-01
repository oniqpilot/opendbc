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
    self.car_got: list[bytes] = []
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
      out = [f for f in frames() if (f.address, f.src) != (ADDRESS, 0)]
      if self.now % 2 == 0:  # 50 Hz
        button = self.bench.values['CRUISE_BUTTONS']
        main_bit = 0x08 if button.get('ADAPTIVE_CRUISE_MAIN_BTN') else 0
        dat = button_frame(self.now // 2 % 15, button['CRUISE_BUTTONS'] | main_bit | self.bits)
        out.append(CanData(ADDRESS, dat, 0))
        self.to_camera(dat)
      for f in out:
        if (f.address, f.src) == (0x1E0, 2):
          assert not self.lib.safety_rx_tx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat), libsafety_py.ffi.new("CANPacket_t *"))
      return out
    self.bench.frames = with_buttons
    self.set_speed(speed)
    self.run(60)

  def to_camera(self, dat):
    """as fdcan.h, but for the RX hook, which Loop runs with the others"""
    msg, out = libsafety_py.make_CANPacket(ADDRESS, 0, dat), libsafety_py.ffi.new("CANPacket_t *")
    assert self.lib.safety_fwd_hook(0, ADDRESS) == 2
    sent = bytes(out.data[0:8]) if self.lib.safety_rx_tx_hook(msg, out) else dat
    self.cam.buttons(self.now, sent)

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
              lda_button=change.pop("lda_button", 0),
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

  def test_his_own_lfa_stays(self):
    loop = HdaLoop()
    loop.cam.lfa = 1
    loop.run(20)
    loop.press(SET)
    loop.run(300)
    self.assertEqual(1, loop.cam.main)
    loop.brake(True)
    loop.run(300)
    self.assertEqual((0, 1, []), (loop.cam.main, loop.cam.lfa, loop.cam.lfa_presses))


if __name__ == "__main__":
  unittest.main()
