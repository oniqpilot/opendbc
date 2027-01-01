"""The camera's "lane following assist deactivated" (CCNC_0x161 ALERTS_2 3, SOUNDS_2 6) on the cluster while openpilot steers:
the controller, the panda's rule and the camera in one loop (test_hyundai_ioniq9_controller.py). No copy may be refused: the
cluster would lose that frame."""
import itertools
import unittest

from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.lfa_cancel import LfaCancel
from opendbc.car.hyundai.tests import test_hyundai_ioniq9_controller as controller
from opendbc.car.hyundai.hyundaicanfd import CLUSTER_SOUNDS_2, _field, hkg_can_fd_checksum
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import CAM
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import CCNC, LFA_ALT, Loop, VisualAlert, cluster_prompts, lfa_alt_fields, only
from opendbc.car.hyundai.values import Buttons
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE

QUIET = controller.TestIoniq9ClusterCopy.QUIET
CANCELLED = {"ALERTS_2": 3, "SOUNDS_2": 6}
CANCEL_BITS = 3 << 134 | 6 << 164
CHIME_BITS = 2 << 172
HOST_FRAMES, STOP_FRAMES = 25, 40  # of lfa_cancel.py: since our steering, since a stop
CAMERA_FRAMES = 5  # one camera frame


class CancelLoop(Loop):
  """Loop with the camera's CCNC_0x162 beside its 0x161, and an openpilot LFA_ALT the panda never gets (lost) or refuses"""
  def __init__(self, alpha_long=True):
    super().__init__(alpha_long=alpha_long)
    self.cars: dict | None = {}
    self.lost = False
    frames = self.bench.frames

    def with_cars():
      out = frames()
      if self.cars is not None and self.bench.counter % 5 == 0:
        out.append(CanData(0x162, bytes(self.bench.pt.make_can_msg("CCNC_0x162", CAM, self.cars)[1]), CAM))
      return out
    self.bench.frames = with_cars

  def step(self, *args, **kw):
    out = super().step(*args, **kw)
    if self.lost:
      self.echoes = [CanData(e.address, e.dat, 192) if e.address == LFA_ALT else e for e in self.echoes]
    return out


class TestLfaCancel(unittest.TestCase):
  DISPLAY_BITS = controller.TestIoniq9ClusterCopy.DISPLAY_BITS

  def setUp(self, alpha_long=True):
    self.loop = CancelLoop(alpha_long)
    self.loop.cluster_values = dict(QUIET)
    self.speed(15.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()

  def speed(self, v):
    self.loop.set_speed(v)

  def run_frames(self, n, steer=True, **kw):
    """n frames; (frame, dat) of what the cluster got. steer False: latActive false"""
    out = []
    kw = dict(enabled=True, long_active=True, lat_active=steer, angle=self.loop.measured()) | kw
    for i in range(n):
      start = len(self.loop.cluster)
      self.sends = self.loop.step(**kw)
      out += [(i, d) for _, d in self.loop.cluster[start:]]
    return out

  def cancel(self, **other):
    self.loop.cluster_values = QUIET | CANCELLED | other

  def changed(self, dat):
    cam = next(d for d in reversed(self.loop.cam_cluster) if d[2] == dat[2])
    self.assertEqual(hkg_can_fd_checksum(CCNC, None, bytearray(dat)), int.from_bytes(dat[:2], 'little'))
    return (int.from_bytes(dat, 'little') ^ int.from_bytes(cam, 'little')) & ~self.DISPLAY_BITS

  def assert_hidden(self, stream, bits=CANCEL_BITS):
    self.assertTrue(stream)
    self.assertEqual({bits}, {self.changed(d) for _, d in stream})
    self.assertEqual([], self.loop.refused)

  def assert_shown(self, stream):
    self.assertTrue(stream)
    self.assertEqual({0}, {self.changed(d) for _, d in stream})
    self.assertEqual({3}, {cluster_prompts(d)['alerts_2'] for _, d in stream})
    self.assertEqual([], self.loop.refused)

  def first_shown(self, stream, bits=CANCEL_BITS):
    """the frame the message is first on the cluster; it stays from there on, in whole or not at all"""
    self.assertEqual([], self.loop.refused)
    self.assertLessEqual({self.changed(d) for _, d in stream}, {0, bits})
    shown = [cluster_prompts(d)['alerts_2'] == 3 for _, d in stream]
    self.assertEqual(sorted(shown), shown)
    return next((i for (i, _), s in zip(stream, shown, strict=True) if s), None)

  def test_hidden_while_steering(self):
    self.cancel()
    self.assert_hidden(self.run_frames(500))
    self.loop.cluster_values = dict(QUIET)
    self.assertEqual({0}, {self.changed(d) for _, d in self.run_frames(20)})

  def test_chime_goes_with_it(self):
    self.cancel(SOUNDS_4=2)
    self.assert_hidden(self.run_frames(100), CANCEL_BITS | CHIME_BITS)
    self.cancel()
    self.assert_hidden(self.run_frames(100))

  def test_scc_hold_prompt_beside_it(self):
    # hidden beside a hold prompt that is hidden too; on the gas (long not active) that one stays, and so does this
    self.cancel(ALERTS_5=5)
    self.assert_hidden(self.run_frames(50), CANCEL_BITS | 5 << 152)
    self.setUp()
    self.cancel(ALERTS_5=5)
    self.assert_shown(self.run_frames(50, long_active=False))

  def test_scc_refusal_beside_it(self):
    self.cancel(ALERTS_5=4)
    self.assert_shown(self.run_frames(50))

  def test_not_engaged(self):
    self.run_frames(5, enabled=False, steer=False, long_active=False)
    self.cancel()
    self.assert_shown(self.run_frames(50, enabled=False, steer=False, long_active=False))

  def test_driver_monitoring_alert(self):
    self.cancel()
    self.assert_shown(self.run_frames(50, visual_alert=VisualAlert.steerRequired))

  def test_beside_anything_else(self):
    others = [{f: v} for f, v in (("ALERTS_1", 11), ("ALERTS_3", 26), ("ALERTS_3", 12), ("ALERTS_4", 145), ("ALERTS_5", 1), ("FCA_ICON", 1),
                                  ("FCA_ALT_ICON", 1), ("FCA_IMAGE", 2), ("BCA_LEFT", 2), ("BCA_RIGHT", 2), ("LCA_LEFT_ARROW", 1),
                                  ("LCA_RIGHT_ARROW", 1), ("SOUNDS_1", 1), ("SOUNDS_3", 1))]
    others += [{"SOUNDS_2": v} for v in range(16) if v != 6] + [{"SOUNDS_4": v} for v in range(1, 8) if v != 2]
    others += [{"ALERTS_2": v} for v in range(4, 32)]
    for other in others:
      self.loop.cluster_values = dict(QUIET)
      self.run_frames(10)
      self.cancel(**other)
      stream = self.run_frames(10)[1:]
      self.assertEqual({0}, {self.changed(d) for _, d in stream}, other)
      self.assertEqual([], self.loop.refused, other)

  def test_faults_in_the_other_frame(self):
    for cars in ({"VIBRATE": 1}, {"FAULT_LFA": 1}, {"FAULT_FCA": 1}, {"FAULT_ESS": 1}, None):
      self.setUp()
      self.loop.cars = cars
      if cars is None:
        self.loop.CI.CS.cluster_cars_dat = b""  # never seen
        self.loop.CI.can_parsers[self._cam()].message_states[0x162].dat = b""
      self.run_frames(5)
      self.cancel()
      self.assert_shown(self.run_frames(20))

  def _cam(self):
    return next(b for b, p in self.loop.CI.can_parsers.items() if 0x162 in p.message_states and p.bus == CAM)

  def test_back_when_our_steering_stops(self):
    # latActive false while moving: within 0.25 s and one camera frame, whatever the phase; then until the camera clears it, even
    # when openpilot steers again
    for phase in range(CAMERA_FRAMES):
      self.setUp()
      self.cancel()
      self.assert_hidden(self.run_frames(30 + phase))
      at = self.first_shown(self.run_frames(60, steer=False))
      self.assertTrue(HOST_FRAMES - 2 <= at <= HOST_FRAMES + CAMERA_FRAMES, at)
      stream = self.run_frames(150)
      self.assertEqual(2, lfa_alt_fields(only(self.sends, LFA_ALT)[2])['lvl2'])
      self.assert_shown(stream)
      self.loop.cluster_values = dict(QUIET)
      self.run_frames(10)
      self.cancel()  # the next one is a new message
      self.assert_hidden(self.run_frames(30))

  def test_short_gaps_do_not_flash(self):
    # the longest recorded burst of refusals that ended by itself (12 frames), and one frame without latActive with the start
    # check after it
    self.cancel()
    for _ in range(5):
      self.loop.lost = True
      stream = self.run_frames(12)
      self.loop.lost = False
      stream += self.run_frames(23) + self.run_frames(1, steer=False) + self.run_frames(40)
      self.assert_hidden(stream)

  def test_shown_once_beside_a_warning_stays(self):
    self.cancel(FCA_ICON=1)
    self.assert_shown(self.run_frames(20))
    self.cancel()  # the warning goes, the text does not go with it
    self.assert_shown(self.run_frames(20))

  def test_refused_steering(self):
    # level 2 goes out and none is accepted: as good as not steering
    self.cancel()
    self.assert_hidden(self.run_frames(30))
    self.loop.lost = True
    at = self.first_shown(self.run_frames(60))
    self.assertTrue(HOST_FRAMES - 2 <= at <= HOST_FRAMES + CAMERA_FRAMES + 2, at)

  def ride(self, v, accel, n, steer):
    """n frames from speed v; steer(v): latActive. (stream, frame 0.3 m/s was passed, last speed)"""
    stream, passed = [], None
    for i in range(n):
      last, v = v, max(v + accel * 0.01, 0.)
      if last <= 0.3 < v:
        passed = i
      self.speed(v)
      stream += [(i, d) for _, d in self.run_frames(1, steer=steer(v))]
    return stream, passed, v

  def test_stopping_and_pulling_away(self):
    # the recorded 13:41 case: down through the speeds where lateral ends, a stop, and away again, slowly and past 0.45 m/s in
    # 0.04 s. With steering back after the start check (0.2 s) hidden throughout; without it shown 0.4 s after the stop
    for accel in (0.5, 2., 4.):
      for phase in range(CAMERA_FRAMES):
        for back in (True, False):
          self.setUp()
          self.cancel()
          stream, _, v = self.ride(1.5, -accel, int(150 / accel) + 100 + phase, lambda v: v > 0.3)
          self.assert_hidden(stream)
          stream, left, _ = self.ride(v, accel, int(30 / accel) + 80, lambda v, back=back: back and v > 0.3)
          at, case = self.first_shown(stream), (accel, phase, back)
          if back:
            self.assertEqual(2, lfa_alt_fields(only(self.sends, LFA_ALT)[2])['lvl2'], case)
            self.assertIsNone(at, case)
          else:
            self.assertTrue(STOP_FRAMES - 1 <= at - left <= STOP_FRAMES + CAMERA_FRAMES, (case, at, left))

  def test_message_begins_as_the_car_stops(self):
    # long after our steering, on the first frame openpilot counts as stopped: the panda's slower speed must allow it already
    for phase in range(CAMERA_FRAMES):
      self.setUp()
      _, _, v = self.ride(3., -3., 80 + phase, lambda v: False)
      while v > 0.3:
        _, _, v = self.ride(v, -3., 1, lambda v: False)
      self.cancel()
      stream, _, _ = self.ride(v, -3., 30, lambda v: False)
      self.assert_hidden(stream)

  def test_limits(self):
    for frames, stop in ((HOST_FRAMES, False), (STOP_FRAMES, True)):
      for age in (frames, frames + 1):
        rule = LfaCancel()
        self.assertFalse(rule.hide(True, True))  # nothing accepted yet
        rule.hide(False, True)
        rule.update([], stop)
        rule.on_sent(7, not stop)
        rule.update([] if stop else [(7, False)], False)
        for i in range(age):
          rule.on_sent(8 + i, False)
        self.assertEqual(age == frames, rule.hide(True, True), (stop, age))
    for kph, hidden in ((1.0625, True), (1.09375, False)):  # 0.295, 0.304 m/s
      self.setUp()
      self.speed(kph / 3.6)
      self.run_frames(50, steer=False)
      self.cancel()
      (self.assert_hidden if hidden else self.assert_shown)(self.run_frames(20, steer=False))

  def test_ends_of_engagement(self):
    # brake, cancel button, MAIN off: on the next camera frame, though CC says enabled for a few loops more
    def brake(): self.loop.bench.values['TCS']['DriverBraking'] = 1
    def cancel(): self.loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = Buttons.CANCEL
    def main_off(): self.loop.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    for end in (brake, cancel, main_off):
      for phase in range(CAMERA_FRAMES):
        for lag in (0, 1, 3):
          self.setUp()
          self.cancel()
          self.assert_hidden(self.run_frames(30 + phase))
          sent = len(self.loop.cam_cluster)
          end()
          stream = self.run_frames(lag) + self.run_frames(30, enabled=False, steer=False, long_active=False)
          case = (end.__name__, phase, lag)
          self.assertFalse(self.loop.lib.get_controls_allowed(), case)
          # a cancel seen before CC has it: one copy on the panda's one-frame grace, so a camera frame comes with its copy
          self.assertEqual({(d[2], 3) for d in self.loop.cam_cluster[sent:]}, {(d[2], cluster_prompts(d)['alerts_2']) for _, d in stream}, case)
          self.assertEqual({0}, {self.changed(d) for _, d in stream}, case)

  def test_stock_cruise(self):
    # the stock cruise drives (no openpilot longitudinal): the same rule beside its real SCC display, whose hold prompt keeps the
    # message. The stock cruise going off exits the panda's controls: back on the next camera frame, none lost
    kw = dict(long_active=False)
    for phase in range(CAMERA_FRAMES):
      self.setUp(alpha_long=False)
      self.assertTrue(self.loop.CP.pcmCruise)
      self.cancel(SOUNDS_4=2)
      self.assert_hidden(self.run_frames(30 + phase, **kw), CANCEL_BITS | CHIME_BITS)
      at = self.first_shown(self.run_frames(60, steer=False, **kw), CANCEL_BITS | CHIME_BITS)
      self.assertTrue(HOST_FRAMES - 2 <= at <= HOST_FRAMES + CAMERA_FRAMES, at)
      self.setUp(alpha_long=False)
      self.cancel(ALERTS_5=5)
      self.assert_shown(self.run_frames(20, **kw))
      for lag in (0, 1, 3):
        self.setUp(alpha_long=False)
        self.cancel()
        self.assert_hidden(self.run_frames(30 + phase, **kw))
        sent = len(self.loop.cam_cluster)
        self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
        stream = self.run_frames(lag, **kw) + self.run_frames(30, enabled=False, steer=False, **kw)
        self.assertFalse(self.loop.lib.get_controls_allowed())
        self.assertEqual({d[2] for d in self.loop.cam_cluster[sent:]}, {d[2] for _, d in stream}, (phase, lag))
        self.assert_shown(stream)

  def test_brake_held_at_a_stop(self):
    # still engaged, but the hands-off prompts show then too
    self.speed(0.)
    self.loop.lib.set_controls_allowed(False)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    self.run_frames(40, enabled=False, steer=False, long_active=False)
    self.loop.engage()
    self.cancel()
    self.assert_shown(self.run_frames(30, steer=False))


class TestHdaTexts(unittest.TestCase):
  """ "Highway driving assist deactivated" (ALERTS_2 4, the same beep) and "press OK to enable lane change assist" (6, silent), each with its opt-in"""

  HDA_OFF, PRESS_OK = {"ALERTS_2": 4, "SOUNDS_2": 6}, {"ALERTS_2": 6}
  OPT_INS = {4: ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HIDE_HDA_OFF, 6: ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_HIDE_PRESS_OK}

  def setUp(self, host=(4, 6), panda=(4, 6)):
    self.loop = CancelLoop(True)
    self.loop.CI.CC.hide_hda_off, self.loop.CI.CC.hide_press_ok = 4 in host, 6 in host
    self.loop.lib.safety_alternative_experience(sum(self.OPT_INS[text] for text in panda))
    assert self.loop.lib.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, self.loop.CP.safetyConfigs[-1].safetyParam) == 0
    self.loop.lib.init_tests()
    self.loop.cluster_values = dict(QUIET)
    self.loop.set_speed(15.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()

  def tearDown(self):
    self.loop.lib.set_alternative_experience(0)

  def texts(self, n, steer=True, **kw):
    """what the cluster shows for n frames, of both fields; no copy refused"""
    kw = dict(enabled=True, long_active=True, lat_active=steer) | kw
    start = len(self.loop.cluster)
    for _ in range(n):
      self.loop.step(angle=self.loop.measured(), **kw)
    self.assertEqual([], self.loop.refused)
    return [(cluster_prompts(d)['alerts_2'], _field(d, CLUSTER_SOUNDS_2)) for _, d in self.loop.cluster[start:]]

  def test_hidden_while_steering(self):
    for message in (self.HDA_OFF, self.PRESS_OK):
      self.loop.cluster_values = QUIET | message
      self.assertEqual({(0, 0)}, set(self.texts(200)))
      self.loop.cluster_values = dict(QUIET)
      self.texts(10)

  def test_hda_off_as_the_camera_sends_it(self):
    """drive 56, all 6 times: the text, 0.2 s later for 1 to 2 s the prompt about the grasp beside it, then the text alone. The prompt stays"""
    for extra, frames in (({}, 20), ({"ALERTS_5": 1}, 150), ({}, 150)):
      self.loop.cluster_values = QUIET | self.HDA_OFF | extra
      start = len(self.loop.cluster)
      self.assertEqual({(0, 0)}, set(self.texts(frames)))
      self.assertEqual(extra.get("ALERTS_5", 0), cluster_prompts(self.loop.cluster[-1][1])["alerts_5"])
      self.assertGreater(len(self.loop.cluster), start)

  def test_a_double_chime_is_never_hidden_with_hda_off(self):
    for extra in ({}, {"ALERTS_5": 1}):
      self.loop.cluster_values = QUIET | self.HDA_OFF | {"SOUNDS_4": 2} | extra
      self.assertEqual({(4, 6)}, set(self.texts(50)))
      self.assertEqual(2, cluster_prompts(self.loop.cluster[-1][1])["sounds_4"])
      self.loop.cluster_values = dict(QUIET)
      self.texts(10)

  def test_each_has_its_own_opt_in(self):
    for host in ((), (4,), (6,)):
      self.setUp(host, host)
      for text, message, beep in ((4, self.HDA_OFF, 6), (6, self.PRESS_OK, 0)):
        self.loop.cluster_values = QUIET | message
        self.assertEqual({(0, 0) if text in host else (text, beep)}, set(self.texts(50)), (host, text))

  def test_shown_when_openpilot_does_not_steer(self):
    for stopped, (shows, message) in itertools.product((False, True), (((4, 6), self.HDA_OFF), ((6, 0), self.PRESS_OK))):
      self.setUp()
      if stopped:
        self.loop.set_speed(0.)
      self.texts(HOST_FRAMES + CAMERA_FRAMES, steer=False)
      self.loop.cluster_values = QUIET | message
      self.assertEqual({shows}, set(self.texts(50, steer=False)))
      self.assertEqual({shows}, set(self.texts(100)))  # once shown it stays until the camera takes it down
      self.loop.cluster_values = dict(QUIET)
      self.texts(20)
      self.loop.cluster_values = QUIET | message
      self.assertEqual({shows} if stopped else {(0, 0)}, set(self.texts(50, steer=not stopped)))

  def test_comes_back_when_steering_stops(self):
    for message in (self.HDA_OFF, self.PRESS_OK):
      self.setUp()
      self.loop.cluster_values = QUIET | message
      self.assertEqual({(0, 0)}, set(self.texts(50)))
      shown = [text != 0 for text, _ in self.texts(60, steer=False)]
      self.assertEqual(sorted(shown), shown)
      self.assertLessEqual(abs(shown.index(True) * CAMERA_FRAMES - HOST_FRAMES), CAMERA_FRAMES)

  def test_shown_when_not_engaged_or_driver_monitoring_asks(self):
    for kw in (dict(enabled=False, steer=False, long_active=False), dict(visual_alert=VisualAlert.steerRequired)):
      for text, message in ((4, self.HDA_OFF), (6, self.PRESS_OK)):
        self.setUp()
        self.texts(5, **kw)
        self.loop.cluster_values = QUIET | message
        self.assertEqual({text}, {t for t, _ in self.texts(50, **kw)})

  def test_shown_beside_anything_else(self):
    others = [{"ALERTS_1": 11}, {"ALERTS_3": 26}, {"ALERTS_4": 145}, {"ALERTS_5": 4}, {"FCA_ICON": 1}, {"BCA_LEFT": 2}, {"SOUNDS_1": 1}, {"SOUNDS_3": 1},
              {"SOUNDS_4": 1}]
    for text, message, extra in ((4, self.HDA_OFF, [{"SOUNDS_2": 3}, {"SOUNDS_2": 0}]), (6, self.PRESS_OK, [{"SOUNDS_2": 6}, {"SOUNDS_4": 2}])):
      for other in others + extra:
        self.loop.cluster_values = dict(QUIET)
        self.texts(10)
        self.loop.cluster_values = QUIET | message | other
        self.assertEqual({text}, {t for t, _ in self.texts(15)[1:]}, (text, other))


if __name__ == "__main__":
  unittest.main()
