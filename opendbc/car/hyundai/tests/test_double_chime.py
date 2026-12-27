"""The camera's double chime (CCNC_0x161 SOUNDS_4 2) on the cluster: hidden only as its pausing LFA plays it, sounding in a lane departure
or beside a collision icon. The controller, the panda's rule and the camera in one loop (test_hyundai_ioniq9_controller.py). No copy may
be refused: the cluster would lose that frame."""
import random
import unittest

from opendbc.car.hyundai.hyundaicanfd import CLUSTER_SOUNDS_2, CLUSTER_SOUNDS_4, LFAHDA_INFO_PU, LFAHDA_WARNING_SOUND, _field, _set_field
from opendbc.car.hyundai.tests import test_hyundai_ioniq9_controller as controller
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import LFAHDA_CLUSTER, VisualAlert, cluster_prompts
from opendbc.car.hyundai.tests.test_lfa_cancel import CANCELLED, CancelLoop
from opendbc.safety.tests.test_hyundai_canfd_angle import CLUSTER_CHIME_WARNS, CLUSTER_COLLISION

QUIET = controller.TestIoniq9ClusterCopy.QUIET
PAUSE = QUIET | {"SOUNDS_4": 2}  # the camera's LFA pauses: LKA_ICON gray
LANE_WARNS = [{field: value} for field, value in CLUSTER_CHIME_WARNS if field not in CLUSTER_COLLISION]


class TestDoubleChime(unittest.TestCase):
  def setUp(self, alpha_long=True):
    self.alpha_long = alpha_long
    self.loop = CancelLoop(alpha_long)
    self.loop.cluster_values = dict(QUIET)
    self.loop.bench.cam_values["LFAHDA_CLUSTER"] = {}
    self.loop.bench.raw_cam = bytes(16)
    self.loop.set_speed(15.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()

  def camera(self, values, n, **kw):
    """n camera frames of these values: SOUNDS_4 of each as the cluster gets it; self.sounds: HDA_LFA_WrnSnd of each 0x1E0 sent"""
    self.loop.cluster_values = dict(values)
    kw = dict(enabled=True, long_active=self.alpha_long, lat_active=True, angle=self.loop.measured()) | kw
    start, self.sent = len(self.loop.cluster), []
    for _ in range(n * 5):
      self.sent += [dat for addr, _, dat, _ in self.loop.step(**kw) if addr == LFAHDA_CLUSTER]
    self.assertEqual([], self.loop.refused)
    self.got = [dat for _, dat in self.loop.cluster[start:]]
    self.sounds = [_field(dat, LFAHDA_WARNING_SOUND) for dat in self.sent]
    return [_field(dat, CLUSTER_SOUNDS_4) for dat in self.got]

  def warning_sound(self, value, popup=0):
    dat = bytearray(16)
    _set_field(dat, LFAHDA_WARNING_SOUND, value)
    _set_field(dat, LFAHDA_INFO_PU, popup)
    self.loop.bench.raw_cam = bytes(dat)

  def test_the_pausing_lfa_is_hidden(self):
    for alpha_long in (True, False):
      self.setUp(alpha_long)
      for a2 in (0, 1, 2):
        self.assertEqual([0] * 20, self.camera(PAUSE | {"ALERTS_2": a2}, 20))
        self.assertEqual({0}, {cluster_prompts(d)["alerts_2"] for d in self.got})
        self.camera(QUIET, 2)

  def test_a_warning_sounds_from_its_first_frame(self):
    for alpha_long in (True, False):
      self.setUp(alpha_long)
      for a2 in (0, 1, 2):
        for field, value in CLUSTER_CHIME_WARNS:
          self.assertEqual([2] * 3, self.camera(PAUSE | {"ALERTS_2": a2, field: value}, 3), (a2, field, value))
          self.assertEqual({0}, {cluster_prompts(d)["alerts_2"] for d in self.got})  # the hands-off text goes as ever
          self.assertEqual([0] * 2, self.camera(QUIET, 2))

  def test_it_sounds_to_its_end(self):
    # recorded: LKA_ICON blinks green and off, the lines white and orange, and the icon may be gray again before the chime ends
    for sign in LANE_WARNS:
      self.assertEqual([2] * 2, self.camera(PAUSE | sign, 2))
      self.assertEqual([2] * 18, self.camera(PAUSE, 18), sign)
      self.camera(QUIET, 1)
      self.assertEqual([0] * 5, self.camera(PAUSE, 5), sign)  # the next one is its own

  def test_a_departure_during_the_pause(self):
    # recorded once: the pausing LFA's chime ends as the car leaves its lane. From there on it sounds
    self.assertEqual([0] * 18, self.camera(PAUSE, 18))
    self.assertEqual([2] * 2, self.camera(PAUSE | {"LKA_ICON": 4}, 2))

  def test_a_shaking_wheel(self):
    # CCNC_0x162 VIBRATE, which the panda does not look at here
    self.loop.cars = {"VIBRATE": 1}
    self.camera(QUIET, 2)
    self.assertEqual([2] * 5, self.camera(PAUSE, 5))
    self.loop.cars = {}
    self.assertEqual([2] * 5, self.camera(PAUSE, 5))
    self.camera(QUIET, 2)
    self.assertEqual([0] * 5, self.camera(PAUSE, 5))

  def test_other_lines(self):
    for line in (0, 1, 2, 3, 5, 6):
      self.assertEqual([0] * 3, self.camera(PAUSE | {"LANELINE_LEFT": line, "LANELINE_RIGHT": line}, 3), line)

  def test_the_camera_stops_in_between(self):
    self.assertEqual([2] * 2, self.camera(PAUSE | {"LKA_ICON": 4}, 2))
    self.loop.cluster_values = None
    for _ in range(40):
      self.loop.step(enabled=True, long_active=True, lat_active=True, angle=self.loop.measured())
    self.assertEqual({0}, set(self.camera(PAUSE, 5)[1:]))

  def test_the_other_message(self):
    # the camera's 0x1E0 carries the same sound (HDA_LFA_WrnSnd 1) from one frame after SOUNDS_4 to one frame after it
    for sign, want in (({}, 0), *((sign, 1) for sign in LANE_WARNS)):
      self.warning_sound(0)
      self.camera(QUIET, 10)
      self.camera(PAUSE | sign, 1)
      self.warning_sound(1, popup=6)
      self.camera(PAUSE | sign, 10)
      self.assertEqual({want}, set(self.sounds[1:]), sign)
      self.camera(QUIET, 1)
      self.assertEqual([want], self.sounds, sign)
      self.assertEqual({0}, {_field(dat, LFAHDA_INFO_PU) for dat in self.sent})  # the pop-up goes as ever
      self.camera(QUIET, 10)
      self.assertEqual({0}, set(self.sounds[4:]), sign)  # what is still there belongs to the hands-off prompt

  def test_lfa_cancel(self):
    # its text, beep and chime go together or not at all
    for sign, want in (({}, (0, 0, 0)), ({"LKA_ICON": 4}, (3, 6, 2)), ({"LANELINE_LEFT": 4}, (3, 6, 2))):
      self.setUp()
      self.camera(PAUSE | CANCELLED | sign, 10)
      for dat in self.got:
        self.assertEqual(want, (cluster_prompts(dat)["alerts_2"], _field(dat, CLUSTER_SOUNDS_2), _field(dat, CLUSTER_SOUNDS_4)), sign)
    self.setUp()
    self.camera(PAUSE | {"LKA_ICON": 4}, 2)
    self.assertEqual([2] * 5, self.camera(PAUSE | CANCELLED, 5))  # still the departure's chime
    self.setUp()
    self.camera(QUIET | CANCELLED | {"LKA_ICON": 4}, 10)  # without the chime a lane sign changes nothing
    self.assertEqual({0}, {cluster_prompts(dat)["alerts_2"] for dat in self.got})

  def test_our_own_alert_and_disengaged(self):
    self.assertEqual([2] * 5, self.camera(PAUSE, 6, visual_alert=VisualAlert.steerRequired)[1:])
    self.camera(QUIET, 2, enabled=False, long_active=False, lat_active=False)
    self.assertEqual({2}, set(self.camera(PAUSE, 5, enabled=False, long_active=False, lat_active=False)))

  def test_never_refused(self):
    # frames at random, each for one or two camera frames: the cluster gets every one, and a chime beside a sign always sounds
    rng = random.Random(4)
    choices = {"SOUNDS_4": (0, 0, 2, 2, 2, 3), "LKA_ICON": (3,) * 9 + (4, 0, 1), "LANELINE_LEFT": (2,) * 9 + (4,), "LANELINE_RIGHT": (2,) * 9 + (6, 4),
               "ALERTS_2": (0, 0, 1, 2, 3), "SOUNDS_2": (0, 0, 3, 6), "ALERTS_5": (0,) * 6 + (5,), "ALERTS_3": (0,) * 6 + (19,),
               "FCA_ICON": (0,) * 9 + (1,), "BCA_LEFT": (0,) * 9 + (2,)}
    for alpha_long in (True, False):
      self.setUp(alpha_long)
      hidden = kept = 0
      for _ in range(400):
        values = {field: rng.choice(options) for field, options in choices.items()}
        got = self.camera(QUIET | values, rng.choice((1, 1, 2)))
        if values["SOUNDS_4"] == 2:
          warns = any(values.get(field) == value for field, value in CLUSTER_CHIME_WARNS)
          self.assertTrue(set(got) == {2} if warns else set(got) <= {0, 2}, values)
          hidden, kept = hidden + (0 in got), kept + (2 in got)
      self.assertGreater(min(hidden, kept), 8)


if __name__ == "__main__":
  unittest.main()
