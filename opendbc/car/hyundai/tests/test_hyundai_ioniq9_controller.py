"""Ioniq 9 controller (LFA_ALT angle steering) in a closed loop with the panda's safety code.

Synthetic car frames (Bench) go to both the car port and libsafety (the C safety, ALLOW_DEBUG build, in the mode the
CarParams ask for); every frame the controller sends goes through the panda's TX hook. A frame the panda refuses never
reaches the car, so the controller must produce none, whatever openpilot asks for.
"""
import json
import math
import os
import unittest

import numpy as np

from opendbc.can.packer import CANPacker
from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car import Bus, DT_CTRL, gen_empty_fingerprint
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.hyundai.carcontroller import get_safety_CP, packed_angle
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.hyundaicanfd import CanBus, create_mdps_copy, hkg_can_fd_checksum
from opendbc.car.hyundai.tests.test_hyundai_ioniq9 import CAM, DT, E, Bench
from opendbc.car.hyundai.values import CAR, Buttons, CarControllerParams, HyundaiFlags, HyundaiSafetyFlags
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety.tests.libsafety import libsafety_py

LFA_ALT, LFA, LFAHDA_CLUSTER, CRUISE_BUTTONS, SCC_CONTROL, ADRV_0x160, MDPS = 0xCB, 0x12A, 0x1E0, 0x1CF, 0x1A0, 0x160, 0xEA
CCNC = 0x161
VisualAlert = structs.CarControl.HUDControl.VisualAlert
KPH = 1 / 3.6


def mdps_lv2(dat: bytes) -> int:
  """MDPS_ADASAciActvSta_Lv2: byte 18 bits 0-3."""
  return dat[18] & 0xF


def s14(v: int) -> int:
  return v - (1 << 14) if v & (1 << 13) else v


def lfa_alt_fields(dat: bytes) -> dict:
  """0xCB as the panda reads it (hyundai_canfd_lfa_alt_violation)."""
  return {
    'lvl2': dat[3] >> 4, 'lvl1': dat[3] & 0xF, 'angle': s14(int.from_bytes(dat[4:6], 'little') & 0x3FFF), 'gain': dat[6],
    'esa': dat[7] & 0x3, 'boost': dat[8], 'counter': dat[2], 'checksum': int.from_bytes(dat[0:2], 'little'),
  }


def scc_accel(dat: bytes) -> tuple[int, int]:
  """SCC_CONTROL (aReqValue, aReqRaw) in 0.01 m/s^2 (bits 128 and 140), as the panda reads them."""
  return (int.from_bytes(dat[16:18], 'little') & 0x7FF) - 1023, (int.from_bytes(dat[17:19], 'little') >> 4) - 1023


class Loop:
  """Car frames -> car port and panda; CarControl -> controller -> panda TX hook. 100 Hz."""

  def __init__(self, alpha_long=False):
    self.bench = Bench(alpha_long=alpha_long)
    self.CP = self.bench.CP
    self.CI = self.bench.CI
    self.lib = libsafety_py.libsafety
    cfg = self.CP.safetyConfigs[-1]
    assert str(cfg.safetyModel) == 'hyundaiCanfd'
    assert self.lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, cfg.safetyParam) == 0
    self.lib.init_tests()
    self.t_us = 0
    self.cs = None
    self.echoes: list = []  # the panda's returns of openpilot's LFA_ALT, read with the next frames
    self.follow_angle = True  # the MDPS reaches each commanded angle by the next frame
    self.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # INACTIVE; follows the accepted LFA_ALT request
    self.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1  # the driver pressed MAIN: with openpilot long it gates controls
    self.camera = []  # the MDPS frames the camera receives, in order: ('real', dat) forwarded or ('copy', dat) from openpilot
    # the camera's CCNC_0x161 (20 Hz) when set: its signals. cluster: what the car's cluster receives, in order: ('camera', dat)
    # forwarded, ('copy', dat) openpilot's; refused: openpilot's copies the panda refused
    self.cluster_values: dict | None = None
    self.cluster_counter = 0
    self.cluster: list[tuple[str, bytes]] = []
    self.refused: list[bytes] = []
    self.cam_cluster: list[bytes] = []  # every camera 0x161 sent

  def rx(self, dt=DT, cam_delay=None):
    """The car's frames after dt. With cam_delay (ns) the camera's frames reach openpilot in a second batch that much later
    (both before the controller runs), as pandad can split them; the panda sees them in the same order either way."""
    self.bench.t += dt
    self.t_us += dt // 1000
    self.lib.set_timer(self.t_us)
    frames = self.bench.frames()
    if self.cluster_values is not None and self.bench.counter % 5 == 0:
      self.cluster_counter = (self.cluster_counter + 1) % 256
      _, dat, _ = self.bench.pt.make_can_msg("CCNC_0x161", CAM, {**self.cluster_values, "COUNTER": self.cluster_counter})
      frames.append(CanData(CCNC, bytes(dat), CAM))
      self.cam_cluster.append(bytes(dat))
    for f in frames:
      if f.address == CCNC:
        # fwd hook, RX hook, then the rx_tx hook, which captures the camera's frame (fdcan.h)
        pkt = libsafety_py.make_CANPacket(f.address, f.src, f.dat)
        if self.lib.safety_fwd_hook(f.src, CCNC) == E:
          self.cluster.append(('camera', bytes(f.dat)))
        self.lib.safety_rx_hook(pkt)
        assert not self.lib.safety_rx_tx_hook(pkt, libsafety_py.ffi.new("CANPacket_t *"))
        continue
      # the panda decides forwarding first, then runs the RX hook (fdcan.h)
      if (f.address, f.src) == (MDPS, E) and self.lib.safety_fwd_hook(E, MDPS) == CAM:
        self.camera.append(('real', bytes(f.dat)))
      pkt = libsafety_py.make_CANPacket(f.address, f.src, f.dat)
      self.lib.safety_rx_hook(pkt)
      self.after_rx(pkt)
    echoes, self.echoes = self.echoes, []
    if cam_delay is None:
      batches = [(self.bench.t, frames + echoes)]
    else:
      batches = [(self.bench.t, [f for f in frames if f.src != CAM] + echoes), (self.bench.t + cam_delay, [f for f in frames if f.src == CAM])]
    self.cs = self.CI.update(batches)
    return self.cs

  def after_rx(self, pkt):
    """where fdcan.h runs the rx_tx hook"""

  def step(self, enabled=False, lat_active=False, angle=0., accel=0., long_active=False, cancel=False, resume=False,
           override=False, dt=DT, cam_delay=None, set_speed_kph=255., visual_alert=None, gap_bars=0, lead=False):
    """One frame: the car's frames, then the controller's. Returns [(addr, bus, dat, allowed)]."""
    self.rx(dt, cam_delay)
    CC = structs.CarControl()
    if visual_alert is not None:
      CC.hudControl.visualAlert = visual_alert
    CC.hudControl.leadDistanceBars = gap_bars
    CC.hudControl.leadVisible = lead
    CC.hudControl.setSpeed = set_speed_kph * CV.KPH_TO_MS  # vCruiseCluster; 255 unset
    CC.enabled = enabled
    CC.latActive = lat_active
    CC.longActive = long_active
    CC.actuators.steeringAngleDeg = angle
    CC.actuators.accel = accel
    CC.cruiseControl.cancel = cancel
    CC.cruiseControl.resume = resume
    CC.cruiseControl.override = override
    self.actuators, sends = self.CI.apply(CC.as_reader(), self.bench.t)
    out = []
    for addr, dat, bus in sends:
      allowed = bool(self.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      out.append((addr, bus, bytes(dat), allowed))
      if addr == LFA_ALT:
        self.echoes.append(CanData(addr, bytes(dat), bus + (128 if allowed else 192)))
      if addr == LFA_ALT and allowed:
        self.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = lfa_alt_fields(dat)['lvl2']
      if addr == LFA_ALT and allowed and self.follow_angle and lfa_alt_fields(dat)['lvl2'] == 2:
        self.bench.values['MDPS']['MDPS_EstStrAnglVal'] = lfa_alt_fields(dat)['angle'] / 10
      if (addr, bus) == (MDPS, CAM) and allowed:
        self.camera.append(('copy', bytes(dat)))
      if (addr, bus) == (CCNC, E) and allowed:
        self.cluster.append(('copy', bytes(dat)))
      elif (addr, bus) == (CCNC, E):
        self.refused.append(bytes(dat))
    return out

  def measured(self):
    return self.bench.values['MDPS']['MDPS_EstStrAnglVal']

  def start_steering(self, window=True, **kw):
    """Engaged, openpilot asking for the measured angle: a start is held (level 1) for START_AGREE_FRAMES - 1 frames and
    steers from the next. With window, steers on past START_WINDOW_FRAMES, after which a request far from the wheel no
    longer holds it again (the steering tests below then ask for what they test)."""
    for i in range(CarControllerParams.START_AGREE_FRAMES - 1 + (CarControllerParams.START_WINDOW_FRAMES + 1 if window else 0)):
      sends = self.step(enabled=True, lat_active=True, angle=self.measured(), **kw)
      f = lfa_alt_fields(only(sends, LFA_ALT)[2])
      assert all(allowed for *_, allowed in sends) and f['lvl2'] == (1 if i < CarControllerParams.START_AGREE_FRAMES - 1 else 2), (i, f)

  def set_speed(self, v_ms):
    kph = v_ms * 3.6
    self.bench.values['WHEEL_SPEEDS'] = {f'WHL_Spd{w}Val': kph for w in ('FL', 'FR', 'RL', 'RR')}

  def engage(self):
    """The driver presses and releases SET, the stock cruise engages: the panda allows controls."""
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      self.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      self.step()
    self.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.step()
    assert self.lib.get_controls_allowed()


def cluster_fields(dat: bytes) -> dict:
  """CCNC_0x161 display fields as the panda reads them"""
  return {'speed': dat[25], 'setspeed': dat[26] & 0xF, 'hud': dat[22] >> 5, 'lfa': dat[28] & 0x7, 'counter': dat[2]}


def cluster_rest(dat: bytes) -> bytes:
  """every bit a copy keeps from the camera's frame (the counter, warnings, pop-ups, chimes, LFA_ICON bit 227) but the display
  fields and the prompts a copy may hide (ALERTS_2, ALERTS_5, SOUNDS_4: cluster_prompts)"""
  keep = bytearray(b'\xff' * 32)
  keep[0] = keep[1] = 0
  keep[16], keep[17], keep[19], keep[21] = 0x3F, 0xF8, 0xE0, 0x8F
  keep[22], keep[25], keep[26], keep[28] = 0x1F, 0x00, 0xF0, 0xF8
  return bytes(d & k for d, k in zip(dat, keep, strict=True))


def cluster_prompts(dat: bytes) -> dict:
  v = int.from_bytes(dat, 'little')
  return {'alerts_1': v >> 128 & 0x3F, 'alerts_2': v >> 134 & 0x1F, 'alerts_5': v >> 152 & 0x1F, 'sounds_2': v >> 164 & 0xF,
          'sounds_4': v >> 172 & 0x7}


# a camera 0x161 showing its own SCC at 30 (gray), LFA white, and a busy warning state that must reach the cluster untouched
CAMERA_CLUSTER = {"SETSPEED": 1, "SETSPEED_HUD": 1, "SETSPEED_SPEED": 30, "LFA_ICON": 3, "ALERTS_2": 1, "ALERTS_5": 5,
                  "SOUNDS_2": 2, "FCA_ICON": 1, "BCA_RIGHT": 2, "LCA_LEFT_ICON": 4, "HDA_ICON": 1, "LKA_ICON": 3}


class TestIoniq9ClusterCopy(unittest.TestCase):
  """openpilot long (alpha): one copy of each camera CCNC_0x161 with openpilot's set speed, color and LFA state."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    self.loop.cluster_values = dict(CAMERA_CLUSTER)
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()

  def run_frames(self, n, **kw):
    start = len(self.loop.cluster)
    for _ in range(n):
      self.loop.step(**kw)
    return self.loop.cluster[start:]

  def assert_truthful(self, stream):
    # every copy carries the camera's frame of that counter in every bit outside the display fields and the prompts, and each
    # prompt is the camera's or hidden (0)
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    for kind, dat in stream:
      self.assertEqual(cluster_rest(by_counter[dat[2]]), cluster_rest(dat), kind)
      for field, value in cluster_prompts(dat).items():
        self.assertIn(value, (0, cluster_prompts(by_counter[dat[2]])[field]), (kind, field))

  def test_engaged(self):
    # engaged, steering: white, openpilot's 25 (below the camera's floor), LFA green; the camera's own frames stop reaching
    # the cluster after the first copy, and no copy is ever refused
    self.loop.start_steering(set_speed_kph=25.)
    stream = self.run_frames(100, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=25.)
    self.assertEqual(20, len(stream))
    self.assertTrue(all(kind == 'copy' for kind, _ in stream))
    self.assertTrue(all(cluster_fields(d) | {'counter': 0} == {'speed': 25, 'setspeed': 3, 'hud': 3, 'lfa': 2, 'counter': 0}
                        for _, d in stream))
    self.assertEqual(sorted({d[2] for _, d in stream}), sorted(d[2] for _, d in stream))  # one copy per camera frame
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)
    # the camera's hands-off text and stalled SCC prompt hidden; its other sound (SOUNDS_2) stays
    self.assertEqual({(0, 0, 2)}, {(p['alerts_2'], p['alerts_5'], p['sounds_2']) for p in map(cluster_prompts, (d for _, d in stream))})

  def test_hands_off_hidden_while_engaged_without_dm_alert(self):
    # openpilot's own driver monitoring asks for the wheel (steerRequired): the camera's hands-off text stays. Engaged but not
    # steering (standstill, low speed): hidden too; the stalled SCC prompt is hidden whenever openpilot longitudinal holds.
    # Disengaged: both are the camera's
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    stream = self.run_frames(20, visual_alert=VisualAlert.steerRequired, **kw)
    self.assertEqual({(1, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    stream = self.run_frames(20, visual_alert=VisualAlert.ldw, **kw)
    self.assertEqual({(0, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    stream = self.run_frames(20, enabled=True, long_active=True, set_speed_kph=40.)
    self.assertFalse(self.loop.CI.CC.lat_active_sent)
    self.assertEqual({(0, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    stream = self.run_frames(20, enabled=True, visual_alert=VisualAlert.steerRequired, long_active=True, set_speed_kph=40.)
    self.assertEqual({(1, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    stream = self.run_frames(20, enabled=True, set_speed_kph=40.)  # long not active: the SCC prompt is the camera's
    self.assertEqual({(0, 5)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)
    stream = self.run_frames(20, set_speed_kph=40.)  # disengaged: the camera's prompts
    self.assertEqual({(1, 5)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_hands_off_stays_while_nothing_watches_the_driver(self):
    # openpilot's driver monitoring does not run: every prompt about the hands is the camera's; the stalled SCC prompt is not one
    self.loop.CI.CC.driver_watched = False
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    stream = self.run_frames(20, **kw)
    self.assertEqual({(1, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    self.loop.CI.CC.driver_watched = True
    stream += self.run_frames(20, **kw)
    self.assertEqual({(0, 0)}, {(p['alerts_2'], p['alerts_5']) for p in map(cluster_prompts, (d for _, d in stream[-3:]))})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_hands_off_hidden_at_standstill(self):
    # engaged and stopped (openpilot does not steer at a standstill): the hands-off text and chime hidden, the LFA icon the
    # camera's (not green)
    self.loop.cluster_values = self.QUIET | {"ALERTS_2": 1, "SOUNDS_4": 2}
    self.loop.set_speed(0.)
    stream = self.run_frames(30, enabled=True, long_active=True, set_speed_kph=40.)
    self.assertFalse(self.loop.CI.CC.lat_active_sent)
    self.assertEqual({(0, 0)}, {(p['alerts_2'], p['sounds_4']) for p in map(cluster_prompts, (d for _, d in stream[1:]))})
    self.assertEqual({3}, {cluster_fields(d)['lfa'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_prompt_combinations_never_refused(self):
    # whatever the camera shows, the controller's hiding agrees with the panda's rule: no copy refused, and the hands-off chime
    # goes only beside no other alert
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    for a1 in (0, 11):
      for a2 in (0, 1, 2, 3, 9, 21):
        for a5 in (0, 4, 5):
          for s4 in (0, 2, 3):
            self.loop.cluster_values = CAMERA_CLUSTER | {"ALERTS_1": a1, "ALERTS_2": a2, "ALERTS_5": a5, "SOUNDS_4": s4,
                                                         "SOUNDS_2": 0, "FCA_ICON": 0, "BCA_RIGHT": 0}
            stream = self.run_frames(10, **kw)
            p = cluster_prompts(stream[-1][1])
            case = (a1, a2, a5, s4)
            self.assertEqual(0 if a2 in (1, 2) else a2, p['alerts_2'], case)
            alone = a1 == 0 and a2 in (0, 1, 2) and s4 == 0  # 4 goes only without another warning or chime
            self.assertEqual(4 if a5 == 4 and not alone else 0, p['alerts_5'], case)
            self.assertEqual(0 if s4 == 2 and a1 == 0 and a5 == 0 and a2 in (0, 1, 2) else s4, p['sounds_4'], case)
            self.assertEqual(a1, p['alerts_1'], case)
    # ALERTS_3 or ALERTS_4 as the only other alert: the chime is theirs and stays, the hands-off text still goes
    for other, value in (("ALERTS_3", 26), ("ALERTS_3", 1), ("ALERTS_4", 145), ("ALERTS_4", 1)):
      for a2 in (0, 1):
        self.loop.cluster_values = self.QUIET | {"ALERTS_2": a2, "SOUNDS_4": 2, other: value}
        stream = self.run_frames(10, **kw)
        self.assertEqual('copy', stream[-1][0], (other, value, a2))
        p, v = cluster_prompts(stream[-1][1]), int.from_bytes(stream[-1][1], 'little')
        self.assertEqual((0, 2), (p['alerts_2'], p['sounds_4']), (other, value, a2))
        self.assertEqual(value, v >> 139 & 0x1F if other == "ALERTS_3" else v >> 144 & 0xFF, (other, value, a2))
    self.assertEqual([], self.loop.refused)

  QUIET = CAMERA_CLUSTER | {"ALERTS_2": 0, "ALERTS_5": 0, "SOUNDS_2": 0, "FCA_ICON": 0, "BCA_RIGHT": 0}  # no prompt, warning or chime

  def refusal(self, **other):
    self.loop.cluster_values = self.QUIET | {"ALERTS_5": 4} | other

  def alerts_5(self, n=10, **kw):
    """ALERTS_5 as the cluster gets it from the second frame on; no copy refused, every other bit the camera's"""
    stream = self.run_frames(n, **kw)
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)
    self.assertTrue(stream[1:])
    return {cluster_prompts(d)['alerts_5'] for _, d in stream[1:]}

  def test_scc_refusal_hidden_only_while_engaged(self):
    # "smart cruise conditions not met": hidden while openpilot is engaged, steering or not, on the gas too (long not active);
    # not engaged, or once disengaged, the camera's
    self.loop.set_speed(0.)
    self.refusal()
    self.assertEqual({4}, self.alerts_5())
    self.assertEqual({0}, self.alerts_5(enabled=True, long_active=True))
    self.assertEqual({0}, self.alerts_5(enabled=True))
    self.assertEqual({4}, self.alerts_5())

  def test_scc_refusal_stays_when_engaging_fails(self):
    # the driver's press did nothing: neither openpilot nor the panda is engaged
    self.loop.lib.set_controls_allowed(False)
    self.refusal()
    self.assertEqual({4}, self.alerts_5(100))

  # openpilot's own display in a copy: checksum, HUD, gap, speed, color, LFA icon
  DISPLAY_BITS = 0xFFFF | 7 << 181 | 0xFFF << 200 | 7 << 224
  WARNINGS = ({"ALERTS_1": 11}, {"ALERTS_3": 26}, {"ALERTS_3": 10}, {"ALERTS_3": 15}, {"ALERTS_4": 145}, {"FCA_ICON": 2}, {"FCA_ALT_ICON": 1}, {"FCA_IMAGE": 2},
              {"BCA_LEFT": 2}, {"BCA_RIGHT": 2}, {"LCA_LEFT_ARROW": 1}, {"LCA_RIGHT_ARROW": 1}, {"DAW_ICON": 1}, {"ALERTS_2": 9},
              *({s: v} for s in ("SOUNDS_1", "SOUNDS_2", "SOUNDS_3", "SOUNDS_4") for v in range(1, 5)))

  def changed_bits(self, dat):
    cam = next(d for d in reversed(self.loop.cam_cluster) if d[2] == dat[2])
    self.assertEqual(hkg_can_fd_checksum(CCNC, None, bytearray(dat)), int.from_bytes(dat[:2], 'little'))
    return (int.from_bytes(dat, 'little') ^ int.from_bytes(cam, 'little')) & ~self.DISPLAY_BITS

  def test_scc_refusal_beside_a_warning_is_not_edited(self):
    # any warning, message, chime or icon beside it: the refusal stays, every bit the camera's
    kw = dict(enabled=True, long_active=True)
    for other in self.WARNINGS:
      self.refusal(**other)
      kind, dat = self.run_frames(10, **kw)[-1]
      self.assertEqual(('copy', 0), (kind, self.changed_bits(dat)), other)
    # alone only ALERTS_5 changes; beside the hands-off prompt both go, but with its chime the refusal stays
    for other, changed in (({}, 4 << 152), ({"ALERTS_2": 1}, 4 << 152 | 1 << 134), ({"ALERTS_2": 2}, 4 << 152 | 2 << 134),
                           ({"ALERTS_2": 2, "SOUNDS_2": 3}, 2 << 134), ({"ALERTS_2": 1, "SOUNDS_4": 2}, 1 << 134)):
      self.refusal(**other)
      kind, dat = self.run_frames(10, **kw)[-1]
      self.assertEqual(('copy', changed), (kind, self.changed_bits(dat)), other)
    self.assertEqual([], self.loop.refused)

  # the four recorded cases of the refusal beside the camera's gap pop-up (ALERTS_3 12 or 14, 12-19 to 12-22): the first frame with
  # both. A second press was accepted: its SCC is on, the refusal of the first press is out of date
  GAP_POPUP_FRAMES = {
    "00000012--8a047c0e00/10": "3c64d2c0000000004c09f0c0030000400060000400004042231e030001000000",
    "0000001d--06e159e188/24": "2ed541c0000000006c0df0c0030000400070000400004042431e030000000000",
    "00000020--4b34908dda/31": "9ee9ddc0000000008c0af0c0030000400070000400004040431e030000000000",
    "00000021--d7fbee059b/29": "790328c000000000cc05f0c0030000400070000400006041431e030000000000",
  }

  def test_scc_refusal_beside_the_gap_popup(self):
    # only the refusal goes and the panda takes the copy; not engaged both stay
    make = self.loop.bench.pt.make_can_msg
    for case, frame in self.GAP_POPUP_FRAMES.items():
      def recorded(name, bus, values, frame=frame):
        if name != "CCNC_0x161":
          return make(name, bus, values)
        dat = bytearray.fromhex(frame)
        self.assertEqual(hkg_can_fd_checksum(CCNC, None, dat), int.from_bytes(dat[:2], 'little'))
        dat[2] = values["COUNTER"]
        dat[:2] = hkg_can_fd_checksum(CCNC, None, dat).to_bytes(2, 'little')
        return CCNC, bytes(dat), bus
      self.loop.bench.pt.make_can_msg = recorded
      for engaged, changed in ((True, 4 << 152), (False, 0)):
        stream = self.run_frames(20, enabled=engaged, long_active=engaged)
        self.assertEqual({('copy', changed)}, {(kind, self.changed_bits(d)) for kind, d in stream[1:]}, (case, engaged))
      self.assertEqual([], self.loop.refused, case)

  def test_scc_refusal_beside_every_alerts_3(self):
    # 11-14 are the gap pop-up; beside a chime or a warning icon it is no longer alone
    for value in range(32):
      for other in ({}, {"SOUNDS_4": 2}, {"FCA_ALT_ICON": 1}):
        self.refusal(ALERTS_3=value, **other)
        kind, dat = self.run_frames(10, enabled=True, long_active=True)[-1]
        hidden = value in (0, 11, 12, 13, 14) and not other
        self.assertEqual(('copy', 4 << 152 if hidden else 0), (kind, self.changed_bits(dat)), (value, other))
    self.assertEqual([], self.loop.refused)

  def brake(self, pressed):
    self.loop.bench.values['TCS']['DriverBraking'] = int(pressed)

  def test_scc_refusal_with_the_brake_held_at_a_stop(self):
    # SET with the brake held at a stop engages openpilot and the panda (recorded 12-19): hidden through the hold and the release
    self.engage_with_the_brake_held()
    self.refusal()
    kw = dict(enabled=True, long_active=True)
    self.assertEqual({0}, self.alerts_5(20, **kw))
    self.assertTrue(self.loop.cs.brakePressed)
    self.brake(False)
    self.assertEqual({0}, self.alerts_5(20, **kw))

  def test_scc_refusal_after_a_brake_press(self):
    # a new brake press, a tap included, exits the panda's controls at once while CC still says enabled for a few loops: the
    # prompt is back from the first copy, and never the reason a copy is refused
    lag = 5
    for speed in (0., 5.):
      for held in (1, 3, 30):
        for phase in range(5):
          case = (speed, held, phase)
          self.setUp()
          self.loop.set_speed(speed)
          self.refusal()
          self.assertEqual({0}, self.alerts_5(30 + phase, enabled=True, long_active=True))
          self.assertTrue(self.loop.lib.get_controls_allowed())
          stream = []
          for i in range(40):
            self.brake(i < held)
            stream += self.run_frames(1, enabled=i < lag, long_active=i < lag)
          self.assertFalse(self.loop.lib.get_controls_allowed())
          self.assertEqual({4}, {cluster_prompts(d)['alerts_5'] for _, d in stream}, case)
          # after a tap shorter than the lag the set speed's color may be refused, as for any frame of the camera
          self.assertEqual({4} if self.loop.refused else set(), {cluster_prompts(d)['alerts_5'] for d in self.loop.refused}, case)
          if held > lag:
            self.assertEqual([], self.loop.refused, case)

  def engage_with_the_brake_held(self):
    self.loop.set_speed(0.)
    self.loop.lib.set_controls_allowed(False)
    self.brake(True)
    self.run_frames(40)
    self.loop.engage()

  def test_scc_refusal_pulling_away_with_the_brake_held(self):
    # the wheels turn under a held brake: the panda exits controls. CC says enabled for a few loops more: from the first frame
    # after the move the prompt is back, and no copy is refused
    for phase in range(5):
      self.setUp()
      self.engage_with_the_brake_held()
      self.refusal()
      kw = dict(enabled=True, long_active=True)
      self.assertEqual({0}, self.alerts_5(20 + phase, **kw))
      sent = len(self.loop.cam_cluster)
      self.loop.set_speed(3.)
      stream = self.run_frames(5, **kw)  # one camera frame
      self.assertFalse(self.loop.lib.get_controls_allowed())
      self.assertEqual([(self.loop.cam_cluster[sent][2], 4)], [(d[2], cluster_prompts(d)['alerts_5']) for _, d in stream], phase)
      self.assertEqual({4}, self.alerts_5(20))

  def pulse(self, name, moved, still):
    """the next step's update holds two frames of a message: moved, then still"""
    bench, frames = self.loop.bench, self.loop.bench.frames

    def two():
      bench.frames = frames
      first = CanData(*bench.pt.make_can_msg(name, E, bench.values[name] | moved))
      bench.values[name] = bench.values[name] | still
      return [first] + frames()
    bench.frames = two

  def test_scc_refusal_after_an_exit_between_two_samples(self):
    # one update holds the wheels turning and stopped again, or the brake released and pressed again: the panda exits controls
    # on the first frame while the newest sample shows nothing. The prompt is back, no copy refused, each camera frame arrives
    wheels = [f'WHL_Spd{w}Val' for w in ('FL', 'FR', 'RL', 'RR')]
    pulses = [('WHEEL_SPEEDS', {w: 13 * 0.03125}, {w: 0.}) for w in wheels] + [('TCS', {'DriverBraking': 0}, {'DriverBraking': 1})]
    for pulse in pulses:
      for phase in range(5):
        self.setUp()
        self.engage_with_the_brake_held()
        self.refusal()
        kw = dict(enabled=True, long_active=True)
        self.assertEqual({0}, self.alerts_5(30 + phase, **kw))
        sent = len(self.loop.cam_cluster)
        self.pulse(*pulse)
        stream = self.run_frames(15, **kw)
        self.assertTrue(self.loop.cs.standstill and self.loop.cs.brakePressed)
        self.assertFalse(self.loop.lib.get_controls_allowed(), pulse)
        self.assertEqual([(d[2], 4) for d in self.loop.cam_cluster[sent:]], [(d[2], cluster_prompts(d)['alerts_5']) for _, d in stream],
                         (pulse, phase))
        self.assertEqual([], self.loop.refused)

  def test_warning_beside_scc_refusal_survives_an_unseen_exit(self):
    # should the panda exit controls without openpilot seeing why, a warning beside the refusal still arrives, in every frame
    for other in self.WARNINGS:
      self.setUp()
      self.engage_with_the_brake_held()
      self.refusal()
      kw = dict(enabled=True, long_active=True)
      self.assertEqual({0}, self.alerts_5(20, **kw))
      self.loop.cluster_values = dict(self.QUIET)
      self.loop.lib.set_controls_allowed(False)
      self.run_frames(10, **kw)  # copies without a prompt: accepted, each blocks the camera's next frame
      self.refusal(**other)
      sent = len(self.loop.cam_cluster)
      stream = self.run_frames(20, **kw)
      self.assertEqual([d[2] for d in self.loop.cam_cluster[sent:]], [d[2] for _, d in stream], other)
      self.assertEqual({0}, {self.changed_bits(d) for _, d in stream}, other)
      self.assertEqual([], self.loop.refused, other)

  def test_set_speeds_below_30(self):
    for kph in (8., 15., 29., 30., 145.):
      stream = self.run_frames(10, enabled=True, long_active=True, set_speed_kph=kph)
      self.assertEqual({int(kph)}, {cluster_fields(d)['speed'] for _, d in stream if d[2] != stream[0][1][2]}, kph)
    self.assertEqual([], self.loop.refused)

  def test_standby_and_unset(self):
    # not engaged, MAIN on: gray. Unset set speed: the camera's byte. Not steering: the camera's LFA (white) stays
    stream = self.run_frames(20)
    self.assertTrue(all(cluster_fields(d) | {'counter': 0} == {'speed': 30, 'setspeed': 1, 'hud': 1, 'lfa': 3, 'counter': 0}
                        for _, d in stream))
    stream = self.run_frames(20, set_speed_kph=40.)
    self.assertEqual({40}, {cluster_fields(d)['speed'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)
    self.assert_truthful(stream)

  def test_lfa_green_only_while_steering(self):
    # latActive at a crawl, but the request 40 deg from the wheel: the start check holds it (LFA_ALT level 1, within
    # START_HOLD_MAX_FRAMES), so openpilot does not steer and the icon stays the camera's, never green
    self.loop.set_speed(5 * KPH)
    stream = self.run_frames(30, enabled=True, lat_active=True, angle=self.loop.measured() + 40., long_active=True)
    self.assertFalse(self.loop.CI.CC.lat_active_sent)
    self.assertEqual({3}, {cluster_fields(d)['lfa'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)
    # with no low-speed floor, the same crawl with an agreeing request steers after the start check: green
    stream = self.run_frames(30, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True)
    self.assertTrue(self.loop.CI.CC.lat_active_sent)
    self.assertEqual(2, cluster_fields(stream[-1][1])['lfa'])
    self.assertEqual([], self.loop.refused)

  def test_camera_lfa_green_without_openpilot_steering(self):
    # the camera's LFA claims to steer (its request mirrored back to it): gray, not green, while openpilot does not steer
    self.loop.cluster_values = CAMERA_CLUSTER | {"LFA_ICON": 2}
    stream = self.run_frames(20, enabled=True, long_active=True)
    self.assertEqual({1}, {cluster_fields(d)['lfa'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)

  def test_brake(self):
    # brake: the panda exits controls on this frame's CAN; the copy shows standby at once, never refused
    self.run_frames(20, enabled=True, long_active=True, set_speed_kph=50.)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    stream = self.run_frames(20, enabled=True, long_active=True, set_speed_kph=50.)
    self.assertFalse(self.loop.lib.get_controls_allowed())
    self.assertEqual({1}, {cluster_fields(d)['setspeed'] for _, d in stream if _ == 'copy'})
    self.assertEqual([], self.loop.refused)

  def test_main_off(self):
    # the driver switches MAIN off: the camera's own color and set speed
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.cluster_values = CAMERA_CLUSTER | {"SETSPEED": 0, "SETSPEED_HUD": 0}
    self.run_frames(5)
    stream = self.run_frames(20, set_speed_kph=40.)
    self.assertTrue(all(cluster_fields(d)['setspeed'] == 0 and cluster_fields(d)['speed'] == 30 for _, d in stream))
    self.assertEqual([], self.loop.refused)

  def test_imperial_unset_keeps_the_camera_speed(self):
    # DISTANCE_UNIT 1 (mph), MAIN on, no set speed yet: the 255 km/h sentinel is unset, not 158 mph; the camera's 30 stays
    self.loop.bench.values['CRUISE_BUTTONS_ALT']['DISTANCE_UNIT'] = 1
    stream = self.run_frames(20)
    self.assertFalse(self.loop.CI.CS.is_metric)
    self.assertTrue(stream)
    self.assertEqual({30}, {cluster_fields(d)['speed'] for _, d in stream})
    self.assertEqual({1}, {cluster_fields(d)['setspeed'] for _, d in stream})  # gray as the camera's: no copy needed
    stream = self.run_frames(20, set_speed_kph=40 * CV.MPH_TO_KPH)  # a chosen 40 mph shows as 40
    self.assertEqual({40}, {cluster_fields(d)['speed'] for _, d in stream[1:]})
    self.assertEqual([], self.loop.refused)

  def test_main_off_while_steering_keeps_every_camera_frame(self):
    # the camera's MAIN goes off just before its next 0x161, which carries a new warning, and the panda sees it a frame before
    # openpilot does (CarState and carControl still engaged and steering): the copy of that blocked frame still shows engaged
    # and is accepted, so every camera frame reaches the cluster (as itself or its copy), the warning included
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    self.run_frames(10, **kw)
    while (self.loop.bench.counter + 1) % 5:  # the next step carries a camera 0x161
      self.loop.step(**kw)
    start_cam, start = len(self.loop.cam_cluster), len(self.loop.cluster)
    _, off, _ = self.loop.bench.pt.make_can_msg("SCC_CONTROL", CAM, {**self.loop.bench.cam_values['SCC_CONTROL'],
                                                                     'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.lib.safety_rx_hook(libsafety_py.make_CANPacket(SCC_CONTROL, CAM, bytes(off)))  # the panda only
    self.assertFalse(self.loop.lib.get_controls_allowed())
    self.loop.cluster_values = CAMERA_CLUSTER | {"ALERTS_2": 3, "SOUNDS_1": 1}
    self.loop.step(**kw)
    self.assertEqual('copy', self.loop.cluster[-1][0])  # the blocked frame's copy, engaged: accepted
    self.assertEqual((3, 2), (cluster_fields(self.loop.cluster[-1][1])['setspeed'], cluster_fields(self.loop.cluster[-1][1])['lfa']))
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.run_frames(30, set_speed_kph=40.)
    sent = self.loop.cam_cluster[start_cam:]
    got = self.loop.cluster[start:]
    self.assertEqual([], self.loop.refused)
    self.assertEqual({d[2] for d in sent}, {d[2] for _, d in got})
    self.assertTrue(all(cluster_fields(d)['lfa'] != 2 for _, d in got[1:]))
    self.assert_truthful(got)

  def test_lfa_green_needs_engaged(self):
    # a frame whose CarState shows MAIN off while carControl still steers: no green (the panda would refuse it)
    self.loop.start_steering(set_speed_kph=40.)
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True, set_speed_kph=40.)
    self.run_frames(10, **kw)
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    stream = self.run_frames(20, **kw)
    self.assertTrue(stream)
    self.assertTrue(all(cluster_fields(d)['lfa'] != 2 for kind, d in stream if kind == 'copy'))
    self.assertEqual([], self.loop.refused)

  def test_controller_stall(self):
    # openpilot stops sending: the camera's next frame but one reaches the cluster, then every camera frame unchanged
    self.run_frames(20, enabled=True, long_active=True, set_speed_kph=25.)
    start = len(self.loop.cluster)
    for _ in range(50):
      self.loop.rx()
    stalled = self.loop.cluster[start:]
    self.assertEqual(9, len(stalled))                             # 10 camera frames, the first still covered by the last copy
    self.assertTrue(all(kind == 'camera' for kind, _ in stalled))
    self.assertEqual(self.loop.cam_cluster[-9:], [d for _, d in stalled])

  def test_no_camera_frame(self):
    # no camera 0x161: no copy
    self.loop.cluster_values = None
    sends = []
    for _ in range(20):
      sends += self.loop.step(enabled=True, long_active=True, set_speed_kph=25.)
    self.assertNotIn(CCNC, {a for a, *_ in sends})


class TestIoniq9DisplayOnlyCounters(unittest.TestCase):
  """A bad rolling counter on the display-only camera frames (0x161, 0x1E0) never makes CarState CAN-invalid."""

  def test_repeated_counter(self):
    for name in ("CCNC_0x161", "LFAHDA_CLUSTER"):
      loop = Loop(alpha_long=True)
      for _ in range(50):
        loop.step()
      self.assertTrue(loop.cs.canValid, name)
      for _ in range(6):  # six checksum-valid frames, counter 1 each: the first sets the counter, five then fail it
        _, dat, _ = loop.bench.pt.make_can_msg(name, CAM, {**(CAMERA_CLUSTER if name == "CCNC_0x161" else {}), "COUNTER": 1})
        loop.bench.t += DT
        cs = loop.CI.update([(loop.bench.t, loop.bench.frames() + [CanData(CCNC if name == "CCNC_0x161" else LFAHDA_CLUSTER,
                                                                           bytes(dat), CAM)])])
        self.assertTrue(cs.canValid, name)
      self.assertEqual(1, loop.CI.can_parsers[Bus.cam].message_states[CCNC if name == "CCNC_0x161" else LFAHDA_CLUSTER].dat[2])


class TestIoniq9ClusterCopyStockLong(unittest.TestCase):
  """stock longitudinal: the camera's SCC display is real and stays; the copy adds the LFA icon while openpilot steers and
  hides the camera's hands-off prompt then (never its SCC prompts)"""

  def setUp(self):
    self.loop = Loop(alpha_long=False)
    self.loop.cluster_values = CAMERA_CLUSTER | {"LFA_ICON": 0}  # the camera's LFA idle while openpilot steers (12-17 logs)
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()

  QUIET = CAMERA_CLUSTER | {"LFA_ICON": 0, "ALERTS_2": 0, "ALERTS_5": 0, "SOUNDS_2": 0}

  def steer_engaged(self, ticks=20):
    self.loop.cluster_values = dict(self.QUIET)
    self.loop.engage()
    self.loop.start_steering()
    for _ in range(ticks):
      self.loop.step(enabled=True, lat_active=True, angle=self.loop.measured(), set_speed_kph=40.)
    self.assertEqual(('copy', 2), (self.loop.cluster[-1][0], cluster_fields(self.loop.cluster[-1][1])['lfa']))

  def run_with_warning(self, ticks, on_frame, warning, **kw):
    """ticks with **kw; the camera frames from here carry warning only on the on_frame-th (0-based). Returns the camera frames
    sent and the cluster deliveries over those ticks."""
    cam_start, start = len(self.loop.cam_cluster), len(self.loop.cluster)
    for _ in range(ticks):
      quiet = self.loop.cluster_values | {k: 0 for k in warning}
      self.loop.cluster_values = quiet | (warning if len(self.loop.cam_cluster) - cam_start == on_frame else {})
      self.loop.step(set_speed_kph=40., **kw)
    return self.loop.cam_cluster[cam_start:], self.loop.cluster[start:]

  def assert_every_frame_delivered(self, cams, delivered):
    # invariant B: every camera frame reaches the cluster with all its bits, as the camera's own frame or an identical copy
    # (the last version the cluster gets for a counter is the one it keeps)
    last = {d[2]: d for _, d in delivered}
    for cam in cams:
      self.assertEqual(cam, last.get(cam[2]), cam[2])

  def test_first_hands_off_frame_hidden_while_engaged(self):
    # invariant A (review r3): engaged, not steering (stopped, or a crawl), quiet camera frames, then the hands-off text and
    # its chime: no frame with them reaches the cluster, the first one included (the copies of the quiet frames, unchanged,
    # keep the camera's next frame from the cluster)
    for speed in (0., 10.):
      with self.subTest(speed=speed):
        self.setUp()
        self.loop.cluster_values = dict(self.QUIET)
        self.loop.engage()
        self.loop.set_speed(speed)
        for _ in range(10):
          self.loop.step(enabled=True, set_speed_kph=40.)
        cams, delivered = self.run_with_warning(30, 2, {"ALERTS_2": 1, "SOUNDS_4": 2, "FCA_ICON": 0, "BCA_RIGHT": 0}, enabled=True)
        self.assertTrue(self.loop.lib.get_controls_allowed())
        self.assertFalse(self.loop.CI.CC.lat_active_sent)
        self.assertEqual((1, 2), (cluster_prompts(cams[2])['alerts_2'], cluster_prompts(cams[2])['sounds_4']))
        self.assertEqual(len(cams), len(delivered))
        self.assertTrue(all(kind == 'copy' for kind, _ in delivered))
        self.assertTrue(all(cluster_prompts(d)['alerts_2'] == 0 and cluster_prompts(d)['sounds_4'] == 0 for _, d in delivered))
        self.assertEqual([], self.loop.refused)

  def test_cruise_cancel_keeps_every_camera_frame(self):
    # invariant B: the stock cruise goes off (no brake): the copy of the frame the last copy blocked, then the camera's own
    # frames; a one-frame warning on the first or second frame after reaches the cluster
    for on_frame in (0, 1, 2):
      with self.subTest(on_frame=on_frame):
        self.setUp()
        self.steer_engaged()
        self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
        cams, delivered = self.run_with_warning(20, on_frame, {"ALERTS_1": 11}, enabled=True, lat_active=True,
                                                angle=self.loop.measured())
        self.assertFalse(self.loop.lib.get_controls_allowed())
        self.assert_every_frame_delivered(cams, delivered)
        self.assertEqual(['copy'], [kind for kind, _ in delivered[:1]])
        self.assertTrue(all(kind == 'camera' for kind, _ in delivered[1:]))
        self.assertEqual([], self.loop.refused)

  def test_brake_keeps_every_camera_frame(self):
    # invariant B with the stock cruise still reporting on a moment after the brake (ACCMode 1, then 4): the panda exits on
    # the brake, openpilot still sends copies while the cruise reads on; the panda accepts the blocked frame's (its grace)
    # and refuses the rest, whose frames it forwarded: nothing lost
    self.steer_engaged()
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    cams, delivered = self.run_with_warning(15, 1, {"ALERTS_1": 11})
    self.assertFalse(self.loop.lib.get_controls_allowed())
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 4
    more_cams, more = self.run_with_warning(15, 0, {"ALERTS_1": 11})
    self.assert_every_frame_delivered(cams + more_cams, delivered + more)
    self.assertTrue(all(kind == 'camera' for kind, _ in more[1:]))

  def test_controller_stall_loses_one_frame(self):
    # residual, pinned: the stock cruise on and the panda allowing controls but openpilot not engaged (the cancel window),
    # copies flow unchanged; if openpilot misses one camera period, the frame its last copy blocked is lost (a one-frame
    # warning on it never reaches the cluster) and the next camera frame is forwarded unchanged, then copies resume
    self.steer_engaged()
    for _ in range(10):
      self.loop.step(cancel=True, set_speed_kph=40.)
    self.assertTrue(self.loop.lib.get_controls_allowed())
    self.assertEqual('copy', self.loop.cluster[-1][0])
    cam_start, start = len(self.loop.cam_cluster), len(self.loop.cluster)
    while len(self.loop.cam_cluster) == cam_start:  # openpilot stalls: the car's frames only
      self.loop.cluster_values["ALERTS_1"] = 11
      self.loop.rx()
    self.loop.cluster_values["ALERTS_1"] = 0
    lost = self.loop.cam_cluster[-1]
    for _ in range(4):
      self.loop.rx()
    cams, delivered = self.run_with_warning(20, -1, {})
    self.assertEqual(11, cluster_prompts(lost)['alerts_1'])
    self.assertNotIn(lost[2], {d[2] for _, d in self.loop.cluster[start:]})  # lost
    self.assertEqual('camera', delivered[0][0])                                # the next one forwarded
    self.assert_every_frame_delivered(cams, delivered)

  def test_not_engaged_no_copy(self):
    # not engaged: no copy is sent (one would keep the camera's next frame from the cluster), every camera frame reaches it
    for _ in range(50):
      self.loop.step()
    self.assertTrue(self.loop.cluster)
    self.assertEqual(self.loop.cam_cluster[-len(self.loop.cluster):], [d for _, d in self.loop.cluster])
    self.assertTrue(all(kind == 'camera' for kind, _ in self.loop.cluster))
    self.assertEqual([], self.loop.refused)

  def test_software_disengage_keeps_every_camera_frame(self):
    # openpilot disengages (cancel) while the stock cruise is still on (ACCMode 1, no brake): the panda still allows controls
    # for those ticks. A one-frame warning on the second camera frame after must reach the cluster: the copy after the last
    # changed one is the camera's frame unchanged and blocks nothing, so no camera frame waits for a copy that never comes
    self.loop.cluster_values = CAMERA_CLUSTER | {"LFA_ICON": 0, "ALERTS_2": 0, "ALERTS_5": 0, "SOUNDS_2": 0}
    self.loop.engage()
    self.loop.start_steering()
    for _ in range(20):
      self.loop.step(enabled=True, lat_active=True, angle=self.loop.measured(), set_speed_kph=40.)
    self.assertEqual(('copy', 2), (self.loop.cluster[-1][0], cluster_fields(self.loop.cluster[-1][1])['lfa']))
    cam_start, start = len(self.loop.cam_cluster), len(self.loop.cluster)
    for _ in range(10):
      new = len(self.loop.cam_cluster) - cam_start
      self.loop.cluster_values["ALERTS_1"] = 11 if new == 1 else 0  # only on the second camera frame from here
      self.loop.step(cancel=True, set_speed_kph=40.)
      self.assertTrue(self.loop.lib.get_controls_allowed())  # the stock cruise is still on
    self.assertEqual(2, len(self.loop.cam_cluster) - cam_start)
    delivered = {d[2]: d for _, d in self.loop.cluster[start:]}
    for cam in self.loop.cam_cluster[cam_start:]:
      self.assertIn(cam[2], delivered)
      self.assertEqual(cam, delivered[cam[2]])  # the camera's frame, its warning in it
    self.assertEqual(11, cluster_prompts(self.loop.cam_cluster[-1])['alerts_1'])
    self.assertEqual([], self.loop.refused)

  def test_cruise_cancel_shows_the_hands_off_prompt(self):
    # the stock cruise is cancelled without a brake: on the frame whose CAN first shows it off, CarControl (a loop old) is still
    # enabled; the copy of that frame keeps the camera's hands-off text (the panda's grace would accept it hidden), the one copy
    # after controls end is the camera's frame unchanged, then no copy
    self.loop.cluster_values = CAMERA_CLUSTER | {"LFA_ICON": 0, "ALERTS_5": 0}
    self.loop.engage()
    self.loop.start_steering()
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), set_speed_kph=40.)
    for _ in range(20):
      self.loop.step(**kw)
    self.assertEqual(0, cluster_prompts(self.loop.cluster[-1][1])['alerts_2'])
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    start = len(self.loop.cluster)
    for _ in range(5):  # one camera period: the frame that reaches openpilot with the cruise off
      self.loop.step(**kw)
    for _ in range(40):
      self.loop.step(set_speed_kph=40.)
    stream = self.loop.cluster[start:]
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    self.assertTrue(all(d == by_counter[d[2]] for _, d in stream))
    self.assertTrue(all(cluster_prompts(d)['alerts_2'] == 1 for _, d in stream))
    self.assertEqual(['copy'], [kind for kind, _ in stream[:1]])
    self.assertTrue(all(kind == 'camera' for kind, _ in stream[1:]))
    self.assertEqual([], self.loop.refused)

  def test_steering(self):
    self.loop.engage()
    self.loop.start_steering()
    start = len(self.loop.cluster)
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=self.loop.measured(), set_speed_kph=40.)
    stream = self.loop.cluster[start:]
    self.assertEqual([], self.loop.refused)
    self.assertTrue(all(kind == 'copy' for kind, _ in stream))
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    for _, d in stream:
      cam = by_counter[d[2]]
      self.assertEqual(cluster_fields(cam) | {'lfa': 2}, cluster_fields(d))  # set speed and colors the camera's
      self.assertEqual(cluster_rest(cam), cluster_rest(d))
      self.assertEqual(cluster_prompts(cam) | {'alerts_2': 0}, cluster_prompts(d))  # ALERTS_5 5 stays: the SCC is real
    # engaged, not steering: no green, the hands-off text still hidden
    start = len(self.loop.cluster)
    for _ in range(30):
      self.loop.step(enabled=True, set_speed_kph=40.)
    stream = self.loop.cluster[start + 1:]
    self.assertFalse(self.loop.CI.CC.lat_active_sent)
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    for _, d in stream:
      cam = by_counter[d[2]]
      self.assertEqual(cluster_fields(cam), cluster_fields(d))
      self.assertEqual(cluster_rest(cam), cluster_rest(d))
      self.assertEqual(cluster_prompts(cam) | {'alerts_2': 0}, cluster_prompts(d))
    # brake: the stock cruise and controls end, the camera's own frame again
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    start = len(self.loop.cluster)
    for _ in range(30):
      self.loop.step(enabled=False, set_speed_kph=40.)
    by_counter = {d[2]: d for d in self.loop.cam_cluster}
    self.assertTrue(all(d == by_counter[d[2]] for _, d in self.loop.cluster[start + 1:]))
    self.assertEqual([], self.loop.refused)


def lfahda_fields(dat: bytes) -> dict:
  """LFAHDA_CLUSTER: HDA_CntrlModSta (bits 30-31), HDA_LFA_SymSta (bits 47-48)"""
  return {'mode': dat[3] >> 6, 'lfa': ((dat[5] >> 7) & 1) | ((dat[6] & 1) << 1)}


def lfahda_rest(dat: bytes) -> bytes:
  keep = bytearray(b'\xff' * 16)
  keep[0] = keep[1] = keep[2] = 0
  keep[3], keep[5], keep[6] = 0x3F, 0x7F, 0xFE
  return bytes(d & k for d, k in zip(dat, keep, strict=True))


class TestIoniq9LfahdaCopy(unittest.TestCase):
  """openpilot long (alpha): LFAHDA_CLUSTER is the camera's own frame with only the HDA mode and LFA symbol openpilot's."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    # the camera's 0x1E0: options applied (HDA_OptUsmSta / LFA_OptUsmSta 2, bits 24-29) and a hands-off pop-up (bits 32-34)
    self.cam = bytearray(16)
    self.cam[3] = 0b010_010 | (1 << 6)  # HDA_OptUsmSta 2, LFA_OptUsmSta 2, HDA_CntrlModSta 1
    self.cam[4] = 5                     # HDA_InfoPUDis 5
    self.cam[7] = 0xA5                  # bits the DBC does not name
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()

  def camera_frame(self, on=True):
    # the bench sends the camera's raw frame every 10 ms (counter advancing, checksum redone)
    if not on:
      self.loop.bench.cam_values.pop('LFAHDA_CLUSTER', None)
      return
    self.loop.bench.cam_values['LFAHDA_CLUSTER'] = {}
    self.loop.bench.raw_cam = bytes(self.cam)

  def sent(self, n, **kw):
    out = []
    for _ in range(n):
      out += [s for s in self.loop.step(**kw) if s[0] == LFAHDA_CLUSTER]
    self.assertTrue(all(allowed for *_, allowed in out))
    return out

  def test_copy_engaged_and_steering(self):
    self.camera_frame()
    self.loop.start_steering()
    out = self.sent(50, enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True)
    self.assertEqual(10, len(out))
    hidden = bytearray(self.cam)
    hidden[4] = 0  # the camera's hands-off pop-up (HDA_InfoPUDis 5), hidden while openpilot steers
    for _, bus, dat, _ in out:
      self.assertEqual(E, bus)
      self.assertEqual({'mode': 2, 'lfa': 2}, lfahda_fields(dat))
      self.assertEqual(lfahda_rest(bytes(hidden)), lfahda_rest(dat))
      self.assertEqual(hkg_can_fd_checksum(LFAHDA_CLUSTER, None, bytearray(dat)), int.from_bytes(dat[0:2], 'little'))
    counters = [dat[2] for _, _, dat, _ in out]
    self.assertEqual([(counters[0] + i) % 256 for i in range(len(counters))], counters)

  def test_copy_not_steering(self):
    # engaged below the steering floor: HDA mode on, LFA symbol off; disengaged: both off, the camera's pop-up stays
    self.camera_frame()
    self.loop.set_speed(5 * KPH)
    out = self.sent(20, enabled=True, lat_active=True, long_active=True)
    self.assertEqual({(2, 0)}, {tuple(lfahda_fields(d).values()) for _, _, d, _ in out})
    out = self.sent(20)
    self.assertEqual({(0, 0)}, {tuple(lfahda_fields(d).values()) for _, _, d, _ in out})
    self.assertTrue(all(d[4] == 5 for _, _, d, _ in out))

  def test_zero_frame_without_the_camera(self):
    # no camera 0x1E0, or none for LFAHDA_FRESH_FRAMES: the zero frame as before, one counter sequence across the switch
    self.cam[4] = 3  # a pop-up the copy keeps while engaged (auto disengaged), not the hands-off one
    out = self.sent(20, enabled=True, long_active=True)
    self.assertTrue(all(lfahda_rest(d) == bytes(16) for _, _, d, _ in out))
    self.camera_frame()
    out += self.sent(20, enabled=True, long_active=True)
    self.assertEqual(lfahda_rest(bytes(self.cam)), lfahda_rest(out[-1][2]))
    self.camera_frame(on=False)
    stale = self.sent(30, enabled=True, long_active=True)
    self.assertEqual(lfahda_rest(bytes(self.cam)), lfahda_rest(stale[0][2]))  # still fresh
    self.assertEqual(bytes(16), lfahda_rest(stale[-1][2]))                  # stale: the zero frame
    counters = [d[2] for _, _, d, _ in out + stale]
    self.assertEqual([(counters[0] + i) % 256 for i in range(len(counters))], counters)

  def test_hands_off_popup_and_sound(self):
    # steering: the hands-off pop-up (5, 6) and the warning sound beside it go; a DM alert keeps them; another pop-up (3,
    # auto disengaged) keeps its sound
    self.loop.start_steering()
    kw = dict(enabled=True, lat_active=True, angle=self.loop.measured(), long_active=True)
    for popup, sound, dm, expect in ((5, 1, False, (0, 0)), (6, 1, False, (0, 0)), (0, 1, False, (0, 0)), (3, 1, False, (3, 1)),
                                     (6, 1, True, (6, 1)), (5, 0, False, (0, 0))):
      self.cam[4] = popup
      self.cam[6] = (self.cam[6] & 0xF9) | (sound << 1)  # HDA_LFA_WrnSnd: bits 49-50
      self.camera_frame()
      out = self.sent(10, visual_alert=VisualAlert.steerRequired if dm else None, **kw)
      dat = out[-1][2]
      self.assertEqual(expect, (dat[4] & 0x7, (dat[6] >> 1) & 0x3), (popup, sound, dm))
    self.loop.CI.CC.driver_watched = False  # openpilot's driver monitoring does not run: the camera's stay
    self.cam[4], self.cam[6] = 5, (self.cam[6] & 0xF9) | (1 << 1)
    self.camera_frame()
    dat = self.sent(10, **kw)[-1][2]
    self.assertEqual((5, 1), (dat[4] & 0x7, (dat[6] >> 1) & 0x3))
    self.loop.CI.CC.driver_watched = True
    # a secondary pop-up (HDA_InfoPUDis1, bits 51-53) beside the hands-off one: only the hands-off pop-up goes, the secondary
    # pop-up and the warning sound stay
    for popup1 in (1, 3, 7):
      self.cam[4] = 5
      self.cam[6] = (self.cam[6] & 0xC1) | (1 << 1) | (popup1 << 3)
      self.camera_frame()
      dat = self.sent(10, **kw)[-1][2]
      self.assertEqual((0, popup1, 1), (dat[4] & 0x7, (dat[6] >> 3) & 0x7, (dat[6] >> 1) & 0x3), popup1)
    self.cam[6] &= 0xC7
    # engaged but not steering: hidden as well; disengaged: the camera's pop-up and sound
    self.cam[4] = 5
    self.cam[6] = (self.cam[6] & 0xF9) | (1 << 1)
    self.camera_frame()
    dat = self.sent(10, enabled=True, long_active=True)[-1][2]
    self.assertFalse(self.loop.CI.CC.lat_active_sent)
    self.assertEqual((0, 0), (dat[4] & 0x7, (dat[6] >> 1) & 0x3))
    dat = self.sent(10)[-1][2]
    self.assertEqual((5, 1), (dat[4] & 0x7, (dat[6] >> 1) & 0x3))


class TestIoniq9LfahdaStockLong(unittest.TestCase):
  def test_zero_frame(self):
    # stock longitudinal: the zero frame, whatever the camera sends
    loop = Loop(alpha_long=False)
    loop.bench.cam_values['LFAHDA_CLUSTER'] = {}
    loop.bench.raw_cam = bytes(range(16))
    out = []
    for _ in range(20):
      out += [s for s in loop.step() if s[0] == LFAHDA_CLUSTER]
    self.assertTrue(out and all(lfahda_rest(d) == bytes(16) for _, _, d, _ in out))


class TestIoniq9LongitudinalCameraMain(unittest.TestCase):
  def test_set_needs_the_camera_main(self):
    # the camera boots with MAIN off: SET engages nothing (panda) and cruise is not available (openpilot's no-entry) until the
    # driver's MAIN press turns the camera's MAIN on
    loop = Loop(alpha_long=True)
    loop.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 0
    loop.set_speed(10.)
    for _ in range(10):
      loop.step()
    assert not loop.cs.cruiseState.available
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      loop.step()
    assert not loop.lib.get_controls_allowed()
    loop.bench.cam_values['SCC_CONTROL']['MainMode_ACC'] = 1
    loop.step()
    assert loop.cs.cruiseState.available
    loop.engage()


def only(sends, addr):
  found = [s for s in sends if s[0] == addr]
  assert len(found) == 1, (hex(addr), found)
  return found[0]


class TestIoniq9AngleSteering(unittest.TestCase):
  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):  # the panda's speed filter fills (6 frames) before anything steers
      self.loop.step()

  def test_not_steering(self):
    # LFA_ALT every frame at level 1, the measured angle and no gain; LFA requests nothing
    for _ in range(5):
      sends = self.loop.step(angle=30.)
      addr, bus, dat, allowed = only(sends, LFA_ALT)
      f = lfa_alt_fields(dat)
      assert (bus, len(dat), allowed) == (E, 24, True)
      assert (f['lvl2'], f['lvl1'], f['gain'], f['esa'], f['boost']) == (1, 0, 0, 0, 0)
      assert f['angle'] == 125  # MDPS_EstStrAnglVal 12.5 deg, not the 30 deg asked for
      _, bus, dat, allowed = only(sends, LFA)
      assert (bus, allowed, (dat[6] >> 4) & 3, dat[12]) == (E, True, 0, 0)
    assert self.loop.actuators.steeringAngleDeg == 12.5

  def test_counter_and_checksum(self):
    frames = [only(self.loop.step(), addr)[2] for _ in range(300) for addr in (LFA_ALT,)]
    counters = [lfa_alt_fields(d)['counter'] for d in frames]
    assert all((b - a) % 256 == 1 for a, b in zip(counters, counters[1:], strict=False))
    assert {lfa_alt_fields(d)['checksum'] == hkg_can_fd_checksum(LFA_ALT, None, bytearray(d)) for d in frames} == {True}

  def test_steers_inside_the_panda_limits(self):
    loop = self.loop
    loop.engage()
    VM = VehicleModel(get_safety_CP())
    for v in (0., 0.5, 1., 3., 4.5, 8., 15., 25., 35., 0.):
      loop.set_speed(v)
      # vEgo settles, openpilot asking for the measured angle so that it steers again past the start window (a stop ends
      # the start: at standstill it never steers, whatever openpilot asks for)
      for _ in range(50 + CarControllerParams.START_AGREE_FRAMES + CarControllerParams.START_WINDOW_FRAMES):
        sends = loop.step(enabled=True, lat_active=True, angle=loop.measured())
        assert all(allowed for *_, allowed in sends), v
      for target in (90., -400., 0.):
        for _ in range(150):
          sends = loop.step(enabled=True, lat_active=True, angle=target)
          for addr, _bus, dat, allowed in sends:
            assert allowed, (v, target, hex(addr), lfa_alt_fields(dat) if addr == LFA_ALT else dat.hex())
          f = lfa_alt_fields(only(sends, LFA_ALT)[2])
          assert loop.cs.standstill == (v == 0.), v
          assert (f['lvl2'], f['gain'] > 0) == ((1, False) if v == 0. else (2, True)), (v, f)  # no floor: every moving speed
          v_lim = max(v, 1.)
          assert abs(f['angle']) <= math.ceil(min(get_max_angle_vm(v_lim, VM, CarControllerParams(loop.CP)), 175.) * 10)
    assert loop.lib.get_controls_allowed()

  def test_reaches_the_target(self):
    self.loop.engage()
    self.loop.start_steering()
    for _ in range(300):
      sends = self.loop.step(enabled=True, lat_active=True, angle=-20.)
    assert lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == -200
    assert self.loop.actuators.steeringAngleDeg == -20.

  def test_lateral_accel_limit_at_the_wheel_speed(self):
    # the limit is taken at vEgoRaw (the wheel speed mean, as the panda): held at the limit, not below it
    loop = self.loop
    loop.set_speed(25.)
    loop.engage()
    loop.start_steering()
    for _ in range(400):
      sends = loop.step(enabled=True, lat_active=True, angle=90.)
    limit = get_max_angle_vm(25., VehicleModel(get_safety_CP()), CarControllerParams(loop.CP))
    assert abs(lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] - limit * 10) <= 1, limit

  def test_eps_angle_limit(self):
    for v in (1., 3., 4.5):  # at a crawl the lateral accel limit allows far more than 175 deg
      loop = Loop()
      loop.set_speed(v)
      for _ in range(10):
        loop.step()
      loop.engage()
      loop.start_steering()
      for _ in range(600):
        sends = loop.step(enabled=True, lat_active=True, angle=-400.)
        assert only(sends, LFA_ALT)[3], v
      assert lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == -1750, v  # 175 deg: the panda's max_angle

  def test_low_speed_rate_cap(self):
    # below ~10 m/s the lateral jerk limit allows more than the EPS should see. The rate falls with the wheel speed below
    # 15 km/h, 0.8 deg a frame at 0 to 1.1 at 15 km/h (CarrotPilot's and the fork's low-speed ramp), 1.1 above
    VM = VehicleModel(get_safety_CP())
    for v, rate in ((0.5, 0.836), (1., 0.872), (3., 1.016), (15 * KPH, 1.1), (5., 1.1), (8., 1.1)):
      loop = Loop()
      loop.set_speed(v)
      for _ in range(10):
        loop.step()
      loop.engage()
      loop.start_steering()
      assert get_max_angle_delta_vm(max(v, 1.), VM, CarControllerParams(loop.CP)) > 1.5 * rate, v
      assert abs(float(np.interp(v, CarControllerParams.ANGLE_RATE_BP, CarControllerParams.ANGLE_RATE_V)) - rate) < 1e-3, v
      first = lfa_alt_fields(only(loop.step(enabled=True, lat_active=True, angle=loop.measured()), LFA_ALT)[2])['angle']
      angles = [first] + [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True, angle=150.), LFA_ALT)[2])['angle']
                          for _ in range(50)]
      deltas = [b - a for a, b in zip(angles, angles[1:], strict=False)]
      assert max(deltas) == math.ceil(rate * 10 - 1e-6) and min(deltas) >= math.floor(rate * 10), (v, deltas)
      assert abs((angles[-1] - angles[0]) / 50 - rate * 10) < 0.25, (v, angles)  # the mean rate, not only its rounding

  def test_rate_on_this_frames_wheel_speed(self):
    # the rate follows vEgoRaw (the wheel speeds, as the panda), not the filtered vEgo: steering at 15 km/h, the wheels drop
    # to 2.5 m/s in one frame (a step vEgo's filter follows slowly): from that frame 0.98 deg a frame, not 1.1
    loop = self.loop
    loop.set_speed(15 * KPH)
    for _ in range(50):
      loop.step()
    loop.engage()
    loop.start_steering()
    loop.set_speed(2.5)
    angles = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True, angle=150.), LFA_ALT)[2])['angle'] for _ in range(5)]
    # vEgo is still above 2.9 m/s (1.05 deg a frame or more on it) on the 5th frame
    assert loop.cs.vEgo > 2.9 and loop.cs.vEgoRaw == 2.5, (loop.cs.vEgo, loop.cs.vEgoRaw)
    deltas = [b - a for a, b in zip(angles, angles[1:], strict=False)]
    assert max(deltas) == 10 and min(deltas) >= 9 and angles[-1] - angles[0] <= 40, deltas

  def test_gain(self):
    loop = self.loop
    loop.engage()
    loop.start_steering(window=False)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(70)]
    assert gains[0] == CarControllerParams.ANGLE_GAIN_MIN == 25
    assert all(0 < b - a <= 5 for a, b in zip(gains, gains[1:], strict=False) if a < 250)
    assert gains[-1] == 250 == CarControllerParams.ANGLE_GAIN_MAX  # the panda's ceiling
    # the driver steers: gives way fast, as the fork drove (20 raw a frame on steeringPressed, which the MDPS took
    # without fault), down to the minimum and never to 0 while steering. steeringPressed itself lags the torque by
    # its 5-frame debounce, so the drop starts on the 6th frame.
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(30)]
    assert gains[-1] == 25 and min(gains) == 25, gains
    assert all(0 <= a - b <= 20 for a, b in zip(gains, gains[1:], strict=False)), gains  # never up, never a jump
    first_drop = next(i for i, g in enumerate(gains) if g < 250)
    assert first_drop <= 6 and gains.index(25) - first_drop <= 11, gains  # 250 -> 25 in 12 frames (0.12 s)
    # the driver lets go: climbs back at the engagement rate (ANGLE_GAIN_STEP_UP, 4 counts: 0.57 s to full)
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 0
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(70)]
    assert all(0 <= b - a <= 5 for a, b in zip(gains, gains[1:], strict=False)), gains
    steps = (CarControllerParams.ANGLE_GAIN_MAX - CarControllerParams.ANGLE_GAIN_MIN) / CarControllerParams.ANGLE_GAIN_STEP_UP
    assert sum(25 < g < 250 for g in gains) >= math.floor(steps) - 1 and gains[-1] == 250, gains  # about 56 frames
    # not steering: 0 at once
    assert lfa_alt_fields(only(loop.step(enabled=True), LFA_ALT)[2])['gain'] == 0

  def test_gain_gives_way_mid_climb(self):
    # the driver steers while the gain is still climbing (just engaged): it turns down at once, never climbs on
    loop = self.loop
    loop.engage()
    loop.start_steering(window=False)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(20)]
    assert 25 < gains[-1] < 250, gains
    loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    for _ in range(5):  # steeringPressed debounce: still climbing
      loop.step(enabled=True, lat_active=True)
    gains = [lfa_alt_fields(only(loop.step(enabled=True, lat_active=True), LFA_ALT)[2])['gain'] for _ in range(10)]
    assert all(b < a or b == 25 for a, b in zip(gains, gains[1:], strict=False)) and gains[-1] == 25, gains

  def test_gain_step_whatever_the_climb(self):
    # review r1 B1: the step limit holds on the wire, in raw counts, wherever in the climb the driver takes over. With a
    # float gain, a press after 7 or 9 climbing frames sent 75 -> 54 (21 counts) through the packer's rounding.
    for climbing in range(1, 70):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      loop.engage()
      loop.start_steering(window=False)
      sends = [loop.step(enabled=True, lat_active=True) for _ in range(climbing)]
      loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
      sends += [loop.step(enabled=True, lat_active=True) for _ in range(20)]
      frames = [only(s, LFA_ALT) for s in sends]
      assert all(f[3] for f in frames), climbing  # the panda takes every frame
      gains = [lfa_alt_fields(f[2])['gain'] for f in frames]
      steps = [b - a for a, b in zip(gains, gains[1:], strict=False)]
      assert all(-CarControllerParams.ANGLE_GAIN_STEP_DOWN <= d <= CarControllerParams.ANGLE_GAIN_STEP_UP for d in steps), \
        (climbing, gains)
      assert CarControllerParams.ANGLE_GAIN_STEP_DOWN == 20 and gains[-1] == 25, (climbing, gains)  # the fork's 20 counts

  def test_gain_counts_reach_the_wire(self):
    # the controller's whole counts are the counts on the wire: the packer's scaling never rounds one to its neighbour
    packer = CANPacker('hyundai_canfd_generated')
    for raw in range(251):
      dat = packer.make_can_msg('LFA_ALT', 0, {'ADAS_ACIAnglTqRedcGainVal': raw * CarControllerParams.ANGLE_GAIN_SCALE})[1]
      assert lfa_alt_fields(dat)['gain'] == raw

  def test_lfa_state(self):
    self.loop.engage()
    self.loop.start_steering(window=False)
    dat = only(self.loop.step(enabled=True, lat_active=True), LFA)[2]
    assert (dat[3], dat[4], dat[5], dat[6] & 0x3F, dat[9] & 3, dat[11], dat[12]) == (24, 128, 0, 0, 2, 4, 0)
    dat = only(self.loop.step(enabled=True), LFA)[2]
    assert (dat[3], dat[4]) == (0, 64)


class TestIoniq9SteersOnlyWhenAllowed(unittest.TestCase):
  """openpilot's CarControl lags the CAN by a loop: on the frame the panda exits, the controller must already stop."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering(window=False)
    for _ in range(20):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=2)

  def assert_frame(self, sends, lvl2):
    addr, bus, dat, allowed = only(sends, LFA_ALT)
    assert allowed and lfa_alt_fields(dat)['lvl2'] == lvl2, (allowed, lfa_alt_fields(dat))

  def test_brake(self):
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    for _ in range(5):  # openpilot still asks to steer
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    assert not self.loop.lib.get_controls_allowed()

  def test_stock_cruise_off(self):
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    for _ in range(5):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    assert not self.loop.lib.get_controls_allowed()

  def test_standstill(self):
    # the wheels stop while controlsd (a loop late, from vEgo) still asks to steer: level 1 and gain 0 on that frame, every
    # frame allowed; the panda keeps controls (a stop is not an exit), and moving again is a new start
    self.loop.set_speed(0.)
    f = lfa_alt_fields(only(self.loop.step(enabled=True, lat_active=True, angle=15.), LFA_ALT)[2])
    assert self.loop.cs.standstill and (f['lvl2'], f['gain']) == (1, 0), f
    for _ in range(50):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    assert self.loop.lib.get_controls_allowed()
    self.loop.set_speed(1.)
    for _ in range(CarControllerParams.START_AGREE_FRAMES - 1):
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=self.loop.measured()), lvl2=1)
    self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=self.loop.measured()), lvl2=2)

  def test_lateral_needs_openpilot_engaged(self):
    # latActive without enabled (the fork's AlwaysLateral) does not steer, even while the panda would allow it
    for _ in range(5):
      self.assert_frame(self.loop.step(enabled=False, lat_active=True, angle=15.), lvl2=1)
    assert self.loop.lib.get_controls_allowed()
    for _ in range(CarControllerParams.START_AGREE_FRAMES - 1):  # engaged again: a new start, held by the start check
      self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=1)
    self.assert_frame(self.loop.step(enabled=True, lat_active=True, angle=15.), lvl2=2)

  def test_restart_with_cruise_on(self):
    # openpilot restarts while the stock cruise is on and stays disengaged (no rising edge): nothing steers, all accepted
    loop = Loop()
    loop.set_speed(10.)
    loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    for _ in range(50):
      self.assertTrue(only(loop.step(), LFA_ALT)[3])
    assert not loop.lib.get_controls_allowed()


class TestIoniq9Longitudinal(unittest.TestCase):
  """openpilot long (alpha): SCC_CONTROL (0x1A0) inside [-3.5, 2.0], exactly 0 when the panda does not allow accel."""

  def setUp(self):
    self.loop = Loop(alpha_long=True)
    assert self.loop.CP.openpilotLongitudinalControl
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()  # SET released: the panda's long mode enters controls on the button

  def drive(self, n, accel, **kw):
    """n frames engaged asking for accel; every frame accepted. Returns the last SCC_CONTROL (aReqValue, aReqRaw)."""
    last = None
    for _ in range(n):
      args = dict(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=accel) | kw
      sends = self.loop.step(**args)
      for addr, bus, dat, allowed in sends:
        assert allowed, (hex(addr), bus, dat.hex())
      scc = [s for s in sends if s[0] == SCC_CONTROL]
      if scc:
        last = scc_accel(scc[0][2])
    return last

  def test_messages(self):
    sends = self.loop.step(enabled=True, long_active=True) + self.loop.step(enabled=True, long_active=True)
    assert {(a, b) for a, b, _, _ in sends} == {(LFA_ALT, E), (LFA, E), (LFAHDA_CLUSTER, E), (SCC_CONTROL, E), (MDPS, CAM)}
    assert all(allowed for *_, allowed in sends)

  def test_camera_main_off_exits(self):
    # the driver switches MAIN off while engaged: the panda exits on the camera's frame and cruise is no longer available
    # (openpilot disengages on it); our next SCC_CONTROL, disengaged, is accepted
    self.drive(20, 0.5)
    self.loop.bench.cam_values['SCC_CONTROL'].update({'MainMode_ACC': 0, 'ACCMode': 0})
    self.loop.step(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=0.5)
    assert not self.loop.lib.get_controls_allowed()
    assert not self.loop.cs.cruiseState.available
    sends = self.loop.step() + self.loop.step()  # SCC_CONTROL goes out every second frame
    assert only(sends, SCC_CONTROL)[3]
    assert scc_accel(only(sends, SCC_CONTROL)[2]) == (0, 0)

  def test_camera_fca_not_replaced(self):
    # no "AEB off" ADRV_0x160: the panda forwards the camera's own frame (its FCA / AEB), engaged or not
    sends = []
    for enabled in (False, True, False):
      for _ in range(50):
        sends += self.loop.step(enabled=enabled, long_active=enabled)
    assert {a for a, *_ in sends} >= {SCC_CONTROL, LFA_ALT}
    assert ADRV_0x160 not in {a for a, *_ in sends}

  def test_accel_limits(self):
    assert self.drive(100, 1.0) == (100, 100)
    assert self.drive(100, 5.0) == (200, 200)    # ACCEL_MAX
    assert self.drive(300, -10.0) == (-350, -350)  # ACCEL_MIN

  def test_disengaged(self):
    self.drive(100, 1.5)
    assert self.drive(2, 1.5, enabled=False, long_active=False) == (0, 0)

  def test_gas_on_this_frame(self):
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    # openpilot has not seen the pedal yet (no override): the frame is 0 anyway, and the panda keeps controls
    assert self.drive(4, 1.5) == (0, 0)
    assert self.loop.lib.get_controls_allowed() and self.loop.lib.get_gas_pressed_prev()

  def scc_frames(self, n, accel, **kw):
    """n frames engaged asking for accel; the SCC_CONTROL (aReqValue, aReqRaw) of each SCC tick, all accepted."""
    out = []
    for _ in range(n):
      args = dict(enabled=True, long_active=True, lat_active=True, angle=12.5, accel=accel) | kw
      for addr, bus, dat, allowed in self.loop.step(**args):
        assert allowed, (hex(addr), bus, dat.hex())
        if addr == SCC_CONTROL:
          out.append(scc_accel(dat))
    return out

  def assert_ramps_from_zero(self, frames, target):
    values = [v for v, _ in frames]
    assert values[0] == 10, frames  # ACC_JERK / 50 = 0.1 m/s^2 above the 0 just sent
    assert all(0 <= b - a <= 10 for a, b in zip(values, values[1:], strict=False)), values
    assert values[-1] == target and all(r == target for _, r in frames), frames  # aReqRaw is the request itself

  def test_gas_release_ramps(self):
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    # openpilot keeps asking for 1.5 under the pedal override: every frame is 0
    assert set(self.scc_frames(100, 1.5, long_active=False, override=True)) == {(0, 0)}
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 0
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def test_pedal_before_carcontrol_ramps(self):
    # a short press openpilot never sees (no override in CarControl): the pedal frames are 0, the release climbs from 0
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    assert set(self.scc_frames(10, 1.5)) == {(0, 0)}
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 0
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def assert_brakes_at_once(self, frames):
    # stock: the first SCC tick moves at most 0.1 from the previous request, the next one is the request itself
    assert frames[1:] == [(-350, -350)] * (len(frames) - 1), frames

  def test_braking_follows_the_request(self):
    assert self.drive(100, 2.0) == (200, 200)
    frames = self.scc_frames(20, -3.5)
    assert frames[0] == (190, -350), frames
    self.assert_brakes_at_once(frames)

  def test_stock_tracking_after_the_climb(self):
    # once the climb has reached the request, a higher request is followed as stock does: 0.1 on the first tick, then
    # the request itself (not another climb)
    assert self.drive(100, 0.5) == (50, 50)
    frames = self.scc_frames(6, 2.0)
    assert [v for v, _ in frames] == [60, 200, 200], frames

  def test_braking_during_the_climb(self):
    self.drive(100, 1.5)
    self.scc_frames(10, 1.5, enabled=False, long_active=False, lat_active=False)
    assert [v for v, _ in self.scc_frames(6, 1.5)] == [10, 20, 30]  # climbing back after the re-engage
    self.assert_brakes_at_once(self.scc_frames(20, -3.5))

  def test_reengage_ramps(self):
    self.drive(100, 1.5)
    assert set(self.scc_frames(10, 1.5, enabled=False, long_active=False, lat_active=False)) == {(0, 0)}
    self.assert_ramps_from_zero(self.scc_frames(40, 1.5), 150)

  def test_brake_on_this_frame(self):
    self.drive(100, -1.0)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    assert self.drive(4, -1.0) == (0, 0)
    assert not self.loop.lib.get_controls_allowed()

  def test_steers_with_openpilot_long(self):
    # no stock cruise state to wait for: openpilot's own long is on
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    self.drive(CarControllerParams.START_AGREE_FRAMES - 1, 0.5)  # openpilot asks for the measured 12.5: held, then steers
    assert lfa_alt_fields(only(self.loop.step(enabled=True, long_active=True, lat_active=True, angle=12.5), LFA_ALT)[2])['lvl2'] == 2

  def test_refused_accel_while_gas(self):
    # the harness sees a controller that ignores the pedal: the panda refuses its nonzero accel
    self.drive(100, 1.5)
    self.loop.bench.values['ACCELERATOR']['ACCELERATOR_PEDAL'] = 1
    self.loop.rx()
    self.loop.rx()
    _, dat, _ = self.loop.bench.pt.make_can_msg("SCC_CONTROL", E, {"ACCMode": 1, "aReqRaw": 1.5, "aReqValue": 1.5})
    assert not self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(SCC_CONTROL, E, dat))


class TestIoniq9Buttons(unittest.TestCase):
  """CANCEL and RES on CRUISE_BUTTONS (0x1CF) to the camera bus: the panda passes CANCEL only while the stock cruise is
  on and RES only while it allows controls."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(30):  # past the controller's 0.25 s between presses
      self.loop.step()

  def press(self, **kw):
    """Hold a request until the controller sends; returns [(button, bus, allowed)] of that frame."""
    for _ in range(20):
      buttons = [(dat[2] & 0x7, bus, allowed) for addr, bus, dat, allowed in self.loop.step(**kw) if addr == CRUISE_BUTTONS]
      if buttons:
        return buttons
    raise AssertionError('no CRUISE_BUTTONS sent')

  def test_cancel_while_cruise_engaged(self):
    self.loop.engage()
    assert set(self.press(enabled=True, cancel=True)) == {(Buttons.CANCEL, 2, True)}

  def test_cancel_at_startup_with_cruise_on(self):
    # openpilot restarted with the stock cruise on: controlsd cancels it, the panda lets the cancel through
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert not self.loop.lib.get_controls_allowed()
    assert set(self.press(cancel=True)) == {(Buttons.CANCEL, 2, True)}

  def test_cancel_refused_without_cruise(self):
    assert set(self.press(cancel=True)) == {(Buttons.CANCEL, 2, False)}

  def test_resume_while_engaged(self):
    self.loop.engage()
    assert set(self.press(enabled=True, resume=True)) == {(Buttons.RES_ACCEL, 2, True)}

  def test_resume_refused_without_controls(self):
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert set(self.press(resume=True)) == {(Buttons.RES_ACCEL, 2, False)}

  def test_no_buttons_with_openpilot_long(self):
    loop = Loop(alpha_long=True)
    loop.set_speed(10.)
    for _ in range(40):
      assert not [s for s in loop.step(cancel=True) if s[0] == CRUISE_BUTTONS]


class TestIoniq9Init(unittest.TestCase):
  def test_no_ecu_disable(self):
    # camera-SCC harness: the panda blocks the camera's SCC_CONTROL, nothing is switched off by diagnostics
    from unittest import mock
    from opendbc.car.hyundai.interface import CarInterface
    for alpha_long in (False, True):
      CP = Bench(alpha_long=alpha_long).CP
      can_send = mock.Mock()
      CarInterface.init(CP, mock.Mock(return_value=[]), can_send)
      CarInterface.deinit(CP, mock.Mock(return_value=[]), can_send)
      can_send.assert_not_called()


class TestIoniq9LowSpeed(unittest.TestCase):
  """No speed floor (2026-12-19, the user: "12km 미만 조향 꺼짐. 이것도 그냥 없애야 될 거 같아. 당근 파일럿에서 이런 거 없었어."): the
  Ioniq 9 steers down to controlsd's 0.3 m/s and stops at standstill, as stock v1.0 and CarrotPilot. latActive here is what
  controlsd sends: from the previous loop's vEgo above 0.3 m/s and not standstill."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(20 * KPH)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()  # past the start check, so the tests below ask for what they test
    self.prev = (self.loop.cs.vEgo, self.loop.cs.standstill)

  def frame(self, kph, angle=None):
    """One frame at kph (wheel speeds), openpilot asking for angle (None: the measured angle): (LFA_ALT fields, vEgo,
    standstill), every frame allowed"""
    self.loop.set_speed(kph * KPH)
    v, standstill = self.prev
    request = self.loop.measured() if angle is None else angle
    sends = self.loop.step(enabled=True, lat_active=v > 0.3 and not standstill, angle=request)
    assert all(allowed for *_, allowed in sends), (kph, sends)
    self.prev = (self.loop.cs.vEgo, self.loop.cs.standstill)
    return lfa_alt_fields(only(sends, LFA_ALT)[2]), self.loop.cs.vEgo, self.loop.cs.standstill

  def drive(self, kph, frames, angle=None, accel=2.8):
    """To kph at accel m/s^2, then frames there"""
    now = self.loop.bench.values['WHEEL_SPEEDS']['WHL_SpdFLVal']
    n = max(1, math.ceil(abs(kph - now) / (accel * 3.6 * DT_CTRL)))
    return [self.frame(v, angle) for v in [now + (kph - now) * i / n for i in range(1, n + 1)] + [kph] * frames]

  def test_car_params(self):
    # the Ioniq 9 only: no minSteerSpeed; every other Hyundai keeps upstream's
    assert self.loop.CP.minSteerSpeed == 0.
    for platform in CAR:
      if platform == CAR.HYUNDAI_IONIQ_9:
        continue
      CP = CarInterface.get_params(platform, gen_empty_fingerprint(), [], alpha_long=False, is_release=False, docs=False)
      expected = 32 * CV.MPH_TO_MS if CP.flags & HyundaiFlags.MIN_STEER_32_MPH else \
                 60 * CV.KPH_TO_MS if platform == CAR.HYUNDAI_GENESIS else 0.
      assert abs(CP.minSteerSpeed - expected) < 1e-6, platform

  def test_steers_at_a_crawl(self):
    # 20 km/h down to 1.5: level 2 throughout, the command reaching openpilot's request; no low-speed alert
    for kph, angle in ((12, -30.), (8, 40.), (5, -60.), (3, 20.), (1.5, -45.)):
      frames = self.drive(kph, 200, angle=angle, accel=1.)
      assert {f['lvl2'] for f, _, _ in frames} == {2}, kph
      assert frames[-1][0]['angle'] == round(angle * 10) and frames[-1][0]['gain'] == CarControllerParams.ANGLE_GAIN_MAX, kph
      assert not self.loop.cs.lowSpeedAlert and not self.loop.CI.CS.out.lowSpeedAlert

  def test_stop_and_pull_away(self):
    # slowing to a stop at 1 m/s^2 while steering: level 2 into the crawl, then level 1 with gain 0 from the frame the wheels
    # stop (or controlsd's cut at 0.3 m/s, whichever first), never back while stopped. Pulling away is a start: held 0.2 s
    # with the request at the wheel, then gain 25 and the usual climb
    self.drive(10, 100, angle=-20.)
    frames = self.drive(0, 100, angle=-20., accel=1.)
    steering = [f for f, _, _ in frames if f['lvl2'] == 2]
    assert [f for f, _, _ in frames[:len(steering)]] == steering, 'contiguous, then level 1 for good'
    assert all((f['lvl2'], f['gain']) == (1, 0) for f, _, standstill in frames if standstill)
    assert all((f['lvl2'], f['gain']) == (1, 0) for f, _, _ in frames[len(steering):])
    assert frames[len(steering) - 1][1] < 1.5 * KPH, frames[len(steering) - 1]  # steered down to a crawl
    # the stop's step: from the gain it steered with to 0 in one frame, as every exit (stop option (a))
    assert steering[-1]['gain'] == CarControllerParams.ANGLE_GAIN_MAX
    out = self.drive(5, 100, angle=None, accel=1.)
    lvl2 = [f['lvl2'] for f, _, _ in out]
    first = lvl2.index(2)
    moving = next(i for i, (_, v, standstill) in enumerate(out) if not standstill and v > 0.3)
    # controlsd's latActive from that frame's vEgo reaches the controller on the next
    assert first - (moving + 1) == CarControllerParams.START_AGREE_FRAMES - 1 and set(lvl2[first:]) == {2}, (moving, first)
    assert out[first][0]['gain'] == CarControllerParams.ANGLE_GAIN_MIN

  def test_no_chatter_at_a_crawl(self):
    # stop-and-go at a crawl: 0.3 s stopped, 0.3 s at 1.5 km/h, ten times; then the speed flickering around controlsd's
    # 0.3 m/s. A stop ends the start, so each pull-away is held 0.2 s first: level 2 at most once per moving phase, each run
    # from gain 25, never level 2 on a stopped frame, and no frame refused
    self.drive(1.5, 100)
    frames = []
    for _ in range(10):
      frames += [self.frame(0.) for _ in range(30)] + [self.frame(1.5) for _ in range(30)]
    lvl2 = [f['lvl2'] for f, _, _ in frames]
    rises = [i for i in range(1, len(lvl2)) if lvl2[i] == 2 and lvl2[i - 1] == 1]
    assert len(rises) <= 10, rises
    assert all(frames[i][0]['gain'] == CarControllerParams.ANGLE_GAIN_MIN for i in rises)
    assert all(set(lvl2[i - CarControllerParams.START_AGREE_FRAMES + 1:i]) == {1} for i in rises)
    assert all(f['lvl2'] == 1 for f, _, standstill in frames if standstill)
    gains = [f['gain'] for f, _, _ in frames]
    assert all(b - a <= CarControllerParams.ANGLE_GAIN_STEP_UP or a == 0 for a, b in zip(gains, gains[1:], strict=False))
    frames = [self.frame(kph) for kph in [0.25 / KPH, 0.4 / KPH] * 5 * 60]  # alternating each frame, around 0.3 m/s
    lvl2 = [f['lvl2'] for f, _, _ in frames]
    assert sum(1 for i in range(1, len(lvl2)) if lvl2[i] != lvl2[i - 1]) <= 2, lvl2

  def test_camera_across_stops(self):
    # through steering, a stop, a crawl and steering again, the camera reads only copies with its own request (1): the
    # real MDPS (ACTIVE while openpilot steers) never reaches it, and no copy is missed
    start = len(self.loop.camera)
    n = 0
    for kph, frames in ((20, 100), (5, 100), (0, 100), (3, 100), (16, 100)):
      n += len(self.drive(kph, frames, angle=-30.))
    seen = self.loop.camera[start:]
    assert len(seen) == n and {kind for kind, _ in seen} == {'copy'} and {mdps_lv2(d) for _, d in seen} == {1}
    assert all((b[2] - a[2]) % 256 == 1 for (_, a), (_, b) in zip(seen, seen[1:], strict=False))


class TestIoniq9TrackingHold(unittest.TestCase):
  """A wheel held against the command is handed back (CarControllerParams.TRACK_HOLD_*): the command sent on the previous
  frame more than 30 deg from the measured angle for 0.2 s in a row begins a new start (held, its clock from 0)."""

  # the brief's picks (2026-12-19), written out rather than read from CarControllerParams, so a changed constant fails here
  ERROR, FRAMES, EXIT, AGREE, HOLD_MAX = 30., 20, 15., 20, 300

  def setUp(self, kph=20):
    self.loop = Loop()
    self.loop.set_speed(kph * KPH)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.start_steering()
    for _ in range(100):  # the command at 20 deg with the wheel following, past the start window
      self.frame(20.)
    self.loop.follow_angle = False  # from here the wheel stays where the test puts it (the driver holds it)

  def wheel(self, deg):
    self.loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = deg

  def frame(self, request, kph=None, **kw):
    if kph is not None:
      self.loop.set_speed(kph * KPH)
    sends = self.loop.step(**(dict(enabled=True, lat_active=True, angle=request) | kw))
    assert all(allowed for *_, allowed in sends), sends
    return lfa_alt_fields(only(sends, LFA_ALT)[2])

  def held(self, f):
    return (f['lvl2'], f['gain']) == (1, 0) and f['angle'] == round(self.loop.measured() * 10)

  def test_no_hold_while_the_wheel_follows(self):
    # hands off, the MDPS following the command: steps to 90, -400 and back, and a 100 deg sine, at crawl to road speeds
    for kph in (2, 5, 12, 30, 60):
      self.setUp(kph)
      self.loop.follow_angle = True
      requests = [90.] * 300 + [-400.] * 600 + [0.] * 300 + [100. * math.sin(2 * math.pi * 0.5 * k * DT_CTRL) for k in range(400)]
      assert {self.frame(r)['lvl2'] for r in requests} == {2}, kph

  def test_threshold_and_frames(self):
    # the command steady at 20 deg; the wheel held 29.9 or exactly 30 deg off for 1 s: never (more than 30); 30.5 off for
    # 19 frames: never; for 20: the 20th frame begins the hand-back (gain 250 -> 230)
    for wheel, frames, holds in ((-9.9, 100, False), (-10., 100, False), (-10.5, self.FRAMES - 1, False),
                                 (-10.5, self.FRAMES, True), (49.9, 100, False), (50.5, self.FRAMES, True)):
      self.setUp()
      self.wheel(wheel)
      out = [self.frame(20.) for _ in range(frames)]
      self.wheel(20.)
      out += [self.frame(20.) for _ in range(5)]
      gains = [f['gain'] for f in out]
      if holds:
        assert gains[:frames - 1] == [250] * (frames - 1) and gains[frames - 1] == 230, (wheel, gains)
      else:
        assert set(gains) == {250} and {f['lvl2'] for f in out} == {2}, (wheel, gains)

  def test_sent_angle_decides(self):
    # the wheel held at 0, the request steady past 30 deg: 30.025 goes out as 30.0 (never beyond the threshold), so no
    # hand-back in 60 frames; 30.2 goes out as 30.2: handed back
    for request, holds in ((30.025, False), (30.2, True)):
      self.setUp()
      self.wheel(0.)
      out = [self.frame(request) for _ in range(60)]
      assert (min(f['lvl2'] for f in out) == 1) == holds, (request, [f['lvl2'] for f in out])
      if not holds:
        assert {f['lvl2'] for f in out} == {2} and {f['gain'] for f in out} == {250} and out[-1]['angle'] == 300

  def test_sent_angle_halves_round_up(self):
    # the packer rounds half counts toward +inf (not ties-to-even): 31.25 goes out as 31.3, 30.1 from the wheel at 1.2:
    # handed back after FRAMES frames. (Python round() sent 31.2, exactly 30.0 away: never.)
    self.setUp()
    self.wheel(1.2)
    out = [self.frame(31.25) for _ in range(120)]
    assert out[-1]['angle'] == 313 or min(f['lvl2'] for f in out) == 1, [f['angle'] for f in out[-5:]]
    first = [f['lvl2'] for f in out].index(1)
    assert 313 in [f['angle'] for f in out[:first]] and out[first - 1]['gain'] < 250, (first, [f['angle'] for f in out])
    # negative tie: -31.25 sent as -31.2 (toward +inf), the wheel at -1.2: 30.0 away, never handed back
    self.setUp()
    self.wheel(-1.2)
    out = [self.frame(-31.25) for _ in range(120)]
    assert {f['lvl2'] for f in out} == {2} and out[-1]['angle'] == -312, [f['angle'] for f in out[-5:]]
    # and the wheel at +1.2 for the same request: -31.2 is 32.4 away: handed back
    self.setUp()
    self.wheel(1.2)
    out = [self.frame(-31.25) for _ in range(120)]
    assert min(f['lvl2'] for f in out) == 1

  def test_packed_angle_matches_the_packer(self):
    # property: the controller's quantiser equals a pack / unpack round trip through the CAN packer, over a sweep of
    # whole and half counts, negatives included, and off-grid values
    packer = CANPacker('hyundai_canfd_generated')
    rng = np.random.default_rng(0)
    values = [k / 20 for k in range(-3000, 3000)] + list(rng.uniform(-119.9, 119.9, 5000))
    for v in values:
      dat = packer.make_can_msg('LFA_ALT', 1, {'ADAS_StrAnglReqVal': v})[1]
      wire = lfa_alt_fields(dat)['angle']
      assert round(packed_angle(v) * 10) == wire, (v, wire, packed_angle(v))

  def test_frames_in_a_row(self):
    # 19 frames 40 deg off, one back at the command, 19 off again, over and over: never 20 in a row, never handed back
    out = []
    for _ in range(10):
      for wheel in [-20.] * (self.FRAMES - 1) + [20.]:
        self.wheel(wheel)
        out.append(self.frame(20.))
    assert {f['lvl2'] for f in out} == {2} and {f['gain'] for f in out} == {250}

  def test_driver_override(self):
    # the driver turns the wheel 60 deg away and holds it there (pressed): the gain gives way to 25 as before, and once the
    # command has been 30 deg from the wheel for 0.2 s it is handed back at once (level 1, gain 0) instead of pulling it
    # back when the driver lets go. It steers again once openpilot's request follows the wheel (within 15 deg for 0.2 s)
    self.loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400
    self.wheel(80.)
    out = [self.frame(20.) for _ in range(60)]
    gains = [f['gain'] for f in out]
    first_held = [f['lvl2'] for f in out].index(1)
    assert gains[first_held - 1] == CarControllerParams.ANGLE_GAIN_MIN and first_held == self.FRAMES - 1, gains
    assert all(self.held(f) for f in out[first_held:])
    self.loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 0
    out = [self.frame(20.) for _ in range(100)]
    assert all(self.held(f) for f in out), 'the driver let go: no snap back while the request stays 60 deg off'
    out = [self.frame(75.) for _ in range(self.AGREE)]
    assert [f['lvl2'] for f in out] == [1] * (self.AGREE - 1) + [2] and out[-1]['gain'] == CarControllerParams.ANGLE_GAIN_MIN

  def test_hand_back_and_agree_again(self):
    # the wheel held at 0 while openpilot asks for 60: the command moves toward 60 at the usual rate until it has been more
    # than 30 deg from the wheel for 0.2 s, then goes back to the wheel with the gain down 20 a frame to 25, then level 1 at
    # the measured angle while the request stays off. Once the request is within 15 deg of the wheel for 0.2 s it steers
    # again from gain 25 with a start window (a jump of 31 deg in it holds it again)
    self.wheel(0.)
    out = [self.frame(60.) for _ in range(200)]
    angles = [f['angle'] for f in out]
    beyond = next(i for i, a in enumerate(angles) if a > 300)
    drop = next(i for i, f in enumerate(out) if f['gain'] < 250)
    assert drop == beyond + self.FRAMES, (beyond, drop)  # counted from the frame after the command passed 30 deg
    assert max(angles) <= 300 + (self.FRAMES + 1) * 11, max(angles)
    release = [f for f in out[drop:] if f['lvl2'] == 2]
    assert out[drop:drop + len(release)] == release and [f['gain'] for f in release][-1] == 25 and len(release) <= 12
    assert all(b['angle'] <= a['angle'] for a, b in zip(release, release[1:], strict=False))  # toward the wheel
    assert all(self.held(f) for f in out[drop + len(release):]), 'held while the request stays 60 deg off'
    out = [self.frame(10.) for _ in range(self.AGREE + 5)]
    lvl2 = [f['lvl2'] for f in out]
    assert lvl2.index(2) == self.AGREE - 1 and out[self.AGREE - 1]['gain'] == CarControllerParams.ANGLE_GAIN_MIN, lvl2
    out = [self.frame(10.) for _ in range(20)] + [self.frame(31.5) for _ in range(30)]
    assert out[-1]['lvl2'] == 1, 'the start window holds it again'

  def test_fresh_clock(self):
    # 10 s into steering (past any start's clock), the wheel held: the hold lasts while the request disagrees, up to the
    # new start's 3 s; not one frame and then the creep
    for _ in range(1000):
      self.frame(20.)
    self.wheel(0.)
    out = [self.frame(60.) for _ in range(500)]
    lvl2 = [f['lvl2'] for f in out]
    first_held = lvl2.index(1)
    back = lvl2.index(2, first_held)
    drop = next(i for i, f in enumerate(out) if f['gain'] < 250)
    assert back - drop == self.HOLD_MAX - 1, (drop, first_held, back)  # the new start's deadline, counted from the trip
    angles = [f['angle'] for f in out[back:back + 50]]
    assert angles[0] == 1 and all(b - a == 1 for a, b in zip(angles, angles[1:], strict=False)), angles  # 0.1 deg a frame

  def test_creep_against_a_held_wheel(self):
    # the request 60 deg off for 10 s with the wheel held at 0: after the first hand-back the creep (0.1 deg a frame from the
    # 3 s deadline) is handed back again once it is 30 deg from the wheel, so the command never pulls on to the request
    self.wheel(0.)
    out = [self.frame(60.) for _ in range(1000)]
    lvl2 = [f['lvl2'] for f in out]
    first_held = lvl2.index(1)
    later = [(f['angle'], f['gain']) for f in out[first_held:] if f['lvl2'] == 2]
    assert later and max(a for a, _ in later) <= 300 + self.FRAMES + 1, max(a for a, _ in later)  # 30 deg + 0.2 s of creep
    holds = [i for i in range(1, len(out)) if out[i]['gain'] < out[i - 1]['gain'] and out[i - 1]['gain'] == 250]
    assert len(holds) >= 2 and holds[1] - holds[0] > self.HOLD_MAX + 300, holds  # 3 s held, then ~3 s of creep to 30 deg
    assert max(abs(f['angle']) for f in out) <= 300 + (self.FRAMES + 1) * 11  # the first excursion, at the usual rate

  def test_torque_reversal(self):
    # the driver's torque flipping +-400 every 3 frames while holding the wheel 50 deg from the command: the gain stays within
    # its steps and bounds, and the hold still trips after 0.2 s (it does not read steeringPressed)
    self.wheel(-30.)
    out = []
    for k in range(60):
      self.loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = 400 if (k // 3) % 2 else -400
      out.append(self.frame(20.))
    gains = [250] + [f['gain'] for f in out]
    assert all(-20 <= b - a <= 4 for a, b in zip(gains, gains[1:], strict=False) if b), gains
    assert all(f['gain'] == 0 or 25 <= f['gain'] <= 250 for f in out)
    assert out[self.FRAMES - 1]['gain'] < gains[self.FRAMES - 1] or out[self.FRAMES - 1]['gain'] == 25
    assert all(self.held(f) for f in out[self.FRAMES + 12:]), [f['lvl2'] for f in out]

  def test_stale_model(self):
    # openpilot's request frozen (a stale model) at 45 while the driver holds the wheel at 0: handed back as above. Hands off,
    # the same frozen request is steered to and held there
    self.wheel(0.)
    out = [self.frame(45.) for _ in range(150)]
    assert out[-1]['lvl2'] == 1 and max(f['angle'] for f in out) <= 300 + (self.FRAMES + 1) * 11
    self.setUp()
    self.loop.follow_angle = True
    out = [self.frame(45.) for _ in range(150)]
    assert {f['lvl2'] for f in out} == {2} and out[-1]['angle'] == 450

  def test_brake_mid_hold(self):
    # the brake during the hand-back: level 1 and gain 0 on that frame (the panda exits on it), nothing carried over
    self.wheel(-15.)
    out = [self.frame(20.) for _ in range(self.FRAMES + 2)]
    assert 25 < out[-1]['gain'] < 250
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    f = self.frame(20.)
    assert (f['lvl2'], f['gain']) == (1, 0)
    assert not self.loop.lib.get_controls_allowed()

  def test_no_count_while_held(self):
    # held by the start check (request 60 deg off, the wheel at 0, the command at the wheel): nothing to count, and the
    # start's own 3 s deadline is not restarted by the tracking hold
    self.setUp()
    self.frame(20., enabled=False)
    self.wheel(0.)
    out = [self.frame(60.) for _ in range(self.HOLD_MAX)]
    assert [f['lvl2'] for f in out].index(2) == self.HOLD_MAX - 1


def load_route(name):
  with open(os.path.join(os.path.dirname(__file__), 'data', name)) as f:
    return json.load(f)['rows']


def replay_route(rows, held):
  """A logged window through the controller and the panda, engaged before its first row. Each row: the wheel speed, the
  request (carControl.actuators.steeringAngleDeg), latActive and the brake as logged; with held, the wheel and the driver's
  torque as logged (the driver held it), else the MDPS follows the command and nobody touches the wheel (hands off).
  Returns [(row, LFA_ALT fields, measured angle the controller saw)], every frame allowed."""
  loop = Loop()
  loop.set_speed(rows[0][0] * KPH)
  loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = rows[0][2]
  for _ in range(10):
    loop.step()
  loop.engage()
  loop.follow_angle = not held
  out = []
  for row in rows:
    kph, request, wheel, torque, lat, brake = row[:6]
    loop.set_speed(kph * KPH)
    if held:
      loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = wheel
      loop.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = torque
    loop.bench.values['TCS']['DriverBraking'] = brake
    sends = loop.step(enabled=bool(lat), lat_active=bool(lat), angle=request)
    assert all(allowed for *_, allowed in sends), (row, sends)
    out.append((row, lfa_alt_fields(only(sends, LFA_ALT)[2]), loop.cs.steeringAngleDeg))
  return out


class TestIoniq9RouteReplays(unittest.TestCase):
  """Logged windows at 100 Hz (tests/data) through the controller and the panda's hooks."""

  def test_route07_driver_holds_the_wheel(self):
    # route 07 (2026-12-17, garage): 7 s into steering, at 12 -> 2 km/h, the request ran to -85 deg while the driver held the
    # wheel near -5..-10. The port without a guard sent -72 (logged). Now: steering below 12 km/h until the command is 30 deg
    # from the wheel for 0.2 s, then handed back (level 1 within 12 frames) and steered again only after the request agrees
    rows = load_route('ioniq9_route07_20261217.json')
    out = replay_route(rows, held=True)
    assert max(abs(r[6]) for r in rows) > 72  # the logged command
    lvl2 = [f['lvl2'] for _, f, _ in out]
    assert any(f['lvl2'] == 2 and row[0] < 12 for row, f, _ in out), 'steers below the old floor'
    prev = [0.] + [f['angle'] / 10 for _, f, _ in out]
    over = next(i for i, (_, _, m) in enumerate(out) if lvl2[i - 1] == 2 and abs(prev[i] - m) > 30)
    held = lvl2.index(1, over)
    assert held - over <= 20 + 12, (over, held)  # 0.2 s, then at most 12 ramp frames
    assert max(abs(f['angle']) for _, f, _ in out) <= 500, max(abs(f['angle']) for _, f, _ in out)
    assert all(abs(f['angle'] / 10 - m) < 0.11 for _, f, m in out[held:] if f['lvl2'] == 1)  # at the measured angle
    for i in [i for i in range(held + 1, len(out)) if lvl2[i] == 2 and lvl2[i - 1] == 1]:
      assert all(abs(out[k][0][1] - out[k][2]) < 15 for k in range(i - 19, i + 1)), i  # agreed for 0.2 s first

  def test_route07_hands_off(self):
    # the same window with nobody on the wheel: no hold, the command follows the request at the crawl rate (0.8-1.0 deg a
    # frame at these speeds) and turns the wheel, as CarrotPilot and the fork would. This exposure is accepted (the user)
    rows = load_route('ioniq9_route07_20261217.json')
    out = replay_route(rows, held=False)
    lvl2 = [f['lvl2'] for _, f, _ in out]
    first = lvl2.index(2)
    assert set(lvl2[first:]) == {2}, 'no hold while the wheel follows'
    for (row, f, _), (_, g, _) in zip(out[first:], out[first + 1:], strict=False):
      rate = float(np.interp(row[0] * KPH, CarControllerParams.ANGLE_RATE_BP, CarControllerParams.ANGLE_RATE_V))
      assert abs(g['angle'] - f['angle']) <= math.ceil(rate * 10 + 0.5), (row, f['angle'], g['angle'])
    assert 700 < max(abs(f['angle']) for _, f, _ in out) < 800

  def test_route08_0636_co_steered_turn(self):
    # route 08 (2026-12-18 06:36): engaged at 12 km/h, then a 121 deg turn at 24 km/h the driver co-steered (the wheel 10-32
    # deg behind the command for 2.5 s, above 30 for 5 frames). The start agrees at 12.8 km/h (the request 16 deg off the
    # wheel before; the floor build steered from 15). No hold in the turn: level 2 from the start until the driver's brake
    rows = load_route('ioniq9_route08_0636_20261218.json')
    out = replay_route(rows, held=True)
    lvl2 = [f['lvl2'] for _, f, _ in out]
    brake = next(i for i, (row, _, _) in enumerate(out) if row[5])
    first = lvl2.index(2)
    assert out[first][0][0] < 13, 'steers from the start check, no floor'
    turn = next(i for i, (row, _, _) in enumerate(out) if row[1] > 30)
    assert first < turn and set(lvl2[turn:brake]) == {2}, lvl2[turn:brake]
    assert max(f['angle'] for _, f, _ in out[turn:brake]) > 1100
    assert set(lvl2[brake:]) == {1}


# route 08 (2026-12-17), openpilot's request (carControl.actuators.steeringAngleDeg) and the wheel speed from latActive on,
# 10 Hz: (km/h, request deg). 06:35:24.49, the wheel at +3.0: the port answered with -7.3 at gain 57 0.1 s later and drove
# the wheel to -9 against the driver.
ROUTE08_0635 = [
  (14.8, -6.2), (14.7, -78.4), (14.7, -72.8), (14.6, -74.9), (14.6, -70.7), (14.7, -68.5), (14.8, -62.8), (15.1, -64.2),
  (15.2, -61.5), (15.4, -61.0), (15.6, -56.7), (15.9, -55.9), (16.3, -50.0), (16.6, -49.9), (16.9, -48.1), (17.3, -46.6),
  (17.8, -43.4), (18.3, -41.6), (18.7, -41.0), (19.0, -38.9), (19.4, -39.0), (19.7, -38.4), (20.0, -38.3), (20.3, -35.5),
  (20.5, -33.4), (20.8, -31.8), (20.9, -30.9), (21.1, -31.3), (21.2, -29.9), (21.4, -27.3), (21.7, -23.1), (22.0, -21.7),
  (22.1, -21.8), (22.3, -21.1), (22.5, -17.1), (22.7, -14.0), (22.8, -11.6), (23.0, -11.5), (23.2, -8.8), (23.3, -6.8),
  (23.3, -2.7),
]
# 06:37:51.28, 20 Hz, the wheel held at +27.6: the port turned it to +70 in 0.45 s
ROUTE08_0637 = [
  (14.1, 57.2), (14.0, 105.8), (14.0, 100.5), (14.0, 105.0), (14.0, 92.9), (14.0, 91.4), (14.0, 90.0), (14.0, 82.9),
  (14.0, 77.1), (14.0, 74.3), (14.1, 71.9), (14.2, 74.0), (14.3, 69.2), (14.3, 64.0), (14.4, 57.4), (14.5, 54.7),
  (14.6, 50.8), (14.7, 47.8), (14.8, 46.6), (14.9, 43.8), (15.1, 42.6), (15.2, 41.3), (15.4, 37.0), (15.6, 33.0),
  (15.8, 29.2), (15.9, 26.3), (16.0, 23.3), (16.2, 19.3), (16.3, 21.4), (16.6, 19.9), (16.8, 21.4), (17.1, 20.1),
  (17.3, 19.9), (17.5, 17.8), (17.7, 15.2),
]


class TestIoniq9StartAgreement(unittest.TestCase):
  """Every start is held until openpilot's request agrees with the wheel (CarControllerParams.START_*).

  2026-12-17, route 08: at 06:35:24 openpilot engaged at 14.8 km/h asking for -78 deg with the wheel at +3, and at 06:37:51
  it asked for 100 with the wheel at +28 and turned it to +70 in 0.45 s. The port sent level 2 on the first frame of both."""

  # the PM's picks (2026-12-18), written out rather than read from CarControllerParams, so a changed constant fails here
  EXIT, ENTER, AGREE, WINDOW, HOLD_MAX = 15., 30., 20, 100, 300

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(20 * KPH)
    for _ in range(10):
      self.loop.step()
    self.loop.engage()
    self.loop.follow_angle = False  # the wheel stays where the test puts it (the driver holds it)
    self.wheel(0.)

  def wheel(self, deg):
    self.loop.bench.values['MDPS']['MDPS_EstStrAnglVal'] = deg

  def frame(self, request, kph=None, **kw):
    """One frame engaged, openpilot asking for request (deg): the LFA_ALT fields, every frame allowed"""
    if kph is not None:
      self.loop.set_speed(kph * KPH)
    args = dict(enabled=True, lat_active=True, angle=request) | kw
    sends = self.loop.step(**args)
    assert all(allowed for *_, allowed in sends), sends
    return lfa_alt_fields(only(sends, LFA_ALT)[2])

  def to_speed(self, kph, **kw):
    """Not engaged, to kph at 2.8 m/s^2 (vEgo's filter follows), then 50 frames there"""
    now = self.loop.bench.values['WHEEL_SPEEDS']['WHL_SpdFLVal']
    n = max(1, math.ceil(abs(kph - now) / (2.8 * 3.6 * DT_CTRL)))
    for v in [now + (kph - now) * i / n for i in range(1, n + 1)] + [kph] * 50:
      self.loop.set_speed(v * KPH)
      self.loop.step(**kw)

  def held(self, f, wheel):
    return (f['lvl2'], f['gain'], f['angle']) == (1, 0, round(wheel * 10))

  def replay(self, rows, frames_per_row, wheel, tail=0):
    """route 08 rows from latActive on, the wheel held where it was; then tail frames on the last request"""
    self.to_speed(rows[0][0])
    self.wheel(wheel)
    out = []
    for kph, request in rows + [rows[-1]] * tail:
      for _ in range(frames_per_row if len(out) < len(rows) * frames_per_row else 1):
        out.append((request, self.frame(request, kph)))
    return out

  def test_route08_0637(self):
    # the request runs to 105.8 with the wheel at +27.6: no level 2 frame, the command stays at the wheel, until the request
    # has been within 15 deg of it for 0.2 s; then it starts as an engagement does (gain 25, the usual rate)
    out = self.replay(ROUTE08_0637, 5, 27.6)
    first = next(i for i, (_, f) in enumerate(out) if f['lvl2'] == 2)
    assert all(self.held(f, 27.6) for _, f in out[:first]), out[:first]
    wheel = self.loop.cs.steeringAngleDeg  # +27.6 as the car port reads it
    agree = [abs(r - wheel) < self.EXIT for r, _ in out[:first + 1]]
    assert agree[-self.AGREE:] == [True] * self.AGREE and not agree[-self.AGREE - 1], (first, agree)
    assert max(abs(r - 27.6) for r, _ in out[:first]) > 78  # the excursion was held
    assert out[first][1]['gain'] == CarControllerParams.ANGLE_GAIN_MIN and abs(out[first][1]['angle'] - 276) <= 11
    assert {f['lvl2'] for _, f in out[first:]} == {2}  # then steers on, the request near the wheel

  def test_route08_0635(self):
    # the request at -78 with the wheel at +3.0 and coming back slowly: held for START_HOLD_MAX_FRAMES (3 s) with no level 2
    # frame, then it starts anyway, the command moving to the request by at most START_SLOW_RATE (0.1 deg) a frame
    out = self.replay(ROUTE08_0635, 10, 3.0, tail=100)
    first = next(i for i, (_, f) in enumerate(out) if f['lvl2'] == 2)
    assert first == self.HOLD_MAX - 1, first  # the 300th frame of the start
    assert all(self.held(f, 3.0) for _, f in out[:first]), out[:first]
    assert max(abs(r - 3.0) for r, _ in out[:first]) > 81 and abs(out[first][0] - 3.0) > self.EXIT
    angles = [30] + [f['angle'] for _, f in out[first:]]
    caught = next(i for i, (r, f) in enumerate(out[first:]) if abs(f['angle'] / 10 - r) < CarControllerParams.START_SLOW_CAUGHT)
    assert caught > 30 and all(abs(b - a) <= 1 for a, b in zip(angles[:caught + 1], angles[1:caught + 2], strict=False)), angles
    assert out[first + 49][1]['angle'] == 30 - 50  # 0.5 s in: 5 deg from where the wheel was
    assert {f['lvl2'] for _, f in out[first:]} == {2}

  def test_route08_openings(self):
    # route 08's engaged openings of the old low-speed gate, now plain starts (an engagement at 12.5 km/h): 10.2 deg
    # (06:36:04.75, a curve the driver led) and 13.0 (06:39:54.49) steer after 0.2 s; 28.7 (06:38:56.03) is held while it
    # stays that far
    for wheel, request, steers in ((0.2, -10.0, True), (0.9, 13.9, True), (1.1, 29.8, False)):
      self.setUp()
      self.to_speed(12.5)
      self.wheel(wheel)
      self.frame(request, enabled=False)
      lvl2 = [self.frame(request)['lvl2'] for _ in range(200)]
      if steers:
        assert lvl2.index(2) == self.AGREE - 1 and set(lvl2[self.AGREE - 1:]) == {2}, (wheel, lvl2)
      else:
        assert set(lvl2) == {1}, (wheel, lvl2)

  def test_agreement_thresholds(self):
    # held at 16 deg, steers at 14 after 0.2 s; a request flicking between 14 and 16 every 10 frames never steers (the 0.2 s
    # are in a row); none of these reach the 3 s cap
    for pattern, steers_at in (([16.] * 250, None), ([14.] * 250, self.AGREE - 1), (([14.] * 10 + [16.] * 10) * 12, None)):
      self.setUp()
      lvl2 = [self.frame(r)['lvl2'] for r in pattern]
      assert (lvl2.index(2) if 2 in lvl2 else None) == steers_at, (pattern[:20], lvl2)

  def start(self, request=0.):
    for _ in range(self.AGREE - 1):
      assert self.held(self.frame(request), 0.)
    f = self.frame(request)
    assert (f['lvl2'], f['gain']) == (2, CarControllerParams.ANGLE_GAIN_MIN), f

  def test_window_rehold(self):
    # in the first second of steering the request jumps 31 deg from the wheel: handed back as the low-speed gate does (the
    # command to the wheel at the usual rate, the gain down 20 a frame to 25, then level 1), held until it agrees again for
    # 0.2 s, then a new start (gain 25). A jump of 29 does not hold it.
    self.start()
    for _ in range(60):
      self.frame(0.)
    out = [self.frame(29.) for _ in range(5)]
    assert all(f['lvl2'] == 2 for f in out) and all(b['gain'] >= a['gain'] for a, b in zip(out, out[1:], strict=False)), out
    before = self.frame(0.)
    out = [self.frame(31.) for _ in range(30)]
    release = [f for f in out if f['lvl2'] == 2]
    assert out[:len(release)] == release and release and all(self.held(f, 0.) for f in out[len(release):]), out
    gains = [before['gain']] + [f['gain'] for f in release]
    assert gains[0] > 200 and all(0 < a - b <= 20 for a, b in zip(gains, gains[1:], strict=False)) and gains[-1] == 25, gains
    assert all(abs(f['angle']) <= abs(before['angle']) for f in release)  # toward the wheel, never toward the request
    out = [self.frame(0.) for _ in range(self.AGREE + 5)]
    assert [f['lvl2'] for f in out].index(2) == self.AGREE - 1 and out[self.AGREE - 1]['gain'] == 25

  def test_window_ends(self):
    # the 100th frame after the start is the window's last: 60 deg off there holds it; one frame later it is steered to. With
    # the wheel following (hands off) it reaches 60; with the wheel held at 0 the tracking hold hands it back once the
    # command has been 30 deg from it for 0.2 s (TestIoniq9TrackingHold), not the window
    for steady, holds, follow in ((self.WINDOW - 1, True, False), (self.WINDOW, False, True), (self.WINDOW, False, False)):
      self.setUp()
      self.start()
      for _ in range(steady):
        self.frame(0.)
      self.loop.follow_angle = follow
      out = [self.frame(60.) for _ in range(100)]
      if holds:
        assert out[-1]['lvl2'] == 1 and all(f['angle'] <= out[0]['angle'] for f in out), out
      elif follow:
        assert {f['lvl2'] for f in out} == {2} and out[-1]['angle'] == 600, out
      else:
        steered = [f['angle'] for f in out[:27 + 20]]  # past 30 deg on the 28th frame (1.1 a frame), then 0.2 s
        assert steered[26] < 300 < steered[27] and out[47]['angle'] < out[46]['angle'], [f['angle'] for f in out[:50]]
        assert all(10 <= b - a <= 11 for a, b in zip(steered, steered[1:], strict=False)), steered
        assert out[-1]['lvl2'] == 1 and max(f['angle'] for f in out) <= 300 + 21 * 11, out

  def test_window_driver_holds_the_wheel(self):
    # in the first second the command follows a request that moves slowly away while the driver holds the wheel at 0: once
    # the request is more than 30 deg from the wheel (not from the command, which is near the request) it is handed back
    self.start()
    out = [(r, self.frame(r)) for r in (0.5 * k for k in range(1, 90))]
    held = next(i for i, (_, f) in enumerate(out) if f['gain'] < out[i - 1][1]['gain'])
    assert 30. < out[held][0] <= 31. and abs(out[held - 1][1]['angle'] / 10 - out[held - 1][0]) < 2, out[held - 1:held + 1]

  def test_cap(self):
    # the request 60 deg off for good: level 1 for 299 frames, then steering at 0.1 deg a frame until within 1 deg of the
    # request, then at the usual rate; no window check after a capped start (a jump of 40 does not hold it). The wheel
    # follows once steering (hands off); held, the creep is handed back at 30 deg (TestIoniq9TrackingHold)
    out = [self.frame(60.) for _ in range(self.HOLD_MAX - 1)]
    assert all(self.held(f, 0.) for f in out)
    self.loop.follow_angle = True
    out = [self.frame(60.) for _ in range(700)]
    angles = [0] + [f['angle'] for f in out]
    assert {f['lvl2'] for f in out} == {2} and out[0]['gain'] == CarControllerParams.ANGLE_GAIN_MIN
    reached = angles.index(600)
    assert all(b - a == 1 for a, b in zip(angles[:reached - 1], angles[1:reached], strict=False)), angles[:reached]  # 0.1 deg/frame
    assert angles[reached - 1] >= 590 and set(angles[reached:]) == {600}  # within 1 deg: the usual rate (1.1 deg) to the request
    out = [self.frame(60. - 40.) for _ in range(30)]  # past the cap, a jump of 40: steered to at the usual 1.1 deg a frame
    assert {f['lvl2'] for f in out} == {2} and all(10 <= a['angle'] - b['angle'] <= 11 for a, b in zip(out, out[1:], strict=False))

  def test_clock_only_while_allowed(self):
    # 5 s engaged at standstill with the request 70 deg off: the clock does not run, so pulling away is a fresh start (held
    # until the cap, not capped at once). Likewise a frame disengaged ends the start and its clock.
    self.to_speed(0.)
    for _ in range(500):
      assert self.frame(70., 0.)['lvl2'] == 1
    lvl2 = [self.frame(70., 15.5)['lvl2'] for _ in range(400)]
    assert lvl2.index(2) >= self.HOLD_MAX - 5, lvl2.index(2)
    self.setUp()
    for _ in range(200):
      self.frame(70.)
    self.frame(70., enabled=False)
    lvl2 = [self.frame(70.)['lvl2'] for _ in range(400)]
    assert lvl2.index(2) == self.HOLD_MAX - 1, lvl2.index(2)

  def test_one_clock_per_start(self):
    # agree -> steer -> the request jumps -> held again, over and over: the 3 s clock runs from the start, not from each hold,
    # so from the 300th frame on it steers and is never held again while it stays allowed
    lvl2 = []
    while len(lvl2) < 600:
      lvl2 += [self.frame(r)['lvl2'] for r in [0.] * 25 + [40.] * 25]
    rises = [i for i in range(1, len(lvl2)) if lvl2[i] == 2 and lvl2[i - 1] == 1]
    assert rises == [19, 69, 119, 169, 219, 269, self.HOLD_MAX - 1] and set(lvl2[self.HOLD_MAX - 1:]) == {2}, (rises, lvl2)

  def test_deadline_first(self):
    # review r1 B1: the deadline is checked before agreement and the window, every frame. The wheel at 0: 60 deg asked for
    # 279 frames then 0 for 20 (it agrees on the 299th frame and a window opens), or 280 then 0 for 20 (the 300th frame
    # would agree and open a new window); then 60 again. Never held from the 300th frame on: it steers on, the command
    # moving toward 60 at 0.1 deg a frame
    for at_60, first in ((279, self.HOLD_MAX - 2), (280, self.HOLD_MAX - 1)):
      self.setUp()
      out = [self.frame(r) for r in [60.] * at_60 + [0.] * 20]
      out += [self.frame(60.) for _ in range(150)]
      lvl2 = [f['lvl2'] for f in out]
      assert lvl2.index(2) == first and set(lvl2[first:]) == {2}, (at_60, lvl2[first - 2:first + 10])
      assert all(self.held(f, 0.) for f in out[:first])
      angles = [f['angle'] for f in out[at_60 + 20 - 1:]]
      assert all(b - a == 1 for a, b in zip(angles, angles[1:], strict=False)), (at_60, angles)

  def test_late_window_outlives_the_deadline(self):
    # review r2: the late agreement's window goes on past the deadline frame itself. The wheel at 0: 60 deg asked for 279
    # frames then 0 for 21 (it agrees on the 299th frame, the 300th is the deadline still at 0), then 60 from the 301st:
    # the window is not over, so the command moves 0.1 deg a frame toward 60 with level 2 on, not at the usual rate
    out = [self.frame(r) for r in [60.] * 279 + [0.] * 21 + [60.] * 10]
    assert [f['lvl2'] for f in out[self.HOLD_MAX - 2:]] == [2] * 12 and out[self.HOLD_MAX - 1]['angle'] == 0
    angles = [f['angle'] for f in out[self.HOLD_MAX - 1:]]
    assert all(b - a == 1 for a, b in zip(angles, angles[1:], strict=False)), angles

  def assert_fresh_start(self, out, restored):
    """out from the frame steering is allowed again: held for HOLD_MAX - 1 frames at 60 deg off, started by the deadline"""
    lvl2 = [f['lvl2'] for f in out]
    assert lvl2.index(2) == self.HOLD_MAX - 1 and all(self.held(f, 0.) for f in out[:self.HOLD_MAX - 1]), \
      (restored, lvl2.index(2) if 2 in lvl2 else None)

  def test_brake_restarts_the_deadline(self):
    # review r1 B4: CarControl stays enabled with lateral active throughout. 200 frames held at 60 deg off, the brake for 10
    # frames (the panda exits), released, SET: the start begins again from the release, a full 300 frames to the deadline.
    # With openpilot long (no stock cruise state to toggle) the panda takes SET back, so only the brake ends the start.
    # The engaged SCC_CONTROL frames between the brake and SET are refused (openpilot itself disengages on the brake).
    loop = self.loop = Loop(alpha_long=True)
    loop.set_speed(20 * KPH)
    for _ in range(10):
      loop.step()
    loop.engage()
    loop.follow_angle = False
    self.wheel(0.)

    def frame():
      sends = loop.step(enabled=True, lat_active=True, angle=60.)
      assert all(allowed or addr == SCC_CONTROL for addr, _, _, allowed in sends), sends
      return lfa_alt_fields(only(sends, LFA_ALT)[2])
    assert all(self.held(frame(), 0.) for _ in range(200))
    loop.bench.values['TCS']['DriverBraking'] = 1
    assert all(self.held(frame(), 0.) for _ in range(10)) and not loop.lib.get_controls_allowed()
    loop.bench.values['TCS']['DriverBraking'] = 0
    out = []
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      out.append(frame())
    assert loop.lib.get_controls_allowed()
    out += [frame() for _ in range(self.HOLD_MAX)]
    self.assert_fresh_start(out, 'brake')

  def test_cruise_off_restarts_the_deadline(self):
    # review r1 B4: as above with the stock cruise going off for 10 frames, then SET and the stock cruise on again: the
    # start begins again from the frame the cruise is on
    for _ in range(200):
      assert self.held(self.frame(60.), 0.)
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 0
    for _ in range(10):
      assert self.held(self.frame(60.), 0.)
    assert not self.loop.lib.get_controls_allowed()
    for button in (Buttons.SET_DECEL, Buttons.SET_DECEL, Buttons.NONE):
      self.loop.bench.values['CRUISE_BUTTONS']['CRUISE_BUTTONS'] = button
      assert self.held(self.frame(60.), 0.)
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    out = [self.frame(60.) for _ in range(self.HOLD_MAX + 10)]
    assert self.loop.lib.get_controls_allowed()
    self.assert_fresh_start(out, 'cruise')

  def test_stop_while_held(self):
    # held, then slowing to a stop: level 1 throughout (nothing to release), still held at 2 km/h (no floor ends it), and
    # pulling away a fresh start, held 0.2 s even with the request at the wheel
    for _ in range(50):
      assert self.held(self.frame(50.), 0.)
    for kph in np.linspace(20, 0, 250).tolist() + [0.] * 50:
      assert self.held(self.frame(50., kph), 0.)
    assert self.loop.cs.standstill
    out = []
    for kph in np.linspace(0, 16, 150).tolist() + [16.] * 100:
      f = self.frame(0., kph)
      out.append((self.loop.cs.standstill, f))
    lvl2 = [f['lvl2'] for _, f in out]
    first, moving = lvl2.index(2), next(i for i, (standstill, _) in enumerate(out) if not standstill)
    assert set(lvl2[:first]) == {1} and first - moving == self.AGREE - 1, (first, moving)

  def test_stop_ends_a_capped_start(self):
    # steering on a capped start (the creep caught up, hands off), slowing to a stop: level 2 down to the frame the wheels
    # stop, then level 1 with gain 0. Pulling away is a fresh start: held 0.2 s with the request at the wheel, then the
    # usual rate, not the creep
    self.loop.follow_angle = True
    for _ in range(self.HOLD_MAX + 700):
      self.frame(60.)
    out = [(self.frame(60., kph), self.loop.cs.standstill) for kph in np.linspace(20, 0, 400).tolist() + [0.] * 20]
    steering = [f for f, _ in out if f['lvl2'] == 2]
    assert [f for f, _ in out[:len(steering)]] == steering and out[len(steering)][1], 'level 2 until the wheels stop'
    assert all((f['lvl2'], f['gain']) == (1, 0) for f, _ in out[len(steering):])
    out = [self.frame(self.loop.measured(), 10.) for _ in range(self.AGREE)] + [self.frame(50., 10.) for _ in range(20)]
    assert [f['lvl2'] for f in out[:self.AGREE]] == [1] * (self.AGREE - 1) + [2]
    angles = [f['angle'] for f in out[self.AGREE - 1:]]
    assert all(-11 <= b - a <= -9 for a, b in zip(angles[:10], angles[1:11], strict=False)) and angles[-1] == 500, angles

  def test_brake_while_held(self):
    # the brake while held: level 1 as before (the panda exits on it); nothing carries over
    for _ in range(100):
      self.frame(50.)
    self.loop.bench.values['TCS']['DriverBraking'] = 1
    assert self.held(self.frame(50.), 0.)
    assert not self.loop.lib.get_controls_allowed()

  def test_camera_while_held(self):
    # a held start sends the same frames as not steering: the camera reads only copies with its own request (1)
    start = len(self.loop.camera)
    for r in [70.] * 150 + [0.] * 10:
      assert self.held(self.frame(r), 0.)
    seen = self.loop.camera[start:]
    assert len(seen) == 160 and {kind for kind, _ in seen} == {'copy'} and {mdps_lv2(d) for _, d in seen} == {1}


class TestIoniq9MdpsCopy(unittest.TestCase):
  """The camera reads the MDPS from openpilot: the real frame, with MDPS_ADASAciActvSta_Lv2 its own LFA_ALT request.

  On 2026-12-17 the camera saw the real MDPS report angle control ACTIVE for openpilot's request while it requested none,
  and latched FCA / LCA / DAS faults 0.54 s later. The oniqpilot fork showed it its own request instead (no fault in 389
  segments)."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()

  def camera_lv2(self, value):
    self.loop.bench.cam_values['LFA_ALT']['ADAS_ActvACILvl2Sta'] = value

  def test_copy_every_frame(self):
    # one copy a frame, allowed: the latest real frame, its own counter, a valid checksum, the camera's own request
    copies = []
    for _ in range(300):
      sends = self.loop.step()
      real = self.loop.bench.CI.CS.mdps_dat
      _, bus, dat, allowed = only(sends, MDPS)
      assert (bus, len(dat), allowed) == (CAM, 24, True)
      assert dat[3:18] + bytes([dat[18] & 0xF0]) + dat[19:] == real[3:18] + bytes([real[18] & 0xF0]) + real[19:]
      assert int.from_bytes(dat[0:2], 'little') == hkg_can_fd_checksum(MDPS, None, bytearray(dat))
      assert mdps_lv2(dat) == 1
      copies.append(dat)
    assert all((b[2] - a[2]) % 256 == 1 for a, b in zip(copies, copies[1:], strict=False))
    assert {kind for kind, _ in self.loop.camera} == {'copy'}  # while copies flow, the real MDPS never interleaves at the camera

  def test_no_copy_when_the_mdps_frame_is_late(self):
    # a real MDPS frame late by a frame: there is no new frame to mirror, so no copy that frame (not a repeat of the stale
    # frame). The copy always carries the real frame's own counter, so when the MDPS resumes the camera picks up the real
    # counter sequence — the late frame shows as a dropped frame, exactly as it would on a real MDPS bus.
    def copy_and_real():
      dat = only(self.loop.step(), MDPS)[2]
      return dat[2], self.loop.bench.CI.CS.mdps_dat[2]
    seen = [copy_and_real() for _ in range(3)]
    frames = self.loop.bench.frames
    self.loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS]
    assert not [s for s in self.loop.step() if s[0] == MDPS]  # no new MDPS frame: nothing to mirror
    self.loop.bench.frames = frames
    seen += [copy_and_real() for _ in range(3)]
    assert all(c == r for c, r in seen)  # every copy carries the real MDPS counter
    cs = [c for c, _ in seen]
    assert all((b - a) % 256 >= 1 for a, b in zip(cs, cs[1:], strict=False)), cs  # strictly forward, never a repeat

  def test_camera_only_update_does_not_re_mirror(self):
    # review r6: idle with no camera request, so the panda forwards the real MDPS and the camera has counter N. The MDPS
    # stops for 100 ms, then the camera's first LFA_ALT arrives before the MDPS resumes: that update carries no new MDPS
    # frame, so openpilot must not copy the cached frame N (the camera would get N again with stale steering data). Only
    # the next real MDPS frame is mirrored.
    loop = Loop()
    loop.set_speed(10.)
    cam_values = loop.bench.cam_values.pop('LFA_ALT')
    for _ in range(20):
      assert not [s for s in loop.step() if s[0] == MDPS]
    kind, last = loop.camera[-1]
    assert kind == 'real'
    frames = loop.bench.frames
    loop.bench.frames = lambda: [f for f in frames() if f.address != MDPS]
    for _ in range(10):
      assert not [s for s in loop.step() if s[0] == MDPS]   # the MDPS has stopped, no camera request yet
    loop.bench.cam_values['LFA_ALT'] = cam_values
    assert not [s for s in loop.step() if s[0] == MDPS]     # camera-only update: the cached MDPS frame is not new
    assert loop.camera[-1] == ('real', last)                  # the camera got nothing after N
    loop.bench.frames = frames
    _, bus, dat, allowed = only(loop.step(), MDPS)           # the MDPS resumes: its new frame is mirrored
    assert allowed and dat[2] == loop.bench.CI.CS.mdps_dat[2] != last[2]

  def test_second_apply_without_update_sends_no_copy(self):
    # review r7 #1: the controller runs again before a new real MDPS frame arrives (no CarState update between). The pending
    # frame was taken by the first apply, so the second sends no copy: the camera would see the same counter twice (the
    # panda allows up to 3 copies per real frame, so it would pass).
    assert only(self.loop.step(), MDPS)[3]       # the copy of the new real frame
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)
    assert not [a for a, _, _ in sends if a == MDPS]
    # nor does a fresh controller (restart) re-send the frame its predecessor already copied: the flag lives in CarState
    dbc_names = {bus: cp.dbc_name for bus, cp in self.loop.CI.can_parsers.items()}
    self.loop.CI.CC = self.loop.CI.CarController(dbc_names, self.loop.CP)
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)
    assert not [a for a, _, _ in sends if a == MDPS]

  def test_update_without_apply_keeps_the_copy_pending(self):
    # review r7 #2: card can skip apply (carControl not alive) on an update that brought real frame N; the panda blocks N
    # (copies were flowing). The next update may carry no MDPS. The copy of N must still be sent then, or the camera loses N.
    # Also across a controller restart in between: the pending frame lives in CarState, so a fresh controller sends it.
    for restart in (False, True):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      for _ in range(3):
        assert only(loop.step(), MDPS)[3]          # mirroring steadily
      loop.rx()                                    # update with real N, no apply; the panda blocks N from the camera
      n = loop.bench.CI.CS.mdps_dat
      assert loop.camera[-1][0] == 'copy'
      if restart:
        dbc_names = {bus: cp.dbc_name for bus, cp in loop.CI.can_parsers.items()}
        loop.CI.CC = loop.CI.CarController(dbc_names, loop.CP)
      frames = loop.bench.frames
      loop.bench.frames = lambda frames=frames: [f for f in frames() if f.address != MDPS]
      _, bus, dat, allowed = only(loop.step(), MDPS)  # a batch without MDPS: the pending copy of N goes out now
      loop.bench.frames = frames
      assert allowed and dat[2] == n[2], restart
      cs = [d[2] for _, d in loop.camera[-12:]]
      assert all((b - a) % 256 == 1 for a, b in zip(cs, cs[1:], strict=False)), (restart, cs)  # N reached the camera

  def test_camera_never_sees_openpilot_steering(self):
    # steering: the real MDPS reports ACTIVE (2), the camera requests nothing (1) and reads 1, from its first copy on
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(300):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    assert self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2
    seen = self.loop.camera[start:]
    assert {kind for kind, _ in seen} == {'copy'}
    assert {mdps_lv2(dat) for _, dat in seen} == {1}

  def test_camera_reads_its_own_request(self):
    # the camera's LFA on (2) while openpilot does not steer: it reads 2, as when the MDPS followed it
    self.camera_lv2(2)
    for _ in range(5):
      self.loop.step()
    assert self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 1
    assert mdps_lv2(self.loop.camera[-1][1]) == 2 and self.loop.camera[-1][0] == 'copy'

  def test_camera_gets_a_gap_when_openpilot_stops_mid_steer(self):
    # openpilot stalls mid-steer: the real MDPS is still ACTIVE (2) — the fault frame — so the panda keeps it from the camera,
    # a gap, never the ACTIVE frame. On the car the EPS then releases angle control and the MDPS falls back to 1, after which
    # the panda forwards it (test_real_mdps_returns_when_openpilot_stops); this bench holds the MDPS at its last value, so the
    # gap does not end here. The gap length in the car is bounded by that decay time, which is unmeasured (report section 8).
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    start = len(self.loop.camera)
    for _ in range(20):
      self.loop.rx()
    assert self.loop.camera[start:] == []  # no real frame reaches the camera while it is ACTIVE

  def test_real_mdps_returns_when_openpilot_stops(self):
    # openpilot stops and the EPS releases angle control (Lv2 back to 1): with the copies gone and the MDPS benign, the panda
    # forwards the real MDPS again — a bounded gap, not the permanent one a whole-mode block would give on a controller crash
    # (pandad, not the controller, sends the panda heartbeat, so a crash alone keeps the panda in angle mode).
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # the MDPS drops angle control once openpilot stops steering
    start = len(self.loop.camera)
    for _ in range(15):
      self.loop.rx()
    seen = self.loop.camera[start:]
    assert seen and {kind for kind, _ in seen} == {'real'}   # real frames return (no permanent gap)
    assert {mdps_lv2(dat) for _, dat in seen} == {1}         # only benign frames reach the camera, matching the request

  def test_stale_camera_request(self):
    # the camera's LFA_ALT stops while openpilot is not steering. openpilot keeps mirroring its last request; the panda accepts
    # the copies while that request is fresh (10 real MDPS frames), then refuses them, and as the MDPS is benign it forwards the
    # real one after the un-block delay. The camera gets copies, a bounded gap, then real frames — never stuck without 0xEA.
    for _ in range(5):
      assert only(self.loop.step(), MDPS)[3]
    start = len(self.loop.camera)
    del self.loop.bench.cam_values['LFA_ALT']
    allowed = []
    for _ in range(30):
      allowed += [s[3] for s in self.loop.step() if s[0] == MDPS]
    kinds = [kind for kind, _ in self.loop.camera[start:]]
    assert allowed == [True] * 9 + [False] * 21, allowed  # the panda alone decides when the request is stale
    assert 'copy' in kinds and 'real' in kinds        # copies while fresh, then the real MDPS after the gap
    assert max(i for i, k in enumerate(kinds) if k == 'copy') < kinds.index('real')  # all copies before any real
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)

  def test_no_copy_before_the_camera(self):
    # the camera's request unknown since start: no copy. openpilot is not steering and the real MDPS is benign, so the panda
    # forwards it after the un-block delay — the camera is never left without 0xEA.
    loop = Loop()
    del loop.bench.cam_values['LFA_ALT']
    for _ in range(20):
      assert not [s for s in loop.step() if s[0] == MDPS]   # no copy without a camera request
    assert loop.camera and {kind for kind, _ in loop.camera} == {'real'}   # the real MDPS reaches the camera
    assert all(mdps_lv2(dat) == 1 for _, dat in loop.camera)               # benign (matches the absent/default request)

  def test_brief_camera_dropout_keeps_copies(self):
    # review r4 #1: a dropout of the camera's LFA_ALT must not blank the camera while the panda would still accept a copy and is
    # blocking the real MDPS. openpilot mirrors every tick; the panda accepts the copies for its whole freshness window (9 real
    # MDPS frames after the last camera request) and refuses the rest, which never reach the camera.
    for dropout in range(8, 13):
      loop = Loop()
      loop.set_speed(10.)
      for _ in range(10):
        loop.step()
      start = len(loop.camera)
      del loop.bench.cam_values['LFA_ALT']
      allowed = [only(loop.step(), MDPS)[3] for _ in range(dropout)]  # a copy every tick
      assert allowed == [i < 9 for i in range(dropout)], (dropout, allowed)
      assert [kind for kind, _ in loop.camera[start:]] == ['copy'] * min(dropout, 9), dropout  # no gap inside the window

  def test_copies_follow_the_panda_freshness_with_slow_mdps(self):
    # review r5 #1: the panda counts real MDPS frames, not time. With the camera's request gone and the MDPS 11.2 ms apart,
    # the ninth copy is 100.8 ms after the request yet still fresh for the panda, which is blocking the real MDPS: openpilot
    # must send it (a time-based controller gate dropped it, leaving the camera with neither frame).
    for _ in range(3):
      assert only(self.loop.step(), MDPS)[3]
    start = len(self.loop.camera)
    del self.loop.bench.cam_values['LFA_ALT']
    allowed = [only(self.loop.step(dt=11_200_000), MDPS)[3] for _ in range(9)]
    assert all(allowed), allowed
    assert [kind for kind, _ in self.loop.camera[start:]] == ['copy'] * 9

  def test_copies_when_the_camera_request_arrives_in_a_later_batch(self):
    # review r5 #1: the camera's LFA_ALT reaches openpilot in its own batch 1 ms after the MDPS, both before the controller
    # runs. The request is fresh for the panda, so every frame must still be mirrored (a timestamp-order gate dropped them all).
    start = len(self.loop.camera)
    allowed = [only(self.loop.step(cam_delay=1_000_000), MDPS)[3] for _ in range(20)]
    assert all(allowed), allowed
    assert [kind for kind, _ in self.loop.camera[start:]] == ['copy'] * 20

  def test_short_mdps_frame_is_not_mirrored(self):
    # the parser stores an MDPS payload shorter than the DBC length when its checksum and counter pass; the mirror must
    # not index past it (IndexError at byte 18) nor emit a malformed copy
    frames = self.loop.bench.frames

    def short_mdps():
      out = []
      for f in frames():
        if f.address == MDPS:
          dat = bytearray(f.dat[:16])  # 16 of 24 bytes
          dat[0:2] = hkg_can_fd_checksum(MDPS, None, dat).to_bytes(2, 'little')  # valid over the short frame
          f = CanData(MDPS, bytes(dat), f.src)
        out.append(f)
      return out

    self.loop.bench.frames = short_mdps
    self.loop.rx()
    self.loop.bench.frames = frames
    assert len(self.loop.bench.CI.CS.mdps_dat) == 16 and self.loop.bench.CI.CS.camera_lfa_alt_dat  # parser took it
    # apply directly on the short-frame state (step() would re-run rx() and overwrite it with a full frame)
    _, sends = self.loop.CI.apply(structs.CarControl().as_reader(), self.loop.bench.t)  # must not raise
    assert not [addr for addr, _, _ in sends if addr == MDPS]

  def cam_counters(self, start=0):
    # the 0xEA counter stream the camera receives (copies and un-blocked real frames alike carry the real MDPS counter)
    return [dat[2] for _, dat in self.loop.camera[start:]]

  @staticmethod
  def never_backward(counters):
    # no backward step or alias in the camera's 0xEA counter. Continuity is best effort: a forward jump is a gap (frames the
    # camera did not get), and a single repeat can occur where copies resume after the panda forwarded the real frame.
    return all((b - a) % 256 < 128 for a, b in zip(counters, counters[1:], strict=False))

  @staticmethod
  def steps(counters):
    # the counter steps the camera sees that are not +1: [(index, step)]
    return [(i, (b - a) % 256) for i, (a, b) in enumerate(zip(counters, counters[1:], strict=False)) if (b - a) % 256 != 1]

  def test_counter_through_a_long_stall(self):
    # review r3 #1: a long stall (258 real frames, past the mod-256 wrap) must not alias the counter. openpilot stops steering
    # (the MDPS is benign), the panda forwards the real MDPS through the stall, and the camera sees the real counter — a clean
    # +1 per frame across the wrap, never a repeat. (In the old free-running model the stall length drove the step; 258 mod
    # 256 = 2 could land on step 0.)
    self.loop.engage()
    for _ in range(50):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1
    start = len(self.loop.camera)
    for _ in range(258):
      self.loop.rx()
    seen = self.loop.camera[start:]
    assert {kind for kind, _ in seen} == {'real'} and len(seen) >= 250  # the stall reached the camera as real frames
    cs = self.cam_counters(start)
    assert all((b - a) % 256 == 1 for a, b in zip(cs, cs[1:], strict=False)), cs  # clean +1 across the 256 wrap, no alias

  def test_counter_across_a_stale_request_while_steering(self):
    # review r3 #2 / r5 #2: the camera's request goes stale while openpilot keeps steering. The real MDPS is ACTIVE, so the
    # panda neither forwards it (it would be the fault frame) nor accepts stale copies — the camera gets a gap, never an ACTIVE
    # real. When the request returns, copies resume on the real counter. The gap shows as one forward jump of +22 (21 frames
    # the camera did not get, 220 ms between its frames): the documented residual (report section 8), never a backward step.
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(50):
      assert only(self.loop.step(enabled=True, lat_active=True, angle=5.), MDPS)[3]
    cam_values = self.loop.bench.cam_values['LFA_ALT']
    del self.loop.bench.cam_values['LFA_ALT']           # the camera's request goes stale
    for _ in range(30):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    gap = len(self.loop.camera)
    self.loop.bench.cam_values['LFA_ALT'] = cam_values  # the request returns
    for _ in range(20):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    seen = self.loop.camera[start:]
    assert not [1 for kind, dat in seen if kind == 'real' and mdps_lv2(dat) == 2]  # the ACTIVE fault frame never reaches it
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)
    assert [step for _, step in self.steps(self.cam_counters(start))] == [22], self.steps(self.cam_counters(start))
    assert gap < len(self.loop.camera)  # copies resumed after the request returned

  def test_counter_across_controller_restart(self):
    # review r4 #2 / r5 #2: the controller is recreated while the panda stays in angle mode. The copy carries the real MDPS
    # counter (no seed), so a fresh controller continues the real sequence. Best effort, documented (report section 8): the
    # panda keeps the real MDPS blocked for 5 frames after the last copy, so the camera sees one forward jump of +6 (60 ms
    # between its frames), then one repeat where the fresh controller copies the frame the panda just forwarded. Never a
    # backward step.
    self.loop.engage()
    start = len(self.loop.camera)
    for _ in range(10):
      self.loop.step(enabled=True, lat_active=True, angle=5.)
    self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1  # the controller is about to crash; the MDPS releases control
    for _ in range(10):
      self.loop.rx()                       # the controller is gone: RX only; the panda forwards the benign real MDPS
    assert any(kind == 'real' for kind, _ in self.loop.camera[start:])  # the camera was fed during the controller gap
    dbc_names = {bus: cp.dbc_name for bus, cp in self.loop.CI.can_parsers.items()}
    self.loop.CI.CC = self.loop.CI.CarController(dbc_names, self.loop.CP)  # a fresh controller, no counter state
    self.loop.step()                       # resume: the fresh controller mirrors the current real frame
    assert self.loop.camera[-1][0] == 'copy'                            # mirroring resumed
    assert self.never_backward(self.cam_counters(start)), self.cam_counters(start)
    assert [step for _, step in self.steps(self.cam_counters(start))] == [6, 0], self.steps(self.cam_counters(start))

  def test_recovery_duplicate_is_bounded_and_safe(self):
    # when copies resume after an un-block, the panda forwards the real frame that tick and openpilot also copies it, both on
    # the real counter: the camera sees that one counter twice. It is a single repeat at the recovery edge (never backward,
    # never sustained), and neither frame shows ACTIVE (2) against a camera request of 1 (documented; report section 8).
    for request in (1, 2):
      loop = Loop()
      loop.set_speed(10.)
      loop.engage()
      for _ in range(10):
        loop.step(enabled=True, lat_active=True, angle=5.)
      loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1   # openpilot stopped steering: the MDPS is benign
      loop.bench.cam_values['LFA_ALT']['ADAS_ActvACILvl2Sta'] = request
      start = len(loop.camera)
      for _ in range(10):
        loop.rx()                          # un-block: the camera gets benign real frames
      assert {kind for kind, _ in loop.camera[start:]} == {'real'}
      for _ in range(5):
        loop.step()                        # resume mirroring (not steering: the MDPS stays benign)
      counters = [dat[2] for _, dat in loop.camera[start:]]
      repeats = [i for i in range(1, len(counters)) if counters[i] == counters[i - 1]]
      assert len(repeats) == 1, (request, counters)          # exactly one repeat, at the recovery edge
      assert all((b - a) % 256 < 128 for a, b in zip(counters, counters[1:], strict=False)), (request, counters)
      if request == 1:  # a request of 1 (the fault condition) must never see an ACTIVE frame
        assert all(mdps_lv2(dat) != 2 for _, dat in loop.camera[start:]), [(k, mdps_lv2(d)) for k, d in loop.camera[start:]]

  def test_recovery_with_the_controller_a_frame_late(self):
    # review r5 #3 tradeoff: openpilot's frames reach the panda one real MDPS frame late, steadily. After the real MDPS was
    # forwarded (no camera request at start), the first late copy is of a frame older than the one just forwarded. The panda
    # accepts it (a recent real frame), so mirroring resumes at once while idle; the camera sees one backward step, once.
    # (Refusing such copies would refuse every late copy, and the camera would read the real MDPS until openpilot steers.)
    # Steering afterwards never shows the camera an ACTIVE real frame.
    held = []

    def late_step(**kw):
      self.loop.rx()
      for addr, dat, bus in held:
        ok = bool(self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        if addr == LFA_ALT and ok:
          self.loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = lfa_alt_fields(dat)['lvl2']
        if (addr, bus) == (MDPS, CAM) and ok:
          self.loop.camera.append(('copy', bytes(dat)))
      CC = structs.CarControl()
      CC.enabled = CC.latActive = kw.get('steer', False)
      CC.actuators.steeringAngleDeg = 5. if kw.get('steer') else 0.
      held[:] = self.loop.CI.apply(CC.as_reader(), self.loop.bench.t)[1]

    loop = self.loop = Loop()
    loop.set_speed(10.)
    cam_values = loop.bench.cam_values.pop('LFA_ALT')
    for _ in range(20):
      late_step()
    assert loop.camera[-1][0] == 'real'      # forwarded: no camera request to mirror
    start = len(loop.camera)
    loop.bench.cam_values['LFA_ALT'] = cam_values
    for _ in range(30):
      late_step()
    seen = loop.camera[start:]
    assert [kind for kind, _ in seen[-25:]] == ['copy'] * 25, [kind for kind, _ in seen]  # mirroring resumed while idle
    assert [step for _, step in self.steps(self.cam_counters(start)) if step >= 128] == [255]  # one step back, once
    loop.engage()
    for _ in range(50):
      late_step(steer=True)
    assert loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2
    assert not [1 for kind, dat in loop.camera if kind == 'real' and mdps_lv2(dat) == 2]

  def test_steering_without_a_camera_request_never_leaks_active(self):
    # the op_lfa gate in isolation (review r4): openpilot steers while the camera sends no request to mirror, so no copy
    # flows and rx_since_copy is long past the un-block cap (the camera is being fed real frames). The MDPS then goes 1 -> 2;
    # at the transition frame the last stored real Lv2 is still 1, so only openpilot's own steer request (op_lfa_active) keeps
    # the panda from forwarding that first ACTIVE frame. (Removing the op_lfa term lets exactly that frame leak.)
    loop = Loop()
    loop.set_speed(10.)
    del loop.bench.cam_values['LFA_ALT']
    for _ in range(20):
      loop.step()
    assert loop.camera and loop.camera[-1][0] == 'real'  # un-blocked: no camera request to mirror, the MDPS is benign
    loop.engage()
    for _ in range(50):
      loop.step(enabled=True, lat_active=True, angle=5.)
    assert loop.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] == 2  # openpilot's steering drove the real MDPS ACTIVE
    assert not [1 for kind, dat in loop.camera if kind == 'real' and mdps_lv2(dat) == 2]  # the ACTIVE frame never leaked


class TestIoniq9CameraFaultReplay(unittest.TestCase):
  """The 08:59 fault (2026-12-17, segment 11, 57.9-58.9 s): the real MDPS and camera LFA_ALT frames through the panda, with
  openpilot's copy after each real MDPS frame. The camera's own request was 1 throughout; openpilot engaged at 0.26 s."""

  @classmethod
  def setUpClass(cls):
    with open(os.path.join(os.path.dirname(__file__), 'data', 'ioniq9_camera_fault_20261217.json')) as f:
      cls.frames = [(t, addr, src, bytes.fromhex(dat)) for t, addr, src, dat in json.load(f)['frames']]

  def replay(self, copies: bool):
    # openpilot's own logged frames (src 128) are skipped: the logged frames hold only 0xEA and the two 0xCB streams, no wheel
    # speeds, so the panda refuses the logged steer commands (its speed filter never fills). The real MDPS already reacts to
    # them. The op_lfa gate is therefore exercised with full context in the controller and safety suites, not here; this
    # replay drives the real-frame history and the Lv2 gate on the actual fault data.
    lib = libsafety_py.libsafety
    param = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    assert lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, int(param)) == 0
    lib.init_tests()
    camera_dat, seen, refused = None, [], 0
    for t, addr, src, dat in self.frames:
      lib.set_timer(t)
      if src == 128:
        continue
      if (addr, src) == (MDPS, E) and lib.safety_fwd_hook(E, MDPS) == CAM:
        seen.append((t, 'real', mdps_lv2(dat), camera_dat[3] >> 4 if camera_dat else None))
      lib.safety_rx_hook(libsafety_py.make_CANPacket(addr, src, dat))
      if src == CAM:
        camera_dat = dat
      elif copies and camera_dat is not None:
        addr_c, copy, bus = create_mdps_copy(CanBus(None, {0: {}, 1: {}, 2: {}}), dat, camera_dat[3] >> 4)
        if lib.safety_tx_hook(libsafety_py.make_CANPacket(addr_c, bus, copy)):
          seen.append((t, 'copy', mdps_lv2(copy), camera_dat[3] >> 4))
        else:
          refused += 1
    return seen, refused

  def test_fixture(self):
    real = [(t, mdps_lv2(d)) for t, a, s, d in self.frames if (a, s) == (MDPS, E)]
    camera = {d[3] >> 4 for t, a, s, d in self.frames if (a, s) == (LFA_ALT, CAM)}
    assert camera == {1}
    assert real[0][1] == 1 and real[-1][1] == 2 and len(real) > 90
    # the op_lfa gate's premise on car data: openpilot requests the steer (its 0xCB lvl2==2) before the real MDPS reports
    # ACTIVE, so on the car the panda has the request in hand and blocks the 1->2 transition frame. Record the lead in frames.
    order = [(a, s, mdps_lv2(d) if a == MDPS else d[3] >> 4) for t, a, s, d in self.frames]
    first_op_active = next(i for i, (a, s, v) in enumerate(order) if (a, s) == (LFA_ALT, 128) and v == 2)
    first_mdps_active = next(i for i, (a, s, v) in enumerate(order) if (a, s) == (MDPS, E) and v == 2)
    assert first_op_active < first_mdps_active, (first_op_active, first_mdps_active)

  def test_without_copies_forwards_only_the_lv2_transition(self):
    # with no copies and no steer context in the logged frames (so op_lfa cannot be set), the panda's Lv2 gate alone keeps every
    # sustained-ACTIVE frame from the camera: of the real frames it forwards, exactly one is ACTIVE — the 1->2 transition,
    # where the stored real Lv2 still lags at 1 (the leak the op_lfa gate closes on the car; see test_fixture). This replay
    # does NOT prove the leak closed — it pins the Lv2 gate in isolation; op_lfa is proven in the closed-loop suites.
    seen, _ = self.replay(copies=False)
    reals = [x for x in seen if x[1] == 'real']
    active = [x for x in reals if x[2] == 2]
    assert len(active) == 1                       # only the transition frame, never the sustained ACTIVE run
    assert active[0] is reals[-1]                 # and it is the last real frame forwarded (the 1->2 edge)

  def test_with_copies_the_camera_sees_its_own_request(self):
    # the deployed fix on the real fault data: openpilot mirrors every real MDPS frame, so the camera sees only copies carrying
    # its own request (1) — never an ACTIVE frame, and no copy the panda refuses
    seen, refused = self.replay(copies=True)
    assert refused == 0
    copies = [x for x in seen if x[1] == 'copy']
    assert copies and all(lv2 == own for _, _, lv2, own in copies)   # every copy shows the camera's own request
    assert not [x for x in seen if x[1] == 'real']                   # the real MDPS never reaches the camera while mirroring


class TestIoniq9AngleSteeringRefused(unittest.TestCase):
  """The harness can see a bad controller: each of these is refused by the panda."""

  def setUp(self):
    self.loop = Loop()
    self.loop.set_speed(10.)
    for _ in range(10):
      self.loop.step()

  def refused_lfa_alt(self, **kw):
    return not only(self.loop.step(**kw), LFA_ALT)[3]

  def test_steering_without_panda_controls(self):
    # the stock cruise is on but no driver button came first (openpilot restarted with it on): the panda allows nothing.
    # openpilot does not engage then (selfdrived sees no rising edge); if it did, every steering frame would be refused.
    self.loop.bench.cam_values['SCC_CONTROL']['ACCMode'] = 1
    self.loop.step()
    assert not self.loop.lib.get_controls_allowed()
    for _ in range(CarControllerParams.START_AGREE_FRAMES - 1):  # held by the start check: not steering, allowed
      assert not self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)
    assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)

  def test_unlimited_command(self):
    self.loop.engage()
    self.loop.start_steering()
    original, original_rate = CarControllerParams.ANGLE_LIMITS, CarControllerParams.ANGLE_RATE_V
    try:
      CarControllerParams.ANGLE_LIMITS = type(original)(1000., MAX_LATERAL_ACCEL=100., MAX_LATERAL_JERK=1000.)
      CarControllerParams.ANGLE_RATE_V = [1000., 1000.]
      assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=90.)
    finally:
      CarControllerParams.ANGLE_LIMITS, CarControllerParams.ANGLE_RATE_V = original, original_rate

  def test_gain_above_the_ceiling(self):
    self.loop.engage()
    self.loop.start_steering(window=False)
    original = CarControllerParams.ANGLE_GAIN_MAX, CarControllerParams.ANGLE_GAIN_MIN
    try:
      CarControllerParams.ANGLE_GAIN_MAX = CarControllerParams.ANGLE_GAIN_MIN = 251
      assert self.refused_lfa_alt(enabled=True, lat_active=True, angle=12.5)
    finally:
      CarControllerParams.ANGLE_GAIN_MAX, CarControllerParams.ANGLE_GAIN_MIN = original

  def test_inactive_away_from_measured(self):
    # not steering, the frame carries the measured angle; one that kept the last command is refused
    self.loop.engage()
    for _ in range(20):
      self.loop.step(enabled=True, lat_active=True, angle=12.5)
    self.loop.bench.values["MDPS"]["MDPS_EstStrAnglVal"] = 30
    for _ in range(7):  # the panda keeps the last 6 measurements
      sends = self.loop.step(enabled=True)
    assert only(sends, LFA_ALT)[3] and lfa_alt_fields(only(sends, LFA_ALT)[2])['angle'] == 300
    dat = bytearray(only(sends, LFA_ALT)[2])
    dat[4:6] = (int.from_bytes(dat[4:6], 'little') & ~0x3FFF | 125).to_bytes(2, 'little')
    assert not self.loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(LFA_ALT, E, bytes(dat)))


class TestIoniq9AngleVehicleModel(unittest.TestCase):
  def test_safety_cp_is_the_panda_model(self):
    # the controller limits with the same vehicle model as the panda (test_integration_contract pins the C constants)
    CP = get_safety_CP()
    assert math.isclose(CP.wheelbase, 3.13, rel_tol=1e-6) and math.isclose(CP.steerRatio, 16.02, rel_tol=1e-6)
    assert np.isclose(CP.centerToFront, 0.4 * CP.wheelbase)


class TestOtherCameraSccCarsKeepTheAebOffFrame(unittest.TestCase):
  """Only the angle (Ioniq 9) mode forwards the camera's ADRV_0x160: other CAN-FD camera-SCC cars keep upstream's frame."""

  def test_aeb_off_frame_sent_and_allowed(self):
    from opendbc.car.hyundai.interface import CarInterface
    from opendbc.car.hyundai.values import CAR, HyundaiFlags
    fingerprint = {b: {} for b in range(8)}
    fingerprint[0], fingerprint[2] = {0x1cf: 8, 0x130: 32}, {0x1a0: 32}
    CP = CarInterface.get_params(CAR.KIA_EV6, fingerprint, [], True, False, False)
    assert CP.openpilotLongitudinalControl and CP.flags & HyundaiFlags.CANFD_CAMERA_SCC and not CP.flags & HyundaiFlags.ANGLE_CONTROL
    lib = libsafety_py.libsafety
    assert lib.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, CP.safetyConfigs[-1].safetyParam) == 0
    _, sends = CarInterface(CP).apply(structs.CarControl().as_reader(), 0)
    fca = [s for s in sends if s[0] == ADRV_0x160]
    assert len(fca) == 1 and lib.safety_tx_hook(libsafety_py.make_CANPacket(fca[0][0], fca[0][2], fca[0][1]))
    assert lib.safety_fwd_hook(2, ADRV_0x160) == -1


if __name__ == "__main__":
  unittest.main()
