"""Smooth stop (smooth_stop.py): the shaper alone against a simple car, then the Ioniq 9 controller with the panda's safety."""
import math
import random
import unittest
from unittest import mock

from opendbc.car import structs
from opendbc.car.hyundai import smooth_stop as ss
from opendbc.car.hyundai.smooth_stop import Phase, SmoothStop
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import SCC_CONTROL, Loop, scc_accel
from opendbc.safety.tests.libsafety import libsafety_py

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert
STOP_ACCEL = -2.0  # stock CarParams.stopAccel
STOCK_RATE = 1.0  # m/s^3, stock longcontrol's stopping ramp


class Car:
  """First-order longitudinal response: aEgo follows the sent request with time constant tau, plus a constant offset
  (creep or grade) that brakes cannot overcome below zero speed. 50 Hz, as SCC_CONTROL."""

  def __init__(self, v=0.30, a=-0.20, tau=0.3, offset=0.0):
    self.v, self.a, self.tau, self.offset = v, a, tau, offset

  def step(self, request):
    self.a += (request + self.offset - self.a) * ss.DT / self.tau
    self.v = max(0.0, self.v + self.a * ss.DT)
    if self.v == 0.0:
      self.a = 0.0
    return self.v


class Stop:
  """Stock's view of one stop from the first stopping frame: the request ramps toward stopAccel at 1 m/s^3."""

  def __init__(self, shaper, car, accel_entry=-0.25, fcw_at=None, stop_frames=400, learn=True):
    self.s, self.car = shaper, car
    if learn:  # the approach before the stop: the shaper sees what the car adds to the request (Car.offset)
      for _ in range(100):
        shaper.update(True, False, accel_entry, accel_entry, 0.5, 0.5, accel_entry + car.offset, False, False)
    self.stock = accel_entry
    self.last = accel_entry
    self.fcw_at = fcw_at
    self.rows = []  # (frame, stop_req, request, speed, phase)
    for i in range(stop_frames):
      self.stock = max(STOP_ACCEL, min(self.stock, 0.0) - STOCK_RATE * ss.DT)
      standstill = self.car.v <= 0.104
      fcw = fcw_at is not None and i >= fcw_at
      stop_req, request = self.s.update(True, True, self.stock, self.last, self.car.v, self.car.v, self.car.a, standstill, fcw)
      self.rows.append((i, stop_req, request, self.car.v, self.s.phase))
      self.last = request
      self.car.step(request)

  def first(self, cond):
    return next((r for r in self.rows if cond(r)), None)


class TestShaper(unittest.TestCase):
  def test_off_is_a_pass_through(self):
    rng = random.Random(7)
    s = SmoothStop(enabled=False)
    for _ in range(5000):
      args = (rng.random() < 0.95, rng.random() < 0.7, rng.uniform(-3.5, 2.0), rng.uniform(-3.5, 2.0), rng.uniform(0, 3),
              rng.uniform(0, 3), rng.uniform(-3, 2), rng.random() < 0.3, rng.random() < 0.05)
      self.assertEqual(s.update(*args, pitch=0.08), (args[1], args[2]))

  def test_uphill_glide_builds_brake_and_latches_hold(self):
    s = SmoothStop()
    request = -0.20
    for i in range(45):
      stop_req, next_request = s.update(True, True, max(-2.0, -0.22 - i * 0.02), request,
                                        0.3, 0.3, -0.15, False, False, pitch=0.08)
      self.assertFalse(stop_req)
      self.assertLessEqual(request - next_request, ss.HOLD_JERK * ss.DT + 1e-9)
      request = next_request
    self.assertLess(request, -0.85)
    for i in range(10):
      stop_req, held = s.update(True, True, -1.12 - i * 0.02, request, 0.105, 0.105, -0.15, False, False, pitch=math.nan)
      self.assertFalse(stop_req)
      self.assertEqual(held, request)
    stop_req, held = s.update(True, True, -1.32, request, 0.09, 0.10, -0.15, True, False, pitch=0.02)
    self.assertTrue(stop_req)
    self.assertEqual(held, request)
    stop_req, held = s.update(True, True, -1.34, held, 0.0, 0.0, 0.0, True, False)
    self.assertTrue(stop_req)
    self.assertEqual(held, request)
    self.assertEqual(s.update(True, False, 0.1, held, 0.0, 0.0, 0.0, True, False, pitch=0.08), (False, 0.1))
    self.assertEqual(s.uphill_request, 0.0)

  def uphill_stop(self, pitch):
    """One stop from 0.3 m/s against the simple car; pitch a value or a function of the frame. (StopReq, request) rows."""
    s, car = SmoothStop(), Car(v=0.30, a=-0.25)
    stock, last, rows = -0.25, -0.25, []
    for i in range(150):
      stock = max(STOP_ACCEL, stock - STOCK_RATE * ss.DT)
      p = pitch(i) if callable(pitch) else pitch
      row = s.update(True, True, stock, last, car.v, car.v, car.a, car.v <= 0.104, False, pitch=p)
      rows.append(row)
      last = row[1]
      car.step(last)
    return rows, s

  @staticmethod
  def handoff(rows):
    return next(i for i, (stop_req, _) in enumerate(rows) if stop_req)

  def test_uphill_share_grows_with_the_grade(self):
    for grade, share in ((0.029, 0.0), (0.03, 0.0), (0.045, 0.5), (0.06, 1.0), (0.08, 1.0)):
      with self.subTest(grade=grade):
        _, s = self.uphill_stop(math.atan(grade))
        self.assertAlmostEqual(s.uphill_weight, share, delta=0.01)

  def test_uphill_has_no_edge_at_its_threshold(self):
    flat, _ = self.uphill_stop(0.0)
    for grade in (0.0299, 0.0301):
      rows, _ = self.uphill_stop(math.atan(grade))
      self.assertLessEqual(abs(self.handoff(rows) - self.handoff(flat)), 1)  # one frame at most
      for (_, a), (_, b) in zip(rows, flat, strict=True):
        self.assertAlmostEqual(a, b, delta=1.5 * ss.HOLD_JERK * ss.DT)

  def test_steeper_never_brakes_less_or_hands_over_later(self):
    runs = [self.uphill_stop(math.atan(g / 1000))[0] for g in range(28, 65, 2)]
    edges = [self.handoff(r) for r in runs]
    self.assertEqual(edges, sorted(edges, reverse=True))
    self.assertLess(edges[-1], edges[0])
    for i in range(edges[-1]):  # all still gliding
      for gentle, steep in zip(runs, runs[1:], strict=False):
        self.assertLessEqual(steep[i][1], gentle[i][1] + 1e-9)

  def test_full_grade_hands_over_with_the_whole_request(self):
    for grade in (0.06, 0.08):
      with self.subTest(grade=grade):
        s, last = SmoothStop(), -0.20
        for i in range(60):
          _, last = s.update(True, True, -0.22 - i * 0.02, last, 0.3, 0.3, -0.15, False, False, pitch=math.atan(grade))
        whole = -(ss.END_DECEL + 9.81 * math.sin(math.atan(grade)))
        self.assertAlmostEqual(last, whole, delta=0.01)
        self.assertTrue(s.update(True, True, -1.5, last, 0.10, 0.10, -0.15, False, False, pitch=math.atan(grade))[0])

  def test_flickering_pitch_takes_no_braking_away(self):
    top = math.atan(0.045)
    steady, _ = self.uphill_stop(top)
    for low in (math.atan(0.028), math.atan(0.035), math.nan, 0.0):
      with self.subTest(low=low):
        rows, s = self.uphill_stop(lambda i, low=low: top if i % 2 == 0 else low)
        self.assertAlmostEqual(s.uphill_weight, 0.5, delta=0.01)
        edge = self.handoff(rows)
        self.assertLessEqual(abs(edge - self.handoff(steady)), 2)
        # The request never eases by more than the glide itself may, and never by a step.
        for (_, before), (_, after) in zip(rows, rows[1:], strict=False):
          self.assertLessEqual(after - before, ss.RELEASE_JERK * ss.DT + 1e-9)
          self.assertLessEqual(before - after, ss.HOLD_JERK * ss.DT + 1e-9)

  def test_falling_pitch_lets_go_no_faster_than_the_glide(self):
    for high, low in ((0.059, 0.031), (0.045, 0.031), (0.08, 0.031)):
      with self.subTest(high=high):
        s, last = SmoothStop(), -0.20
        for i in range(80):
          before = last
          pitch = math.atan(high if i < 40 else low)
          _, last = s.update(True, True, -0.22 - i * 0.02, last, 0.3, 0.3, -0.15, False, False, pitch=pitch)
          self.assertLessEqual(last - before, ss.RELEASE_JERK * ss.DT + 1e-9)

  def test_stall_on_a_partial_grade_ramps_on_from_what_was_sent(self):
    s, last = SmoothStop(), -0.20
    for i in range(100):
      before = last
      stop_req, last = s.update(True, True, -0.22 - i * 0.02, last, 0.15, 0.15, -0.15 if i < 40 else 0.0, False, False,
                                pitch=math.atan(0.045))
      if stop_req:
        break
    self.assertEqual(s.reason, "fallback_not_slowing")
    self.assertAlmostEqual(last, before - ss.HOLD_JERK * ss.DT)

  def test_partial_uphill_share_keeps_building_after_an_early_handoff(self):
    s = SmoothStop()
    _, last = s.update(True, True, -0.5, -0.20, 0.12, 0.12, -0.15, False, False, pitch=math.atan(0.045))
    held = []
    for i in range(round(ss.HOLD_DELAY / ss.DT) - 2):
      stop_req, last = s.update(True, True, -0.52 - i * 0.02, last, 0.04, 0.04, -0.15, True, False, pitch=math.atan(0.045))
      self.assertTrue(stop_req)
      held.append(last)
    self.assertLess(held[-1], held[0] - 0.1)
    self.assertAlmostEqual(held[-1], s.level + 0.5 * (s.uphill_request - s.level), delta=0.01)

  def test_uphill_share_never_asks_for_more_than_stock(self):
    s, last = SmoothStop(), -0.20
    for _ in range(40):  # stock stays light here: no more than that, whatever the grade
      _, last = s.update(True, True, -0.25, last, 0.3, 0.3, -0.15, False, False, pitch=math.atan(0.055))
    self.assertGreaterEqual(last, min(-0.25, s.level) - 1e-9)
    for _ in range(round(ss.HOLD_DELAY / ss.DT) - 2):  # nor after the hand-over
      stop_req, last = s.update(True, True, -0.25, last, 0.04, 0.04, -0.15, True, False, pitch=math.atan(0.055))
      self.assertTrue(stop_req)
      self.assertGreaterEqual(last, min(-0.25, s.level) - 1e-9)

  def test_partial_uphill_hold_then_firms_up(self):
    rows, _ = self.uphill_stop(math.atan(0.045))
    edge, delay = self.handoff(rows), round(ss.HOLD_DELAY / ss.DT)
    whole = -(ss.END_DECEL + 9.81 * math.sin(math.atan(0.045)))
    self.assertGreater(rows[edge + delay - 2][1], whole + 0.05)  # its share only while the car settles
    self.assertLess(rows[edge + delay + 40][1], whole)  # then the firm hold, whatever the share

  def test_uphill_state_does_not_reach_the_next_stop(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.3, 0.3, -0.2, False, False, pitch=0.08)
    self.assertEqual(s.uphill_weight, 1.0)
    s.update(True, False, 0.1, -0.25, 0.3, 0.3, 0.0, False, False, pitch=0.08)
    self.assertEqual((s.uphill_weight, s.level), (0.0, 0.0))

  def test_unusable_pitch_keeps_flat_handoff(self):
    for pitch in (-0.08, 0.02, math.nan, math.inf, 0.8):
      with self.subTest(pitch=pitch):
        reference, candidate = SmoothStop(), SmoothStop()
        for speed in (0.3, 0.2, 0.10, 0.09, 0.05, 0.0):
          args = (True, True, -0.25, -0.20, speed, speed, -0.15, speed <= 0.1, False)
          self.assertEqual(reference.update(*args), candidate.update(*args, pitch=pitch))

  def test_not_stopping_or_inactive_passes_and_resets(self):
    s = SmoothStop()
    stop_req, request = s.update(True, True, -0.3, -0.25, 0.3, 0.3, -0.2, False, False)
    self.assertFalse(stop_req)
    self.assertAlmostEqual(request, -0.25, delta=max(ss.APPLY_JERK, ss.RELEASE_JERK) * ss.DT + 1e-9)  # from what was sent
    self.assertEqual(s.phase, Phase.glide)
    self.assertEqual(s.update(True, False, 0.4, -0.25, 0.3, 0.3, -0.2, False, False), (False, 0.4))
    self.assertEqual(s.phase, Phase.idle)
    s.update(True, True, -0.3, -0.25, 0.3, 0.3, -0.2, False, False)
    self.assertEqual(s.update(False, True, -0.3, -0.25, 0.3, 0.3, -0.2, False, False), (True, -0.3))  # brake / gas / off
    self.assertEqual(s.phase, Phase.idle)

  def test_glide_then_hold(self):
    for tau in (0.15, 0.3, 0.5):
      for v0, a0 in ((0.30, -0.20), (0.29, -0.40), (0.25, -0.12), (0.45, -0.55)):
        with self.subTest(tau=tau, v0=v0, a0=a0):
          stop = Stop(SmoothStop(), Car(v=v0, a=a0, tau=tau), accel_entry=a0)
          handoff = stop.first(lambda r: r[1])
          self.assertIsNotNone(handoff)
          self.assertEqual(stop.s.reason, "handoff")
          glide = [r for r in stop.rows if r[0] < handoff[0]]
          # StopReq stays off while the car rolls, the request never pushes and moves inside the jerk limits
          self.assertTrue(all(not r[1] and r[2] <= 0.0 for r in glide))
          for (_, _, a, *_), (_, _, b, *_) in zip(glide, glide[1:], strict=False):
            self.assertLessEqual(a - b, ss.APPLY_JERK * ss.DT + 1e-9)
            self.assertLessEqual(b - a, ss.RELEASE_JERK * ss.DT + 1e-9)
          # handed over at rest (or one-way settle) with only a light request left
          self.assertTrue(handoff[3] <= ss.STOP_SPEED or handoff[3] <= ss.SETTLE_SPEED, handoff)
          self.assertGreater(glide[-1][2], -0.25)
          # after the hand-over StopReq stays on, the request firms up at the stock rate and reaches stock's
          after = [r for r in stop.rows if r[0] >= handoff[0]]
          self.assertTrue(all(r[1] for r in after))
          delay = int(round(ss.HOLD_DELAY / ss.DT))
          self.assertTrue(all(r[2] == glide[-1][2] for r in after[:delay - 1]))  # light for HOLD_DELAY, then firm
          for (_, _, a, *_), (_, _, b, *_) in zip(after, after[1:], strict=False):
            self.assertLessEqual(a - b, ss.HOLD_JERK * ss.DT + 1e-9)
          self.assertAlmostEqual(after[-1][2], STOP_ACCEL, places=6)

  def test_rests_on_light_braking(self):
    # the car's deceleration when it comes to rest: about END_DECEL, where stock's request is past -0.5 and rising.
    # The car slows 0.12 m/s^2 less than asked (the Ioniq 9 at low speed), which the shaper measured before the stop.
    for offset in (0.0, 0.07, 0.12, 0.22):
      with self.subTest(offset=offset):
        car = Car(v=0.30, a=-0.10, tau=0.3, offset=offset)
        stop = Stop(SmoothStop(), car, accel_entry=-0.22)
        self.assertAlmostEqual(stop.s.glide_offset, offset, delta=0.03)  # followed during the glide; the lag biases it a little
        handoff = stop.first(lambda r: r[1])
        self.assertLessEqual(handoff[3], ss.STOP_SPEED)  # StopReq only at rest
        self.assertAlmostEqual(-handoff[2] - offset, ss.END_DECEL, delta=0.04)  # the car rests on about END_DECEL
    stock = Stop(SmoothStop(enabled=False), Car(v=0.30, a=-0.22, tau=0.3), accel_entry=-0.22)
    self.assertLess(stock.first(lambda r: r[3] <= 0.02)[2], -0.5)

  def test_offset_default_and_clip(self):
    s = SmoothStop()
    self.assertEqual(s.offset(), ss.OFFSET_DEFAULT)
    for _ in range(200):
      s.update(True, False, -0.3, -0.3, 0.5, 0.5, 0.2, False, False)  # the car accelerates against a brake request
    self.assertEqual(s.offset(), ss.OFFSET_MAX)
    for _ in range(400):
      s.update(True, False, -0.3, -0.3, 0.5, 0.5, -0.6, False, False)  # brakes more than asked
    self.assertEqual(s.offset(), 0.0)
    s.update(False, False, 0.0, 0.0, 0.5, 0.5, -0.6, False, False)  # inactive: forgotten
    self.assertEqual(s.offset(), ss.OFFSET_DEFAULT)
    for _ in range(200):
      s.update(True, False, -0.3, -0.3, 3.0, 3.0, 0.2, False, False)  # outside the low-speed band: not measured
    self.assertEqual(s.offset(), ss.OFFSET_DEFAULT)

  def test_distance_bound(self):
    # every entry the shaper accepts stops inside MAX_DISTANCE, or falls back to stock at it
    for tau in (0.15, 0.3, 0.5, 0.8):
      for v0 in (0.11, 0.2, 0.3, 0.4, 0.5):
        for a0 in (-0.0, -0.1, -0.3, -0.6):
          with self.subTest(tau=tau, v0=v0, a0=a0):
            s = SmoothStop()
            stop = Stop(s, Car(v=v0, a=a0, tau=tau), accel_entry=a0)
            rolled = sum(r[3] * ss.DT for r in stop.rows if not r[1])
            self.assertLessEqual(rolled, ss.MAX_DISTANCE + 0.5 * ss.DT)

  def test_entry_conditions_keep_the_whole_stop_stock(self):
    cases = {"entry_speed": (ss.ENTRY_SPEED + 0.01, -0.3, False, False), "strong_request": (0.3, -ss.ENTRY_MAX_DECEL - 0.01, False, False),
             "positive_request": (0.3, 0.05, False, False), "fcw": (0.3, -0.3, False, True),
             "already_stopped": (0.09, -0.3, False, False)}
    for reason, (v, a_last, standstill, fcw) in cases.items():
      with self.subTest(reason):
        s = SmoothStop()
        self.assertEqual(s.update(True, True, -0.32, a_last, v, v, -0.3, standstill, fcw), (True, -0.32))
        self.assertEqual(s.reason, f"blocked_{reason}")
        # later frames that would pass stay stock until the stop ends
        self.assertEqual(s.update(True, True, -0.34, -0.32, 0.2, 0.2, -0.3, False, False), (True, -0.34))
    s = SmoothStop()
    s.update(True, True, -0.7, -0.3, 0.3, 0.3, -0.3, True, False)
    self.assertEqual(s.reason, "blocked_already_stopped")

  def test_entry_speed_uses_the_faster_signal(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.3, 0.3, ss.ENTRY_SPEED + 0.05, -0.3, False, False)
    self.assertEqual(s.reason, "blocked_entry_speed")

  def test_fcw_falls_back_at_once_for_the_rest_of_the_stop(self):
    stop = Stop(SmoothStop(), Car(v=0.3, a=-0.2), accel_entry=-0.2, fcw_at=20)
    self.assertFalse(stop.rows[19][1])
    self.assertTrue(stop.rows[20][1])
    self.assertEqual(stop.s.reason, "fallback_fcw")
    self.assertTrue(all(r[1] for r in stop.rows[20:]))
    self.assertAlmostEqual(stop.rows[20][2], max(STOP_ACCEL, -0.2 - 21 * STOCK_RATE * ss.DT))  # stock's request, unshaped

  def test_not_slowing_falls_back(self):
    # the car keeps rolling (creep the light request does not overcome)
    stop = Stop(SmoothStop(), Car(v=0.3, a=0.0, offset=0.4), accel_entry=-0.2)
    self.assertEqual(stop.s.reason, "fallback_not_slowing")
    fb = stop.first(lambda r: r[1])
    self.assertLessEqual(fb[0] * ss.DT, ss.STALL_TIME + 0.2)

  def test_speed_rising_falls_back(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    s.update(True, True, -0.3, -0.25, 0.25, 0.25, -0.2, False, False)
    self.assertEqual(s.update(True, True, -0.32, -0.25, 0.36, 0.36, -0.2, False, False), (True, -0.32))
    self.assertEqual(s.reason, "fallback_speed_rising")

  def test_distance_cap_falls_back(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.45, 0.45, -0.3, False, False)
    out = None
    for _ in range(int(ss.MAX_DISTANCE / (0.45 * ss.DT)) + 2):
      out = s.update(True, True, -0.3, -0.25, 0.45, 0.45, -0.3, False, False)  # a car that does not slow at all
      if s.phase != Phase.glide:
        break
    self.assertIn(s.reason, ("fallback_distance", "fallback_not_slowing"))
    self.assertEqual(out, (True, -0.3))

  def test_timeout_falls_back(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    for _ in range(int(ss.MAX_TIME / ss.DT) + 2):
      s.update(True, True, -0.3, -0.25, 0.12, 0.12, -0.2, False, False)  # crawling above the settle band, slowing a little
    self.assertEqual(s.reason, "fallback_timeout")

  def test_bad_input_falls_back(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    self.assertEqual(s.update(True, True, -0.3, -0.25, math.nan, 0.30, -0.2, False, False), (True, -0.3))
    self.assertEqual(s.reason, "fallback_bad_input")

  def test_settle_timer_is_one_way(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    n = 1
    s.update(True, True, -0.3, -0.25, 0.09, 0.09, -0.1, False, False)  # first time at the band: timer starts
    while s.phase == Phase.glide:
      v = 0.12 if n % 2 else 0.08  # creeping back above the band does not extend the window
      s.update(True, True, -0.3, -0.25, v, v, -0.05, False, False)
      n += 1
    self.assertEqual(s.reason, "handoff")
    self.assertLessEqual(n * ss.DT, ss.SETTLE_TIME + 2 * ss.DT)

  def test_standstill_flag_starts_the_settle_timer(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    n = 0
    while s.phase == Phase.glide:
      s.update(True, True, -0.3, -0.2, 0.11, 0.11, -0.1, True, False)
      n += 1
    self.assertEqual(s.reason, "handoff")
    self.assertAlmostEqual(n * ss.DT, ss.SETTLE_TIME, delta=ss.DT * 1.5)

  def _glide(self):
    s = SmoothStop()
    s.update(True, True, -0.30, -0.25, 0.30, 0.30, -0.2, False, False)
    s.update(True, True, -0.32, -0.25, 0.29, 0.29, -0.2, False, False)
    self.assertEqual(s.phase, Phase.glide)
    return s

  def _hold(self):
    s = self._glide()
    s.update(True, True, -0.34, s.value, 0.04, 0.04, -0.1, False, False)
    self.assertEqual((s.phase, s.reason), (Phase.hold, "handoff"))
    return s

  def test_a_strong_current_request_passes_unshaped(self):
    # first stopping frame: the last request was light but stock now asks for -2.0 (immediate hold)
    s = SmoothStop()
    self.assertEqual(s.update(True, True, -2.0, -0.25, 0.30, 0.30, -0.2, False, False), (True, -2.0))
    self.assertEqual(s.reason, "blocked_strong_request")
    self.assertEqual(s.update(True, True, -2.0, -2.0, 0.28, 0.28, -0.5, False, False), (True, -2.0))

  def test_stock_jump_falls_back_in_glide_and_hold(self):
    for s in (self._glide(), self._hold()):
      self.assertEqual(s.update(True, True, -2.0, s.value, 0.03, 0.03, -0.1, False, False), (True, -2.0))
      self.assertEqual((s.phase, s.reason), (Phase.stock, "fallback_stock_jump"))
    s = self._glide()  # stock's own ramp is not a jump
    for k in range(30):
      s.update(True, True, -0.34 - 0.02 * k, s.value, 0.28, 0.28, -0.2, False, False)
    self.assertNotEqual(s.reason, "fallback_stock_jump")

  def test_switch_off_falls_back_in_glide_and_hold(self):
    for s in (self._glide(), self._hold()):
      s.enabled = False
      self.assertEqual(s.update(True, True, -0.36, s.value, 0.03, 0.03, -0.1, False, False), (True, -0.36))
      self.assertEqual(s.reason, "fallback_off")
      self.assertEqual(s.output(-0.36), -0.36)

  def test_switch_off_cancels_running_stall_fallback_ramp(self):
    s = self._glide()
    s.stall_time = ss.STALL_TIME - ss.DT / 2
    glide_request = s.value
    stop, request = s.update(True, True, -0.34, glide_request, 0.29, 0.29, 0.0, False, False)
    self.assertEqual(s.reason, "fallback_not_slowing")
    self.assertTrue(stop)
    self.assertAlmostEqual(request, glide_request - ss.HOLD_JERK * ss.DT)
    self.assertEqual(s.output(-0.34), request)
    s.enabled = False
    self.assertEqual(s.update(True, True, -0.36, request, 0.29, 0.29, 0.0, False, False), (True, -0.36))
    self.assertEqual(s.output(-0.36), -0.36)
    s.enabled = True
    self.assertEqual(s.update(True, True, -0.38, -0.36, 0.29, 0.29, 0.0, False, False), (True, -0.38))

  def test_fcw_falls_back_in_the_hold(self):
    s = self._hold()
    self.assertEqual(s.update(True, True, -0.36, s.value, 0.0, 0.0, -0.1, True, True), (True, -0.36))
    self.assertEqual(s.reason, "fallback_fcw")

  def test_nan_raw_speed_falls_back_in_glide_and_hold(self):
    for s in (self._glide(), self._hold()):
      self.assertEqual(s.update(True, True, -0.36, s.value, 0.03, math.nan, -0.1, False, False), (True, -0.36))
      self.assertEqual(s.reason, "fallback_bad_input")
    s = SmoothStop()
    self.assertEqual(s.update(True, True, -0.30, -0.25, 0.30, math.nan, -0.2, False, False), (True, -0.30))
    self.assertEqual(s.reason, "blocked_bad_input")
    for make in (self._glide, self._hold):  # each input on its own: accel, accel_last, vEgo, vEgoRaw, aEgo
      for pos in range(2, 7):
        for bad in (math.nan, math.inf, -math.inf):
          s = make()
          args = [True, True, -0.36, s.value, 0.03, 0.03, -0.1, False, False]
          args[pos] = bad
          self.assertTrue(s.update(*args)[0], (make.__name__, pos, bad))
          self.assertEqual(s.reason, "fallback_bad_input", (make.__name__, pos, bad))

  def test_output_reports_the_shaped_request(self):
    s = self._glide()
    self.assertEqual(s.output(-0.32), s.value)
    self.assertNotEqual(s.value, -0.32)
    s.update(True, False, 0.2, s.value, 0.5, 0.5, 0.1, False, False)
    self.assertEqual(s.output(0.2), 0.2)

  def test_each_stop_is_its_own_episode(self):
    s = SmoothStop()
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, True)  # fcw: this stop stock
    self.assertEqual(s.phase, Phase.stock)
    s.update(True, False, 0.5, -0.25, 0.5, 0.5, 0.2, False, False)  # moving off
    s.update(True, True, -0.3, -0.25, 0.30, 0.30, -0.2, False, False)
    self.assertEqual(s.phase, Phase.glide)


LEVEL = math.atan(0.019)  # what a level road reads


class Late:
  """A stop whose bit comes at speed v: stock's request ramps on from `last`, openpilot's word is `plan`. Frames as sent."""

  def __init__(self, v=0.09, last=-0.10, slows=True):
    self.s, self.v, self.last, self.stock, self.slows, self.out = SmoothStop(), v, last, last, slows, []
    self.drive()

  def drive(self, v=0.3, way=0.6, **kw):
    """The approach, or on to another stop: no stop request, the brake as light as before it."""
    for _ in range(round(way / v / ss.DT)):
      self.s.update(True, False, self.last, self.last, v, v, self.last, False, False, **kw)

  def step(self, plan: float | None = 0.0, *, stock=None, active=True, stopping=True, v=None, raw=None, pitch=LEVEL, known=True, fcw=False):
    self.stock = max(STOP_ACCEL, self.stock - STOCK_RATE * ss.DT) if stock is None else stock
    v = self.v if v is None else v
    self.s.late_plan = plan
    sent = self.s.update(active, stopping, self.stock, self.last, v, v if raw is None else raw, self.last, v < 0.1, fcw, pitch=pitch, slope_known=known)
    self.out.append(sent)
    self.last = sent[1]
    if self.slows:
      self.v = max(0.02, self.v + self.last * ss.DT)  # the wheels read on like that after the car rests
    return sent

  def run(self, n, **kw):
    return [self.step(**kw) for _ in range(n)]

  def to_the_end(self, **kw):
    while self.s.phase != Phase.stock:
      self.step(**kw)
      assert len(self.out) < 400

  @property
  def usual(self):
    """Exactly what stock sends in this frame."""
    return self.out[-1] == (True, self.stock)


class TestLate(unittest.TestCase):
  """「정지 직전 충격 줄이기」: the request of a stop whose bit comes at SETTLE_SPEED or less grows slowly, only with openpilot's word."""

  def test_grows_slowly_with_the_stop_bit_as_stock_gives_it(self):
    stop = Late()
    stop.run(20)
    for i, (bit, request) in enumerate(stop.out, 1):
      self.assertTrue(bit)
      self.assertAlmostEqual(request, -0.10 - 0.3 * ss.DT * i)

  def test_without_openpilots_word_every_frame_is_stock(self):
    stop = Late()
    for _ in range(150):
      stop.step(None)
      self.assertTrue(stop.usual)
    self.assertIsNone(stop.s.eased_stop)

  def test_a_stop_that_may_not_begin(self):
    for name, make, frame in (("stands already", {}, {"v": 0.0}), ("slope not known", {}, {"known": False}), ("slope not a number", {}, {"pitch": math.nan}),
                              ("2.5 % as read", {}, {"pitch": math.atan(0.0251)}), ("0.6 % as read", {}, {"pitch": math.atan(0.0059)}),
                              ("downhill as read", {}, {"pitch": -0.03}), ("no word", {}, {"plan": None}),
                              ("word not a number", {}, {"plan": math.nan}),
                              ("warning", {}, {"fcw": True}), ("firm request", {"last": -0.26}, {"stock": -0.26}),
                              ("firm stock", {"last": -0.24}, {"stock": -0.26}), ("gas request", {"last": 0.01}, {"stock": 0.0}),
                              ("no brake yet", {"last": 0.0}, {}), ("hardly a brake", {"last": -0.03}, {}), ("wheels silent", {}, {"v": 0.03, "raw": 0.0})):
      with self.subTest(name):
        stop = Late(**make)
        stop.step(**frame)
        self.assertTrue(stop.usual)
        stop.step()
        self.assertTrue(stop.usual)  # and the whole stop stays stock
        self.assertIsNone(stop.s.late_now)
    for name, frame in (("2.4 % as read", {"pitch": math.atan(0.0249)}), ("0.6 % and a bit", {"pitch": math.atan(0.0061)}),
                        ("just light enough", {"stock": -0.24}), ("the lightest recorded", {})):
      with self.subTest(name):
        stop = Late(last=-0.036) if name == "the lightest recorded" else Late()  # 0.04 on the wire, which carries hundredths
        stop.step(**frame)
        self.assertFalse(stop.usual)

  def test_switched_off_it_is_stock(self):
    stop = Late()
    stop.s.enabled = False
    stop.step()
    self.assertTrue(stop.usual)

  def test_any_doubt_sends_the_stock_request_in_that_frame(self):
    for name, frame, why in (("no word", {"plan": None}, "doubt"), ("word not a number", {"plan": math.nan}, "doubt"),
                             ("slope not known", {"known": False}, "slope_unknown"), ("slope not a number", {"pitch": math.nan}, "slope_unknown"),
                             ("warning", {"fcw": True}, "fcw"), ("speed not a number", {"raw": math.nan}, "bad_input"),
                             ("wheels silent", {"raw": 0.0}, "wheels_silent"), ("stock jumps", {"stock": -0.9}, "stock_jump")):
      with self.subTest(name):
        stop = Late()
        stop.run(20)
        self.assertFalse(stop.usual)
        stop.step(**frame)
        self.assertTrue(stop.usual)
        self.assertEqual(stop.s.eased_stop.end, why)
        for _ in range(10):  # the doubt passes: not eased again
          stop.step()
          self.assertTrue(stop.usual)

  def test_switching_off_within_the_stop_sends_stock_in_that_frame(self):
    stop = Late()
    stop.run(20)
    stop.s.enabled = False
    stop.step()
    self.assertTrue(stop.usual)
    self.assertEqual(stop.s.eased_stop.end, "off")

  def hurries_from(self, stop, frames):
    """The frame from which the request grows at stock's rate, and that nothing in it is a step."""
    requests = [-0.10] + [request for _, request in stop.out]
    steps = [a - b for a, b in zip(requests, requests[1:], strict=False)]
    self.assertLessEqual(max(steps), ss.HOLD_JERK * ss.DT + 1e-9)
    fast = [i for i, step in enumerate(steps) if step > 0.5 * (ss.APPLY_JERK + ss.HOLD_JERK) * ss.DT]
    self.assertEqual(fast, list(range(fast[0], frames)))
    return fast[0]

  def test_after_one_second_it_grows_at_stocks_rate_without_a_step(self):
    stop = Late(v=0.03, slows=False)  # slow: 0.03 m in this second
    stop.run(60)
    self.assertAlmostEqual(self.hurries_from(stop, 60), ss.LATE_TIME / ss.DT, delta=1)

  def test_after_7_cm_it_grows_at_stocks_rate_without_a_step(self):
    stop = Late(v=0.10, slows=False)
    stop.run(45)
    self.assertAlmostEqual(self.hurries_from(stop, 45), ss.LATE_DISTANCE / 0.10 / ss.DT, delta=1)

  def test_a_rising_speed_makes_it_grow_at_stocks_rate_without_a_step(self):
    stop = Late(v=0.05, slows=False)
    stop.run(10)
    stop.v = 0.05 + ss.LATE_RISE - 0.001
    stop.run(10)
    stop.v = 0.05 + ss.LATE_RISE + 0.001
    stop.run(1)
    stop.v = 0.05  # one-way
    stop.run(9)
    self.assertEqual(self.hurries_from(stop, 30), 20)

  def test_a_car_that_does_not_slow_gets_the_stock_request_before_it_costs_more_than_the_limit(self):
    for v in (0.06, 0.08, 0.10):
      with self.subTest(v):
        stop = Late(v=v, slows=False)
        stop.to_the_end()
        self.assertTrue(stop.usual)
        self.assertEqual(stop.s.eased_stop.end, "added_way")
        self.assertLessEqual(stop.s.eased_stop.added, ss.LATE_ADDED)
        self.assertLess(len(stop.out) * ss.DT * v, 0.12)  # m, all of its way

  def way(self, plan, *, v, last, pull, lag, wheels=lambda i, v: v):
    """m a car rolls whose brakes answer `lag` s late while a slope pulls it. wheels: what they read in frame i at speed v."""
    stop, line, way, moves = Late(v=v, last=last, slows=False), [last] * round(lag / ss.DT), 0.0, True
    while moves:
      line.append(stop.step(plan, v=wheels(len(stop.out), stop.v))[1])
      decel = line.pop(0) + pull
      stop.v = max(0.0, stop.v + decel * ss.DT)
      way += stop.v * ss.DT
      moves = stop.v > 0.0 or decel >= 0.0
    return way, stop.s.eased_stop.end if stop.s.eased_stop else ""

  def test_the_limit_alone_keeps_the_added_way_under_10_cm(self):
    with mock.patch.multiple(ss, LATE_TIME=99.0, LATE_DISTANCE=99.0, LATE_RISE=99.0):  # nothing else ends the easing
      most = 0.0
      for v, pull, lag in ((0.03, 0.3, 0.28), (0.05, 0.3, 0.28), (0.10, 0.2, 0.28), (0.03, 0.4, 0.4), (0.10, 0.4, 0.28)):
        with self.subTest(v=v, pull=pull, lag=lag):
          car = {"v": v, "last": -0.04, "pull": pull, "lag": lag}
          (way, end), (usual, _) = self.way(0.0, **car), self.way(None, **car)
          self.assertEqual(end, "added_way")
          self.assertLess(way - usual, 0.10)
          most = max(most, way - usual)
      self.assertGreater(most, 0.08)  # these cars come near it

  def test_never_weaker_than_the_plan_and_never_firmer_than_stock(self):
    stop = Late()
    stop.step(-0.30)
    self.assertEqual(stop.out[-1], (True, stop.stock))  # the plan asks for more than stock has yet
    stop.run(7, plan=-0.25)
    self.assertEqual(stop.out[-1], (True, -0.25))  # stock is past it by now
    self.assertLess(stop.stock, -0.25)
    for bit, request in stop.run(150, plan=0.0):
      self.assertTrue(bit)
      self.assertGreaterEqual(request, stop.stock)

  def test_wheels_that_fall_silent_while_it_rolls(self):
    for after in (0, 5, 15, 30):
      with self.subTest(after=after):
        car = {"v": 0.09, "last": -0.05, "pull": 0.2, "lag": 0.28, "wheels": lambda i, v, after=after: v if i < after else 0.0}
        (way, end), (usual, _) = self.way(0.0, **car), self.way(None, **car)
        self.assertEqual(end, "wheels_silent" if after else "")
        self.assertLess(way - usual, 0.05)

  def test_wheels_that_read_too_low_on_the_steepest_downhill_that_may_be_eased(self):
    most = {0.0: 0.0, 0.01: 0.0}
    for read in (0.011, 0.02, 0.03, 0.09):
      for v, last in ((0.10, -0.036), (0.10, -0.10), (0.08, -0.06), (0.05, -0.16)):
        for steeper in most:
          pull = ss.ACCELERATION_DUE_TO_GRAVITY * math.sin(math.atan(0.022 + steeper) - ss.LATE_PITCH_MIN)  # read 2.2 % too high
          car = {"v": v, "last": last, "pull": pull, "lag": 0.28, "wheels": lambda i, v, read=read: read}
          most[steeper] = max(most[steeper], self.way(0.0, **car)[0] - self.way(None, **car)[0])
    self.assertGreater(most[0.0], 0.08)
    self.assertLess(most[0.0], 0.10)
    self.assertGreater(most[0.01], 0.10)  # one more % would pass it

  def test_an_old_picture_makes_it_grow_at_stocks_rate_without_a_step(self):
    stop = Late(v=0.03, slows=False)
    stop.run(10)
    stop.s.late_hurry = True
    stop.run(1)
    stop.s.late_hurry = False  # one-way: a new picture changes nothing any more
    stop.run(9)
    self.assertEqual(self.hurries_from(stop, 20), 10)
    self.assertEqual(stop.s.late_now.hurry, "picture")
    self.assertAlmostEqual(stop.s.late_now.hurry_at, 11 * ss.DT)
    stop.run(40)  # past LATE_TIME: the first reason stays
    self.assertEqual(stop.s.late_now.hurry, "picture")
    self.assertAlmostEqual(stop.s.late_now.hurry_at, 11 * ss.DT)

  def test_an_old_picture_is_forgotten_with_the_stop(self):
    stop = Late()
    stop.run(3)
    stop.s.late_hurry = True
    stop.run(3)
    stop.s.late_hurry = False
    stop.step(stopping=False, stock=-0.05)
    stop.last = -0.05
    stop.drive()
    stop.step(stock=-0.07)
    self.assertAlmostEqual(stop.out[-1][1], -0.05 - ss.APPLY_JERK * ss.DT)

  def test_openpilot_that_takes_over_at_a_crawl_gets_todays_brake(self):
    for frames in (0, 1, 1000):  # active before the stop request, the last 0.6 m by wheels that hardly read
      with self.subTest(frames=frames):
        stop = Late(v=0.03, slows=False)
        stop.step(active=False, stopping=False, stock=0.0)
        self.assertEqual(stop.last, 0.0)
        for _ in range(frames):  # its wheels still read on from the rest
          stop.step(stopping=False, stock=-0.10)
        stop.step(stock=-0.12)
        self.assertTrue(stop.usual)
        self.assertIsNone(stop.s.late_now)

  def test_once_for_each_stop(self):
    stop = Late()
    stop.run(20)
    stop.step(stopping=False, stock=-0.05)
    self.assertEqual(stop.s.eased_stop.end, "released")
    for v in (0.06, 0.2, 0.6):  # one reading, however fast, is no drive
      stop.step(stopping=False, stock=-0.05, v=v)
      stop.v = 0.06
      stop.step(stock=-0.07)
      self.assertTrue(stop.usual, v)
    stop.last = -0.05
    stop.drive(way=0.4)
    stop.step(stock=-0.07)
    self.assertTrue(stop.usual)
    stop.last = -0.05
    stop.drive(way=0.6)  # a crawl step is enough: the next one is another stop
    stop.step(stock=-0.07)
    self.assertFalse(stop.usual)

  def test_rolling_under_a_stop_request_is_no_drive(self):
    stop = Late()
    stop.step(active=False, stopping=False, stock=0.0)
    stop.last, stop.slows = -0.05, False
    stop.run(200, v=0.2, stock=-0.06)  # 0.8 m
    stop.step(stopping=False, stock=-0.05)
    stop.step(stock=-0.07)
    self.assertTrue(stop.usual)
    self.assertIsNone(stop.s.late_now)

  def test_lost_stop_requests_and_noisy_wheels_do_not_begin_the_limit_again(self):
    stop = Late(v=0.098, last=-0.04, slows=False)
    eased = 0
    for i in range(200):
      lost = i % 25 == 24
      stop.step(stopping=not lost, v=0.101 if i % 25 in (23, 24) else 0.098)
      eased += not stop.usual and not lost
      if lost:
        stop.last = stop.stock = -0.04
    self.assertLessEqual(eased, 24)

  def test_the_drivers_brake_ends_it(self):
    stop = Late()
    stop.run(20)
    self.assertEqual(stop.step(active=False, stock=0.0), (True, 0.0))
    self.assertEqual(stop.s.eased_stop.end, "inactive")

  def test_the_record_of_a_stop(self):
    stop = Late(v=0.09, last=-0.10)
    stop.to_the_end()
    done = stop.s.eased_stop
    self.assertEqual((done.speed, done.brake, done.end), (0.09, -0.10, "done"))
    self.assertIsNone(stop.s.late_now)
    self.assertAlmostEqual(done.end_brake, STOP_ACCEL if stop.stock <= STOP_ACCEL else stop.stock, delta=0.03)
    way, v = 0.0, 0.09
    for _, request in stop.out:  # its own sum of the way this car went
      way += v * ss.DT
      v = max(0.02, v + request * ss.DT)
    self.assertAlmostEqual(done.way, way, delta=0.003)
    self.assertGreater(done.added, 0.0)
    self.assertLess(done.added, ss.LATE_ADDED)
    self.assertAlmostEqual(done.time, ss.DT * len(stop.out))


def decode_scc(dat: bytes) -> tuple[int, float]:
  """SCC_CONTROL (StopReq, aReqValue m/s^2): StopReq 184|1@0 is byte 23 bit 0."""
  return dat[23] & 1, scc_accel(dat)[0] / 100


class TestController(unittest.TestCase):
  """The Ioniq 9 controller (openpilot long, angle steering) through the panda's safety: what reaches the car."""

  def run_stop(self, enabled, patch_identity=False, brake_at=None, fcw_at=None, pitch=0.0, speed=0.30, plan=lambda i: None, slope=lambda i: True):
    loop = Loop(alpha_long=True)
    loop.set_speed(10.)
    for _ in range(10):
      loop.step()
    loop.engage()
    loop.CI.CC.smooth_stop.enabled = enabled
    if patch_identity:
      loop.CI.CC.smooth_stop.update = lambda active, stopping, accel, *a, **kw: (stopping, accel)
    car = Car(v=speed, a=-0.22)
    stock = -0.22
    out = []
    # a stop that is late from its first frame: it drove here
    for i in range(-200 if speed < 0.3 else 0, 400 if brake_at is None else brake_at + 5):  # the brake disengages (the panda then refuses engaged frames)
      stopping = i >= 50
      if stopping:
        stock = max(STOP_ACCEL, min(stock, 0.0) - STOCK_RATE * 0.01)
      # the wheels read on after the car rests
      loop.set_speed((max(car.v, 0.02) if speed < 0.3 else car.v) if stopping or (speed < 0.3 and i >= 0) else 0.31)
      brake = brake_at is not None and brake_at <= i < brake_at + 10
      loop.bench.values['TCS']['DriverBraking'] = int(brake)
      loop.rx()
      CC = structs.CarControl()
      CC.enabled = CC.longActive = True
      CC.orientationNED = [0.0, pitch, 0.0] if slope(i) else []
      loop.CI.CC.smooth_stop.late_plan = plan(i)
      CC.hudControl.setSpeed = 30 / 3.6
      CC.actuators.accel = stock
      CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
      if fcw_at is not None and i >= fcw_at:
        CC.hudControl.visualAlert = VisualAlert.fcw
      _, sends = loop.CI.apply(CC.as_reader(), loop.bench.t)
      for addr, dat, bus in sends:
        if addr == SCC_CONTROL:
          allowed = bool(loop.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
          self.assertTrue(allowed, (i, dat.hex()))
          out.append((i, bytes(dat)))
          if stopping and i % 2 == 0:
            car.step(decode_scc(dat)[1])
    return out, loop

  def test_off_sends_exactly_what_stock_sends(self):
    off, _ = self.run_stop(enabled=False)
    stock, _ = self.run_stop(enabled=True, patch_identity=True)
    self.assertEqual(off, stock)
    self.assertTrue(any(decode_scc(d)[0] for _, d in off))  # the stock stop raised StopReq

  def test_on_holds_stopreq_until_rest_and_the_panda_takes_every_frame(self):
    frames, loop = self.run_stop(enabled=True)
    on = [(i, *decode_scc(d)) for i, d in frames]
    first = next(r for r in on if r[1])
    self.assertGreater(first[0], 50 + 20)  # well after stock's first StopReq frame (50)
    self.assertEqual(loop.CI.CC.smooth_stop.reason, "handoff")
    glide = [r for r in on if 50 <= r[0] < first[0]]
    self.assertTrue(all(-0.3 < a <= 0.0 for _, _, a in glide))
    self.assertGreater(first[2], -0.2)  # handed over on light braking
    self.assertLess(on[-1][2], -1.5)  # then firm hold

  def test_driver_brake_sends_zero_on_that_frame(self):
    frames, loop = self.run_stop(enabled=True, brake_at=90)
    by = dict(frames)
    self.assertEqual(decode_scc(by[88])[0], 0)
    self.assertLess(decode_scc(by[88])[1], 0.0)  # gliding just before
    self.assertEqual(scc_accel(by[90]), (0, 0))  # exactly zero on the first brake frame
    self.assertEqual(loop.CI.CC.smooth_stop.phase, Phase.idle)

  def test_a_late_stop_is_eased_on_the_wire_and_a_doubt_puts_stocks_bytes_back(self):
    stock, _ = self.run_stop(enabled=True, patch_identity=True, speed=0.09, pitch=LEVEL)
    for name, kw in (("no word", {}), ("slope not known", {"plan": lambda i: 0.0, "slope": lambda i: False}),
                     ("switched off", {"plan": lambda i: 0.0, "enabled": False})):
      with self.subTest(name):
        self.assertEqual(self.run_stop(**{"enabled": True, "speed": 0.09, "pitch": LEVEL, **kw})[0], stock)
    eased, loop = self.run_stop(enabled=True, speed=0.09, pitch=LEVEL, plan=lambda i: 0.0)
    both = [(i, decode_scc(a), decode_scc(b)) for (i, a), (_, b) in zip(stock, eased, strict=True) if i >= 50]
    self.assertTrue(all(a[0] == b[0] == 1 for _, a, b in both))  # the stop bit as stock
    self.assertTrue(all(a[1] <= b[1] <= 0.0 for _, a, b in both))
    self.assertGreater(max(b[1] - a[1] for _, a, b in both), 0.2)
    self.assertEqual(eased[-1], stock[-1])
    self.assertEqual(loop.CI.CC.smooth_stop.eased_stop.end, "done")
    for k in (60, 61, 80):
      with self.subTest(doubt=k):
        frames, loop = self.run_stop(enabled=True, speed=0.09, pitch=LEVEL, plan=lambda i, k=k: 0.0 if i < k else None)
        self.assertEqual(loop.CI.CC.smooth_stop.eased_stop.end, "doubt")
        # aReqRaw, which the brakes follow, is stock's from that very frame; aReqValue trails it by the one message it always does
        self.assertEqual([scc_accel(a)[1] for i, a in frames if i >= k], [scc_accel(a)[1] for i, a in stock if i >= k])
        self.assertEqual([a for i, a in frames if i >= k + 3], [a for i, a in stock if i >= k + 3])
    frames, loop = self.run_stop(enabled=True, speed=0.09, pitch=LEVEL, plan=lambda i: 0.0, slope=lambda i: i < 60)
    self.assertEqual(loop.CI.CC.smooth_stop.eased_stop.end, "slope_unknown")
    self.assertEqual([scc_accel(a)[1] for i, a in frames if i >= 60], [scc_accel(a)[1] for i, a in stock if i >= 60])

  def test_uphill_starts_hold_earlier_on_the_wire(self):
    flat, _ = self.run_stop(enabled=True)
    uphill, _ = self.run_stop(enabled=True, pitch=0.08)
    flat_edge = next((i, a) for i, d in flat for stop, a in [decode_scc(d)] if stop)
    uphill_edge = next((i, a) for i, d in uphill for stop, a in [decode_scc(d)] if stop)
    self.assertLess(uphill_edge[0], flat_edge[0])
    self.assertLess(uphill_edge[1], flat_edge[1])
    partial, _ = self.run_stop(enabled=True, pitch=math.atan(0.045))  # half the share: in between
    partial_edge = next((i, a) for i, d in partial for stop, a in [decode_scc(d)] if stop)
    self.assertLess(partial_edge[1], flat_edge[1])
    self.assertLess(uphill_edge[1], partial_edge[1])
    self.assertLessEqual(uphill_edge[0], partial_edge[0])
    self.assertLessEqual(partial_edge[0], flat_edge[0])

  def test_fcw_on_the_hud_ends_the_glide_on_the_wire(self):
    frames, loop = self.run_stop(enabled=True, fcw_at=80)
    by = dict(frames)
    self.assertEqual(decode_scc(by[78])[0], 0)
    self.assertEqual(decode_scc(by[80])[0], 1)
    self.assertEqual(loop.CI.CC.smooth_stop.reason, "fallback_fcw")

  def test_car_output_reports_what_scc_control_carries(self):
    loop = Loop(alpha_long=True)
    loop.set_speed(10.)
    for _ in range(10):
      loop.step()
    loop.engage()
    car = Car(v=0.30, a=-0.22)
    stock = -0.22
    seen, lighter = 0, 0.0
    for i in range(160):
      stopping = i >= 50
      if stopping:
        stock = max(STOP_ACCEL, min(stock, 0.0) - STOCK_RATE * 0.01)
      loop.set_speed(car.v if stopping else 0.31)
      loop.rx()
      CC = structs.CarControl()
      CC.enabled = CC.longActive = True
      CC.hudControl.setSpeed = 30 / 3.6
      CC.actuators.accel = stock
      CC.actuators.longControlState = LongCtrlState.stopping if stopping else LongCtrlState.pid
      actuators, sends = loop.CI.apply(CC.as_reader(), loop.bench.t)
      scc = [dat for addr, dat, _ in sends if addr == SCC_CONTROL]
      if scc:
        if stopping:
          car.step(decode_scc(scc[0])[1])
        if loop.CI.CC.smooth_stop.phase == Phase.glide:
          seen += 1
          self.assertAlmostEqual(actuators.accel, loop.CI.CC.smooth_stop.value)
          self.assertAlmostEqual(actuators.accel, decode_scc(scc[0])[1], delta=0.011)  # 0.01 m/s^2 on the wire
          lighter = max(lighter, actuators.accel - stock)
    self.assertGreater(seen, 20)
    self.assertGreater(lighter, 0.3)  # carOutput is not the stronger stock ramp


class TestSwitch(unittest.TestCase):
  def test_default_on(self):
    self.assertTrue(SmoothStop().enabled)

  def test_carcontroller_builds_one(self):
    loop = Loop(alpha_long=True)
    self.assertIsInstance(loop.CI.CC.smooth_stop, SmoothStop)
    with mock.patch.object(loop.CI.CC.smooth_stop, "update", wraps=loop.CI.CC.smooth_stop.update) as up:
      loop.step()
      loop.step()
      self.assertGreaterEqual(up.call_count, 1)


if __name__ == "__main__":
  unittest.main()
