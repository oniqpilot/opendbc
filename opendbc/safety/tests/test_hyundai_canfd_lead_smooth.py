import random
import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.hyundaicanfd import _field, _set_field, cluster_warning, create_ccnc_copy, create_cluster_cars, hkg_can_fd_checksum
from opendbc.car.hyundai.lead_smooth import LeadSmooth
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py

BUS = SimpleNamespace(ECAN=0, CAM=2)
MODE = CarParams.SafetyModel.hyundaiCanfd
ANGLE = HyundaiSafetyFlags.CAMERA_SCC | HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CANFD_ANGLE_STEERING | HyundaiSafetyFlags.LONG
CARS = HyundaiSafetyFlags.CANFD_CLUSTER_CARS
SMOOTH = ALTERNATIVE_EXPERIENCE.HYUNDAI_CANFD_LEAD_SMOOTH
SHOW, HOLD = 11, 19  # frames at 50 ms: shown 0.5 s after the first, gone 1.0 s after the last
PERIOD = 50_000
COPY_MAX_AGE = 100_000  # HYUNDAI_CLUSTER_COPY_MAX_AGE_US
NONE = (0, 2046, 0)

LEAD, DISTANCE, LATERAL = (64, 5), (69, 11), (80, 7)
DISTANCE_LEAD = (184, 5)
ALERTS_2, ALERTS_5 = (134, 5), (152, 5)
# every field of the two frames that makes the cluster show the camera's lead as it is, with one bit at each end of it
WARN_161 = [(24, 3), (27, 3), (42, 3), (51, 3), (54, 3), (57, 3), (60, 3), (128, 6), (139, 5), (144, 8), (160, 4), (164, 4), (168, 4), (172, 3), (240, 3)]
WARN_162 = [(52, 3), (213, 39)]


def frame(addr, fields, counter=0, base=b"\0" * 32):
  dat = bytearray(base)
  dat[2] = counter
  for field, value in fields.items():
    _set_field(dat, field, value)
  dat[:2] = hkg_can_fd_checksum(addr, None, dat).to_bytes(2, "little")
  return bytes(dat)


class Bench:
  """The camera's two cluster frames every 50 ms, openpilot's plain 0x162 that keeps the panda's replacement going"""
  def __init__(self, alt=SMOOTH, param=ANGLE | CARS):
    self.safety = libsafety_py.libsafety
    self.safety.set_alternative_experience(alt)
    self.init_error = self.safety.set_safety_hooks(MODE, param)
    self.safety.init_tests()
    self.t = 1_000_000
    self.safety.set_timer(self.t)
    self.n = 0
    self.arm()

  def rx(self, addr, dat, bus=2):
    out = libsafety_py.ffi.new("CANPacket_t *")
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    self.safety.safety_fwd_hook(bus, addr)
    self.safety.safety_rx_hook(msg)
    return bytes(out.data[0:32]) if self.safety.safety_rx_tx_hook(msg, out) else None

  def tx(self, addr, dat):
    return self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, 0, dat))

  def arm(self):
    """the first camera frame goes through as it is; openpilot's copy of it starts the replacement"""
    self.step(lead=0)

  def step(self, lead=0, distance=400, lateral=5, warn=None, fault=None, cluster=True, dt=PERIOD, base=b"\0" * 32):
    self.t += dt
    self.n += 1
    self.safety.set_timer(self.t & 0xFFFFFFFF)
    if cluster:
      self.cam = frame(0x161, {DISTANCE_LEAD: lead, **(warn or {})}, self.n & 0xFF)
      self.rx(0x161, self.cam)
    d, y = (distance, lateral) if lead else NONE[1:]
    self.cars = frame(0x162, {**(fault or {}), LEAD: lead, DISTANCE: d, LATERAL: y}, self.n & 0xFF, base)
    out = self.rx(0x162, self.cars)
    assert self.tx(0x162, create_cluster_cars(BUS, self.cars).dat)
    self.out = out
    return None if out is None else (_field(out, LEAD), _field(out, DISTANCE), _field(out, LATERAL))

  def copy(self, code):
    """openpilot's 0x161 copy with this lead"""
    return self.tx(0x161, create_ccnc_copy(BUS, self.cam, False, False, None, False, lead_code=code).dat)


class TestLeadSmooth(unittest.TestCase):
  def test_new_lead_shows_after_half_a_second(self):
    for code, glyph in ((1, 3), (2, 4)):
      b = Bench()
      for i in range(1, SHOW + 5):
        want = NONE if i < SHOW else (glyph, 400, 5)
        self.assertEqual(b.step(lead=code), want, i)
        self.assertEqual(hkg_can_fd_checksum(0x162, None, bytearray(b.out)), int.from_bytes(b.out[:2], "little"))

  def test_lost_lead_stays_for_a_second(self):
    b = Bench()
    for _ in range(SHOW):
      b.step(lead=2)
    b.step(lead=1, distance=333, lateral=77)
    for i in range(1, HOLD + 5):
      self.assertEqual(b.step(), (3, 333, 77) if i <= HOLD else NONE, i)
    self.assertEqual(b.step(lead=2), NONE)  # gone: a new lead waits again

  def test_times_not_frames(self):
    # the camera's frames come faster or slower: still 0.5 s and 1.0 s
    for dt in (20_000, 40_000, 50_000, 100_000, 125_000):
      b = Bench()
      shown = [b.step(lead=2, dt=dt)[0] == 4 for _ in range(-(-500_000 // dt) + 1)]
      self.assertEqual([False] * (len(shown) - 1) + [True], shown, dt)
      held = [b.step(dt=dt)[0] == 4 for _ in range(-(-1_000_000 // dt))]
      self.assertEqual([True] * (len(held) - 1) + [False], held, dt)

  def test_warning_starts_the_time_over(self):
    b = Bench()
    for _ in range(8):
      b.step(lead=2)
    b.step(fault={WARN_162[1]: 1})   # gone with a fault
    for i in range(1, SHOW + 1):
      self.assertEqual(b.step(lead=2)[0], 4 if i == SHOW else 0, i)

  def test_times_across_the_timer_wrap(self):
    for before in range(PERIOD // 2, (SHOW + HOLD + 2) * PERIOD, PERIOD):  # the 32-bit microsecond timer turns over anywhere in it
      b = Bench()
      b.t = 2**32 - before
      b.arm()
      self.assertEqual([0] * (SHOW - 1) + [4], [b.step(lead=2)[0] for _ in range(SHOW)], before)
      self.assertEqual([4] * HOLD + [0], [b.step()[0] for _ in range(HOLD + 1)], before)

  def test_a_whole_turn_of_the_timer_is_a_gap(self):
    b = Bench()
    b.step(lead=2)
    # the next frame at the same microsecond count 71.6 minutes later: only the 1 Hz tick tells
    b.safety.safety_tick()
    b.safety.safety_tick()
    self.assertIsNone(b.step(lead=2), "the replacement stopped, the camera's own goes through")
    self.assertEqual(4, b.step(lead=2)[0], "as the camera shows it, not 0.5 s after its first frame")

  def test_host_copies_after_a_corrupt_frame(self):
    # the panda starts over on a corrupt 0x162, which openpilot never sees: only the missing frame tells it
    for lost in (1, 2):
      b, host = Bench(), LeadSmooth(True)
      self.set_speed(b, 5.)

      def pair(lead, corrupt=False, b=b, host=host):
        b.t += PERIOD
        b.safety.set_timer(b.t)
        b.cam, d = frame(0x161, {DISTANCE_LEAD: lead}, 0), 400 if lead else 2046
        b.rx(0x161, b.cam)
        dat = bytearray(frame(0x162, {LEAD: lead, DISTANCE: d}, 0))
        dat[0] ^= corrupt
        b.rx(0x162, bytes(dat))
        if not corrupt:
          b.tx(0x162, create_cluster_cars(BUS, bytes(dat)).dat)
        now = b.t * 1000
        host.update(*(((), (), ()) if corrupt else ((lead,), (d / 10,), (now,))), 5., False, now)
        return b.copy(host.code)
      self.assertTrue(all(pair(2) for _ in range(SHOW + 5)))
      self.assertEqual(2, host.code)
      for _ in range(lost):
        pair(2, corrupt=True)
      self.assertEqual([True] * 4, [pair(0) for _ in range(4)], lost)

  def test_flicker_does_not_blink(self):
    b = Bench()
    for _ in range(SHOW):
      b.step(lead=2)
    rng = random.Random(1)
    for _ in range(40):
      for _ in range(rng.randint(1, HOLD)):
        self.assertEqual(b.step()[0], 4)
      for _ in range(rng.randint(1, 8)):
        self.assertEqual(b.step(lead=2)[0], 4)
    b = Bench()
    for _ in range(40):  # and a lead that only comes for a moment never shows
      for _ in range(rng.randint(1, SHOW - 1)):
        self.assertEqual(b.step(lead=2), NONE)
      self.assertEqual(b.step(), NONE)

  def test_near_lead_shows_at_once(self):
    self.assertEqual(Bench().step(lead=2, distance=149), (4, 149, 5))
    self.assertEqual(Bench().step(lead=2, distance=150), NONE)
    self.assertEqual(Bench().step(lead=2, distance=0), (4, 0, 5))

  def test_one_second_of_travel_is_near(self):
    for distance, shown in ((299, True), (300, False), (301, False)):
      b = Bench()
      self.set_speed(b, 30.)
      self.assertEqual(b.step(lead=2, distance=distance)[0], 4 if shown else 0, distance)

  @staticmethod
  def set_speed(b, ms):
    raw = round(ms * 3.6 / 0.03125)
    for i in range(6):
      dat = bytearray(b"\0" * 8 + raw.to_bytes(2, "little") * 4 + b"\0" * 8)
      dat[2] = i
      dat[:2] = hkg_can_fd_checksum(0xa0, None, dat).to_bytes(2, "little")
      b.rx(0xa0, bytes(dat), 0)

  def test_warning_shows_the_camera_at_once(self):
    cases = [("warn", f, v) for f in WARN_161 for v in (1, 1 << (f[1] - 1))] + [("fault", f, v) for f in WARN_162 for v in (1, 1 << (f[1] - 1))]
    cases += [("fault", (213 + i, 1), 1) for i in range(39)]
    cases += [("warn", ALERTS_2, v) for v in range(2, 32)] + [("warn", ALERTS_5, v) for v in range(1, 32) if v != 5]
    for kind, field, value in cases:
      with self.subTest(kind=kind, field=field, value=value):
        b = Bench()
        self.assertEqual(b.step(lead=2), NONE)
        self.assertEqual(b.step(lead=2, **{kind: {field: value}}), (4, 400, 5))  # a hidden lead appears
        for _ in range(3):
          self.assertEqual(b.step(lead=2), (4, 400, 5))                         # and stays after the warning
        self.assertEqual(b.step(), (4, 400, 5))
        self.assertEqual(b.step(**{kind: {field: value}}), NONE)                 # a held one goes
        self.assertEqual(b.step(), NONE)
        self.assertEqual(b.out, create_cluster_cars(BUS, b.cars).dat)

  def test_prompts_about_the_cameras_own_cruise_are_no_warning(self):
    for warn in ({ALERTS_2: 1}, {ALERTS_5: 5}, {ALERTS_2: 1, ALERTS_5: 5}):
      b = Bench()
      for i in range(1, SHOW + 1):
        self.assertEqual(b.step(lead=2, warn=warn)[0], 4 if i == SHOW else 0)
      self.assertEqual(b.step(warn=warn)[0], 4)

  def test_bits_beside_the_faults_are_none(self):
    for field in ((48, 4), (55, 9), (205, 8), (252, 4)):  # speed limit weather, zeros, the rear right car's lateral
      b = Bench()
      self.assertEqual(b.step(lead=2, fault={field: (1 << field[1]) - 1}), NONE, field)

  def test_frames_that_stop_start_over(self):
    b = Bench()
    b.step(lead=2)
    self.assertEqual(b.step(lead=2, dt=149_999), NONE)
    # at 150 ms the replacement has lapsed: the camera's own frame goes to the car, and the next one shows its lead
    self.assertIsNone(b.step(lead=2, dt=150_000))
    self.assertEqual(b.step(lead=2), (4, 400, 5))

  def test_stale_or_bad_cluster_frame_shows_the_camera(self):
    b = Bench()
    b.step(lead=2)
    self.assertEqual(b.step(lead=2, cluster=False), NONE)
    self.assertEqual(b.step(lead=2, cluster=False), NONE)
    self.assertEqual(b.step(lead=2, cluster=False), (4, 400, 5))  # 150 ms without a 0x161: a warning could be missed
    b = Bench()
    b.step(lead=2)
    b.rx(0x161, b.cam[:-1] + bytes([b.cam[-1] ^ 1]))
    self.assertEqual(b.step(lead=2, cluster=False), (4, 400, 5))

  def test_bad_cars_frame_starts_over(self):
    b = Bench()
    b.step(lead=2)
    self.assertIsNone(b.rx(0x162, b.cars[:-1] + bytes([b.cars[-1] ^ 1])))
    self.assertFalse(b.copy(4))
    self.assertIsNone(b.step(lead=2))
    self.assertEqual(b.step(lead=2), (4, 400, 5))

  def test_everything_else_is_the_cameras(self):
    rng = random.Random(3)
    for alt in (0, SMOOTH):
      b = Bench(alt)
      for i in range(300):
        base = bytearray(rng.randbytes(32))
        base[6] &= 0x8F
        base[26] &= 0x1F
        base[27:32] = bytes([0, 0, 0, 0, base[31] & 0xF0])
        b.step(lead=rng.choice((0, 0, 1, 2)), base=bytes(base))
        plain = create_cluster_cars(BUS, b.cars).dat
        if alt == 0:
          self.assertEqual(b.out, plain)
        else:
          changed = int.from_bytes(b.out[2:], "little") ^ int.from_bytes(plain[2:], "little")
          self.assertEqual(changed & ~(((1 << 23) - 1) << (64 - 16)), 0, i)

  def test_cluster_copy_lead(self):
    b = Bench()
    b.step(lead=2)          # hidden
    self.assertTrue(b.copy(0))
    b.step(lead=2)
    self.assertTrue(b.copy(2))  # the camera's own always goes
    b.step(lead=2)
    self.assertFalse(b.copy(1))
    for _ in range(SHOW):
      b.step(lead=2)
    self.assertFalse(b.copy(0))
    b.step()
    self.assertTrue(b.copy(2))
    for _ in range(HOLD - 1):
      b.step()
    b.step()                # let go: one frame of grace for a copy built before openpilot read this 0x162
    self.assertTrue(b.copy(2))
    b.step()
    self.assertFalse(b.copy(2))
    self.assertTrue(b.copy(0))

  def test_cluster_copy_lead_needs_recent_frames_and_no_warning(self):
    b = Bench()
    b.step(lead=2)
    b.t += PERIOD
    b.safety.set_timer(b.t)
    b.cam = frame(0x161, {DISTANCE_LEAD: 2, WARN_161[0]: 1})
    b.rx(0x161, b.cam)
    self.assertFalse(b.copy(0))
    self.assertTrue(b.copy(2))
    for age, ok in ((149_999, True), (150_000, False)):
      b = Bench()
      b.step(lead=2)
      b.t += age
      b.safety.set_timer(b.t)
      b.cam = frame(0x161, {DISTANCE_LEAD: 2})
      b.rx(0x161, b.cam)
      self.assertEqual(b.copy(0), ok, age)
    b = Bench()
    b.step(lead=2)
    b.cam = frame(0x161, {DISTANCE_LEAD: 2, (189, 3): 5})
    b.rx(0x161, b.cam)
    changed = frame(0x161, {(189, 3): 1}, base=b.cam)
    self.assertFalse(b.tx(0x161, changed))  # DISTANCE_CAR beside it in the byte stays the camera's

  def test_off_without_the_opt_in(self):
    for alt, param in ((0, ANGLE | CARS), (256, ANGLE | CARS), (SMOOTH, ANGLE)):
      safety = libsafety_py.libsafety
      safety.set_alternative_experience(alt)
      safety.set_safety_hooks(MODE, param)
      if param & CARS:
        b = Bench(alt, param)
        self.assertEqual(b.step(lead=2), (4, 400, 5))
        self.assertEqual(b.step(), NONE)
        self.assertFalse(b.copy(2))
        self.assertTrue(b.copy(0))
      else:
        cam = frame(0x161, {DISTANCE_LEAD: 2})
        safety.set_timer(10)
        safety.safety_rx_tx_hook(libsafety_py.make_CANPacket(0x161, 2, cam), libsafety_py.ffi.new("CANPacket_t *"))
        self.assertFalse(safety.safety_tx_hook(libsafety_py.make_CANPacket(0x161, 0, create_ccnc_copy(BUS, cam, False, False, None, False, lead_code=0).dat)))

  def test_host_copy_is_never_refused(self):
    """Openpilot's own smoother beside the panda's over a random lead, warnings, faults, stalls and late batches. The camera's two
    frames come in either order and disagree for a frame at a change, and openpilot may act between them."""
    refused = smoothed = copies = 0
    for seed in range(60):
      rng = random.Random(seed)
      b, host = Bench(), LeadSmooth(True)
      v = rng.choice((0., 5., 14., 30.))
      self.set_speed(b, v)
      cars, cars161, cluster_ns, cam_t, lead, dist, clock = [], 0, b.t * 1000, b.t, 0, 400, 0
      for i in range(400):
        if rng.random() < .15:
          lead = rng.choice((0, 1, 2))
        dist = rng.choice((100, 144, 149, 151, 200, 299, 301, 450, 900))
        warn = {rng.choice(WARN_161): 1} if rng.random() < .03 else {ALERTS_5: 5} if rng.random() < .3 else {}
        fault = {WARN_162[1]: 1} if rng.random() < .01 else {}
        b.t += rng.choice((90_000, 200_000)) if rng.random() < .01 else PERIOD - 5000 + rng.randint(-2000, 2000)
        late = rng.random() < .1
        order = [0x161, 0x162] if rng.random() < .8 else [0x162, 0x161]
        for addr in order:
          b.t += 2500
          clock = max(clock, b.t * 1000 + rng.randint(0, 12_000_000))  # openpilot's own clock, behind by a batch
          b.safety.set_timer(b.t)
          if addr == 0x161:
            b.cam = frame(0x161, {DISTANCE_LEAD: lead, **warn}, i & 0xFF)
            b.rx(0x161, b.cam)
            cam_t = b.t
            cars161 += 1
            cluster_ns = clock
          else:
            d, y = (dist, 5) if lead else NONE[1:]
            b.cars = frame(0x162, {**fault, LEAD: lead, DISTANCE: d, LATERAL: y}, i & 0xFF)
            b.rx(0x162, b.cars)
            b.tx(0x162, create_cluster_cars(BUS, b.cars).dat)
            cars.append((lead, d / 10, clock))
          if late or (addr == order[0] and rng.random() < .5):
            continue  # both frames reach openpilot together, or with the next ones
          codes, dists, times = zip(*cars, strict=True) if cars else ((), (), ())
          host.update(codes, dists, times, v, cars161 > 1 or cluster_warning(b.cam, b.cars), cluster_ns)
          if cars161:
            ok = b.copy(host.code)
            copies += 1
            # a camera frame past the copy's age limit is refused whatever its lead, as without the smoothing
            refused += not ok and b.t - cam_t < COPY_MAX_AGE
            smoothed += host.code is not None and host.code != _field(b.cam, DISTANCE_LEAD)
          cars, cars161 = [], 0
    self.assertGreater(copies, 15000)
    self.assertGreater(smoothed, 1000)
    self.assertEqual(refused, 0)


if __name__ == "__main__":
  unittest.main()
