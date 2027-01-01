"""Lost and refused LFA_ALT (0xCB) commands, in a closed loop: the car port, the panda's safety code, a wheel that follows the
commands the panda let through, and the panda's echoes back into the car port, late as on the car.

2026-12-22 (route 0000001e seg 14): one command lost before the panda, and every one after it was refused for 4 s.
"""
import math
import random
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.angle_echo import AngleEcho
from opendbc.car.hyundai.steer_release import LIGHT_HAND_FRAMES, SETTLED_FRAMES
from opendbc.car.hyundai.tests.test_hyundai_ioniq9_controller import CAM, KPH, LFA_ALT, MDPS, Loop, lfa_alt_fields, mdps_lv2
from opendbc.car.hyundai.values import CarControllerParams
from opendbc.safety.tests.libsafety import libsafety_py


# the car: 0.516 s after the last command it got, the MDPS reports level 1 and MDPS_ADAS_AciFltSig_Lv2 = 2, in all four of the
# 2026-12-19..22 lock-outs that long, and the camera sets its FCA / LSS / LCA / DAS faults 0.16-0.21 s after that
MDPS_TIMEOUT_FRAMES = 51


class LossyLoop(Loop):
  """Loop with a wheel that lags (20 ms dead time, 60 ms) and commands that get lost. Echoes arrive 1-3 frames late (the car:
  6 ms median, 28 ms at most)."""

  def __init__(self, kph, seed=0):
    super().__init__(alpha_long=True)
    self.follow_angle = False
    self.rng = random.Random(seed)
    self.now = 0
    self.late: list[tuple[int, CanData]] = []
    self.echo_lost = lambda refused: False
    self.refuse = lambda level: False  # the panda refuses this command, whatever its angle
    self.wheel = 0.
    self.dead: list[float] = [0., 0.]
    self.cmd = 0.
    self.torque = 0.  # the driver's
    self.levels = [1, 1]  # the level the MDPS reports: the last command's that reached it, 2 frames later
    self.unheard = 0  # frames since a command, of any level, reached the MDPS
    self.copies_refused = 0
    self.driver_wheel = None  # the driver holds the wheel at this angle
    self.log: list[tuple] = []  # per frame: (command, level, verdict: 1 sent, 0 refused, -1 lost, measured, request, steerFaultTemporary)
    update = self.CI.update

    def with_echoes(batches):
      due = [f for at, f in self.late if at <= self.now]
      self.late = [(at, f) for at, f in self.late if at > self.now]
      return update([*batches, (self.bench.t, due)] if due else batches)
    self.CI.update = with_echoes
    self.set_speed(kph * KPH)
    for _ in range(10):
      self.frame(0., steer=False)
    self.engage()
    for _ in range(130):
      self.frame(0.)

  def frame(self, request, lose=False, steer=True):
    self.now += 1
    self.dead.append(self.cmd)
    self.wheel += (self.dead.pop(0) - self.wheel) * 0.01 / 0.06
    if self.driver_wheel is not None:
      self.wheel = self.driver_wheel
    self.bench.values['MDPS']['MDPS_EstStrAnglVal'] = round(self.wheel, 1)
    self.bench.values['MDPS']['MDPS_StrTqSnsrVal'] = self.torque
    self.unheard += 1
    timeout = self.unheard > MDPS_TIMEOUT_FRAMES
    self.bench.values['MDPS']['MDPS_ADASAciActvSta_Lv2'] = 1 if timeout else self.levels.pop(0)
    self.bench.values['MDPS']['MDPS_ADAS_AciFltSig_Lv2'] = 2 if timeout else 0
    if not timeout:
      self.levels.append(self.levels[-1])
    self.rx()
    CC = structs.CarControl()
    CC.enabled = steer
    CC.latActive = steer and not self.cs.steerFaultTemporary  # as controlsd
    CC.actuators.steeringAngleDeg = float(request)
    self.actuators, sends = self.CI.apply(CC.as_reader(), self.bench.t)
    for addr, dat, bus in sends:
      if addr == LFA_ALT:
        f, verdict = lfa_alt_fields(dat), -1
      if lose and bus == 0:  # pandad drops the whole bus write
        continue
      ok = not (addr == LFA_ALT and self.refuse(f['lvl2'])) and bool(self.lib.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      if addr == LFA_ALT:
        verdict = int(ok)
        if ok:
          self.unheard = 0
          self.levels[-1] = f['lvl2']
        if ok and f['lvl2'] == 2:
          self.cmd = f['angle'] / 10
        if not self.echo_lost(not ok):
          at = max(self.now + self.rng.choice((1, 1, 1, 2, 3)), max((a for a, _ in self.late), default=0))  # never overtaking
          self.late.append((at, CanData(addr, bytes(dat), bus + (128 if ok else 192))))
      if (addr, bus) == (MDPS, CAM):
        self.camera += [('copy', bytes(dat))] if ok else []
        self.copies_refused += not ok
    self.log.append((f['angle'] / 10, f['lvl2'], verdict, round(self.wheel, 1), request, self.cs.steerFaultTemporary))
    return self.log[-1]


def lane_change(kph, i, lat_accel=1.0, period=4.0):
  """the request of a lane change that starts at frame 0: one sine period of lateral accel"""
  v = max(kph * KPH, 3.)
  if not 0 <= i < period * 100:
    return 0.
  curvature = lat_accel * math.sin(2 * math.pi * i / (period * 100)) / v ** 2
  return max(-90., min(90., math.degrees(curvature * 16.02 * 3.13 * (1 + 0.00053587 * v ** 2))))


def turn(kph, i, lat_accel=2.0):
  """the request of a turn: a second in, held"""
  v = max(kph * KPH, 3.)
  curvature = lat_accel * min(1., max(0., i / 100)) / v ** 2
  return max(-120., min(120., math.degrees(curvature * 16.02 * 3.13 * (1 + 0.00053587 * v ** 2))))


def longest_without_steering(log):
  """frames in a row without a steering command that reached the car"""
  worst = run = 0
  for _, level, verdict, *_ in log:
    run = 0 if verdict == 1 and level == 2 else run + 1
    worst = max(worst, run)
  return worst


class TestLostCommands(unittest.TestCase):
  SPEEDS = (5, 20, 46, 80, 120)

  def drive(self, kph, request, lost, frames=330, seed=0):
    loop = LossyLoop(kph, seed)
    loop.log.clear()
    for i in range(frames):
      loop.frame(request(kph, i), lose=i in lost)
    return loop

  def check(self, request):
    for kph in self.SPEEDS:
      clean = self.drive(kph, request, ())
      assert all(verdict == 1 for _, _, verdict, *_ in clean.log)
      for burst, at in ((1, 20), (1, 150), (2, 60), (3, 40), (8, 60), (25, 30)):
        with self.subTest(kph=kph, burst=burst, at=at):
          lossy = self.drive(kph, request, range(at, at + burst), seed=at)
          # the losses, then: refused until the echo is back (3 frames at most) and the restart's
          assert longest_without_steering(lossy.log) <= burst + 5, longest_without_steering(lossy.log)
          # the wheel follows again: 1 s after the losses it is where it would have been
          for a, b in zip(clean.log[at + burst + 100:], lossy.log[at + burst + 100:], strict=True):
            assert abs(a[3] - b[3]) <= max(1., 0.1 * abs(a[3])), (a, b)

  def test_lane_change(self):
    self.check(lane_change)

  def test_turn(self):
    self.check(turn)

  def test_restart_has_no_step(self):
    """The first command the panda takes after a refusal is the measured angle of this frame or the last, and it leaves it no faster than the panda allows."""
    for kph in (34, 46, 80, 120):
      log = self.drive(kph, turn, range(60, 64), seed=3).log
      refused = [i for i, r in enumerate(log) if r[2] == 0]
      assert refused, kph
      first = next(i for i in range(refused[0], len(log)) if log[i][2] == 1)
      assert log[first][1] == 2 and min(abs(log[first][0] - log[first - n][3]) for n in (0, 1)) <= 0.11, (kph, log[first])
      steps = [abs(b[0] - a[0]) for a, b in zip(log[first:first + 40], log[first + 1:first + 41], strict=True)]
      normal = max(abs(b[0] - a[0]) for a, b in zip(log[:59], log[1:60], strict=True))
      assert 0 < max(steps) <= 1.5 * normal + 0.11, (kph, max(steps), normal)

  def test_refusals_whatever_the_angle(self):
    """A run of refusals that has nothing to do with the angle: steering again as soon as it ends, from the measured angle. Past half a second the
    MDPS has let go: once it has been clear and the hand light (steer_release.py)."""
    for kph, request, n in ((46, 5., 6), (20, 20., 8), (46, 5., 100)):
      loop = LossyLoop(kph)
      loop.log.clear()
      back = n + 1 if n < MDPS_TIMEOUT_FRAMES else MDPS_TIMEOUT_FRAMES + 5 + SETTLED_FRAMES + LIGHT_HAND_FRAMES + CarControllerParams.START_AGREE_FRAMES
      for i in range(back + 60):
        loop.refuse = lambda level, i=i, n=n: level == 2 and i < n
        loop.frame(request)
      assert longest_without_steering(loop.log) <= back, (kph, n)
      assert abs(loop.log[-1][3] - request) < 1.

  def test_refused_until_the_mdps_lets_go(self):
    """Steering refused for 4 s: the MDPS lets go after half a second, hears the level 1 that follows and clears, and so once more. It is never stuck,
    and after the second time it is not asked until the driver engages anew."""
    loop = LossyLoop(46)
    loop.log.clear()
    for i in range(500):
      loop.refuse = lambda level, i=i: level == 2 and i < 400
      loop.frame(5.)
      assert not loop.cs.steerFaultPermanent
      assert not loop.CI.CS.steer_release.fault or loop.CI.CS.steer_release.unasked_frames < 50
    assert sum(b[5] and not a[5] for a, b in zip(loop.log, loop.log[1:], strict=False)) == 2
    for _ in range(300):
      assert loop.frame(5.)[1] == 1
    loop.frame(5., steer=False)
    for _ in range(100):
      loop.frame(5.)
    assert loop.log[-1][1:3] == (2, 1)
    assert abs(loop.log[-1][3] - 5.) < 1.

  def test_wheel_turning_fast(self):
    """The driver turns the wheel faster than the panda's step: the restart isn't always a step behind it."""
    loop = LossyLoop(110)
    loop.torque = 400.
    loop.driver_wheel = 12.
    for _ in range(100):
      loop.frame(12.)
    loop.log.clear()
    for i in range(80):
      loop.driver_wheel -= 0.3  # the panda's step is 0.2
      loop.frame(max(0., 12. - i * 0.16), lose=10 <= i < 14)
    assert any(r[2] == 0 for r in loop.log)
    assert longest_without_steering(loop.log) <= 4 + 5, longest_without_steering(loop.log)

  def test_wheel_returning_fast(self):
    """The review's case: 110 km/h, the wheel returns by 60 deg/s, three times the panda's step, through a loss. The restart's
    angle is behind such a wheel at once; still it gets through, and the command goes on from there."""
    for seed in range(12):
      loop = LossyLoop(110, seed)
      loop.torque = 400.
      loop.driver_wheel = 15.
      for _ in range(100):
        loop.frame(15.)
      loop.log.clear()
      for i in range(50):
        loop.driver_wheel = max(0., loop.driver_wheel - 0.6)
        loop.frame(max(0., 15. - i * 0.16), lose=8 <= i < 12)
      assert any(r[2] == 0 for r in loop.log)
      assert longest_without_steering(loop.log) <= 4 + 8, (seed, longest_without_steering(loop.log))

  def moving_wheel(self, kph, seed, rate, request, lose=(), refuse=()):
    """The driver turns the wheel by rate deg a frame from frame 12 on. Returns how many commands the panda refused, the forced ones too."""
    loop = LossyLoop(kph, seed)
    loop.torque = 400.
    loop.driver_wheel = 0.
    for i in range(120):
      loop.frame(min(request(0, 0.), i * 0.05))
    loop.log.clear()
    for i in range(60):
      loop.driver_wheel = rate * max(0, i - 12)
      loop.refuse = lambda level, i=i: i in refuse
      loop.frame(request(i, loop.driver_wheel), lose=i in lose)
    return sum(r[2] == 0 for r in loop.log)

  def test_one_refusal_does_not_loop(self):
    """The panda takes the commands right after a lone refusal. A restart before their echoes are back is refused, and so is the
    next one: a loop."""
    for kph in (88, 110):
      for seed in range(4):
        assert self.moving_wheel(kph, seed, 1.0, lambda i, wheel: wheel + 3., refuse=(15,)) <= 3, (kph, seed)

  def test_command_that_got_back_by_itself(self):
    """The wheel passes the command while its refusals' echoes are on their way: the panda takes that one, and there is no restart."""
    for seed in range(4):
      assert self.moving_wheel(88, seed, 0.6, lambda i, wheel: 6. * (i >= 5), lose=range(8, 12)) <= 2, seed

  def test_stuck_wheel_while_refused(self):
    """The tracking hold still sees how far openpilot wants the wheel, and level 1 gets through."""
    loop = LossyLoop(20)
    loop.refuse = lambda level: level == 2
    loop.driver_wheel = 0.
    loop.log.clear()
    for _ in range(100):
      loop.frame(60.)
    assert any(r[1:3] == (1, 1) for r in loop.log[:60])

  def test_wheel_outside_the_limit(self):
    """The driver turned the wheel past the lateral accel limit, where the panda takes no steering angle, and a command is lost.
    It steers again as soon as the wheel is back inside."""
    for kph in (30, 46, 80):
      loop = LossyLoop(kph)
      limit = math.degrees(3.6 * 16.02 * 3.13 * (1 + 0.00053587 * (kph * KPH) ** 2)) / (kph * KPH) ** 2
      loop.torque = 400.
      for i in range(150):
        loop.driver_wheel = min(1.4 * limit, 0.9 * limit + 28.) * min(1., i / 100)
        loop.frame(min(0.9 * limit, loop.driver_wheel))
      for i in range(200):
        loop.frame(limit * (0.9 - 0.3 * min(1., max(0., (i - 10) / 50))), lose=20 <= i < 25)
      loop.driver_wheel = 0.8 * limit
      if loop.cs.steerFaultTemporary:  # the MDPS had let go: the driver's hand comes first (steer_release.py)
        for loop.torque in (400., 0.):
          for _ in range(LIGHT_HAND_FRAMES):
            assert loop.frame(0.6 * limit)[1] == 1, kph
      loop.log.clear()
      for _ in range(30):
        loop.frame(0.6 * limit)
      assert longest_without_steering(loop.log) <= 25 and loop.log[-1][1:3] == (2, 1), kph

  def test_nothing_changes_without_a_loss(self):
    """No refusal and no missing echo: the commands are the ones of a controller that never looks at the echoes."""
    for kph in self.SPEEDS:
      logs = []
      for ignore in (False, True):
        loop = LossyLoop(kph)
        if ignore:
          loop.CI.CC.echo.update = lambda echoes: False
        for i in range(450):
          loop.frame(lane_change(kph, i, lat_accel=2.))
        logs.append(loop.log)
      assert logs[0] == logs[1]

  def test_accepted_echoes_lost(self):
    """Every echo missing for 0.25 s while the panda takes the commands: steering goes on."""
    loop = LossyLoop(46)
    loop.log.clear()
    for i in range(400):
      loop.echo_lost = lambda refused, i=i: 100 <= i < 125
      loop.frame(turn(46, i))
    assert longest_without_steering(loop.log) <= 5
    assert abs(loop.log[-1][3] - turn(46, 400)) < 1

  def test_random_loss(self):
    """1 in 140 lost, as recorded, with the request always moving"""
    rng = random.Random(1)
    for kph in (30, 46, 110):
      loop = LossyLoop(kph, seed=kph)
      loop.log.clear()
      for i in range(3000):
        loop.frame(lane_change(kph, i % 400, lat_accel=1.5), lose=rng.random() < 1 / 140)
      assert longest_without_steering(loop.log) <= 7

  def test_driver_holds_the_wheel(self):
    """Losses while the driver turns the wheel against the request: never locked out."""
    rng = random.Random(2)
    loop = LossyLoop(40)
    loop.log.clear()
    loop.torque = 400.
    for i in range(1500):
      loop.driver_wheel = 12 * math.sin(i / 80)
      loop.frame(-5., lose=rng.random() < 1 / 100)
    assert longest_without_steering(loop.log) <= 8

  def test_loss_around_engage_and_disengage(self):
    for at in range(-3, 25):
      loop = LossyLoop(46)
      for _ in range(-30, 0):
        loop.frame(0., steer=False)
      loop.log.clear()
      for i in range(-5, 200):
        loop.frame(turn(46, i - 60), lose=i == at or i == 100 + at, steer=0 <= i < 100 or i >= 110)
      assert loop.log[-1][1:3] == (2, 1)
      run = 0
      for *_, verdict, _, _, _ in loop.log:
        run = 0 if verdict == 1 else run + 1
        assert run <= 6

  def test_the_camera_sees_no_mismatch(self):
    """Through losses, restarts and runs of refusals shorter than the MDPS waits, the camera reads one accepted copy per MDPS
    frame, with its own request (1) and no MDPS timeout; never the real frame."""
    def seen(loop, start):
      frames = loop.camera[start:]
      assert {kind for kind, _ in frames} == {'copy'} and {mdps_lv2(d) for _, d in frames} == {1}
      assert all((b[2] - a[2]) % 256 == 1 for (_, a), (_, b) in zip(frames, frames[1:], strict=False))
      assert loop.copies_refused == 0
      return {d[18] >> 4 for _, d in frames}

    for kph in self.SPEEDS:
      for burst in (1, 2, 3, 8, 25, 35):
        for refused in (False, True):
          with self.subTest(kph=kph, burst=burst, refused=refused):
            loop = LossyLoop(kph)
            start = len(loop.camera)
            loop.log.clear()
            for i in range(300):
              hit = 60 <= i < 60 + burst
              loop.refuse = lambda level, hit=hit and refused: hit
              loop.frame(turn(kph, i), lose=hit and not refused)
            assert {r[1] for r in loop.log} == {2} and loop.log[-1][2] == 1  # a restart keeps level 2
            assert seen(loop, start) == {0}

    loop = LossyLoop(46)  # the check can fail: a bus lost for longer than the MDPS waits is a timeout, and the camera sees it
    start = len(loop.camera)
    for i in range(300):
      loop.frame(5., lose=60 <= i < 120)
    assert seen(loop, start) == {0, 2}


class TestAngleEcho(unittest.TestCase):
  def steer(self, echo, n, start=0):
    for i in range(start, start + n):
      echo.on_sent(i & 0xFF, True, False)

  def test_old_and_unknown_echoes(self):
    echo = AngleEcho()
    assert not echo.update([(200, True), (3, False)])  # before anything was sent
    self.steer(echo, 300)
    assert not echo.update([(43, False)])  # 299 & 0xFF: the last one
    assert not echo.update([(43, True), (42, True)])  # said already
    assert echo.last_echo == 300

  def test_order_of_the_two_lists(self):
    echo = AngleEcho()
    self.steer(echo, 10)
    assert not echo.update([(9, False), (8, True)])  # refused, then accepted: the panda is where the controller is
    echo = AngleEcho()
    self.steer(echo, 10)
    assert echo.update([(8, False), (9, True)])

  def test_waits_for_a_command_near_the_wheel(self):
    """Such a command, a restart too, may have been taken: no restart until its echo, or a later one's, says refused."""
    for echoes, restart in (([(8, True), (9, True)], False), ([(10, False)], False), ([(10, True)], True), ([(11, True)], True)):
      echo = AngleEcho()
      self.steer(echo, 10)
      assert echo.update([(7, True)])
      echo.on_restart()
      echo.on_sent(10, True, True)
      self.steer(echo, 1, 11)
      assert echo.update(echoes) == restart

  def test_near_commands_refused(self):
    """A wheel moving along with the commands keeps them near, and refused: the wait ends at the second one's echo."""
    echo = AngleEcho()
    self.steer(echo, 10)
    assert echo.update([(9, True)])
    echo.on_restart()
    for i in range(10, 14):
      echo.on_sent(i, True, True)
    assert not echo.update([(10, True)])
    assert echo.update([(11, True)])
    assert not echo.near_counts

  def test_not_steering_forgets_the_refusal(self):
    echo = AngleEcho()
    self.steer(echo, 10)
    assert echo.update([(9, True)])
    echo.on_sent(10, False, True)
    assert not echo.update([])


if __name__ == "__main__":
  unittest.main()
