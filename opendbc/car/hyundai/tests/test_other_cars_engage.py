"""Every car of this port without angle steering, engaged for a while: what only an angle-control car has (carcontroller.py, if self.angle_control) must not
be read on it. The cruise is set on by hand, as with no frames from the car it never is, and much of the controller runs only then."""
import unittest

from opendbc.car import DT_CTRL, structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags

LKA_STEERING = (0x50, 0x110)  # on the camera's bus: the camera steers by LKA messages
VARIANTS = [()] + [(a,) for a in LKA_STEERING]


def engage(car, camera, alpha_long, state):
  fingerprint = {bus: dict.fromkeys(camera, 32) for bus in range(8)}
  CI = CarInterface(CarInterface.get_params(car, fingerprint, [], alpha_long=alpha_long, is_release=False, docs=False))
  CC = structs.CarControl(enabled=True, latActive=True, longActive=True)
  for frame in range(110):  # every message that goes out only now and then, too
    CI.update([])
    out = structs.CarState(vEgo=20., vEgoRaw=20., **state)
    out.cruiseState.available = out.cruiseState.enabled = True
    CI.CS.out = out
    CI.apply(CC.as_reader(), int(frame * DT_CTRL * 1e9))
  return CI


class TestOtherCarsEngage(unittest.TestCase):
  def test_every_car_without_angle_control(self):
    seen = {True: set(), False: set()}
    for car in CAR:
      for camera in VARIANTS:
        for alpha_long in (False, True):
          for state in ({}, {'steerFaultTemporary': True}, {'steeringPressed': True, 'steeringTorque': 900.}):
            with self.subTest(car=car, camera=camera, alpha_long=alpha_long, state=state):
              CP = engage(car, camera, alpha_long, state).CP
              if not CP.flags & HyundaiFlags.ANGLE_CONTROL:
                seen[bool(CP.flags & HyundaiFlags.CANFD)].add(car)
    angle = {car for car in CAR if car.config.flags & HyundaiFlags.ANGLE_CONTROL}
    self.assertEqual(seen[True] | seen[False], set(CAR) - angle)
    self.assertTrue(seen[True] and seen[False])


if __name__ == '__main__':
  unittest.main()
