"""Ioniq 9 body, lamp and tire state that stock CarState has no field for: receive only, display only.

The oniqpilot fork put these in extra CarState fields. Stock CarState keeps its ordinals, so they are decoded here
into a plain dataclass and published by our layer, not by card.

The frames are read by a parser of their own (never part of CarInterface.can_parsers), registered with an unknown rate,
so a missing or odd frame cannot change CarState.canValid. A value is None when its frame is missing, older than
FRAME_TIMEOUT_NS or of the wrong length, or when the value is not one seen on the car: absent is not zero.
"""
from dataclasses import dataclass
import math
from typing import Any

from opendbc.can import CANParser
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import CAR

BODY_DBC = 'hyundai_canfd_ioniq9_body_generated'
IONIQ9_BODY_CARS = frozenset({CAR.HYUNDAI_IONIQ_9})

# 5 periods of the slowest (200 ms) frames
FRAME_TIMEOUT_NS = 1_000_000_000

# message -> payload length on E-CAN (0x3A6 is also a 24-byte radar frame on A-CAN: the bus and length keep them apart)
FRAMES = {
  'TCS_BRAKE_LIGHT': 24,
  'TPMS': 16,
  'TAILGATE_3A6': 8,
  'DOORS_LOCKS': 8,
  'BRAKE_LIGHT_412': 8,
  'HEADLAMP_41A': 8,
}

# TAILGATE_STATE (upper nibble of byte 5): 3 closed, 5 open; anything else while it moves
TAILGATE_CLOSED, TAILGATE_OPEN = 0x3, 0x5
# HEADLAMP_STATE is a bit field (logs 2026-12-12/13/17/18: 0x00, 0x01, 0x40, 0x41, 0x45): bit 0 low beam, bit 2 high
# beam, bit 6 the stalk on AUTO. 0x01 is a manually lit low beam, 0x00 the stalk off or on the position lamps.
# Any other bit set has never been seen: the whole field reads unknown.
HEADLAMP_LOW, HEADLAMP_HIGH, HEADLAMP_AUTO = 0x01, 0x04, 0x40
HEADLAMP_KNOWN = HEADLAMP_LOW | HEADLAMP_HIGH | HEADLAMP_AUTO


@dataclass(frozen=True)
class Tires:
  # the fork's scale: raw * 0.725 when UNIT > 0, else raw (unit not confirmed, see the slice 2 report)
  fl: float
  fr: float
  rl: float
  rr: float


@dataclass(frozen=True)
class Ioniq9Body:
  stop_lamp: bool | None = None          # BRAKE_LIGHT_412 STOP_LAMP: the brake lamp itself
  tcs_brake_light: bool | None = None    # TCS BrakeLight request
  low_beam: bool | None = None
  high_beam: bool | None = None
  auto_headlamp: bool | None = None      # the lamp stalk on AUTO
  front_left_door_open: bool | None = None
  front_right_door_open: bool | None = None
  rear_left_door_open: bool | None = None
  rear_right_door_open: bool | None = None
  tailgate_open: bool | None = None
  locked: bool | None = None
  tires: Tires | None = None


def supported(CP) -> bool:
  return CP.carFingerprint in IONIQ9_BODY_CARS


class Ioniq9BodyDecoder:
  def __init__(self, CP):
    self.bus = CanBus(CP).ECAN
    self.parser = CANParser(BODY_DBC, [(name, math.nan) for name in FRAMES], self.bus)
    self.lengths = {self.parser.dbc.name_to_msg[name].address: size for name, size in FRAMES.items()}

  def update(self, can_packets: list[tuple[int, list[CanData]]]) -> Ioniq9Body:
    # drop wrong-length frames before they reach the parser (it does not check the length)
    packets = [(t, [f for f in frames if f.src != self.bus or f.address not in self.lengths or len(f.dat) == self.lengths[f.address]])
               for t, frames in can_packets]
    self.parser.update(packets)
    return self.decode()

  def _fresh(self, name: str) -> dict | None:
    state = self.parser.message_states[self.parser.dbc.name_to_msg[name].address]
    if not state.timestamps:
      return None
    if not 0 <= self.parser._last_update_nanos - state.timestamps[-1] <= FRAME_TIMEOUT_NS:
      return None
    return self.parser.vl[name]

  def decode(self) -> Ioniq9Body:
    out: dict[str, Any] = {}
    if (tcs := self._fresh('TCS_BRAKE_LIGHT')) is not None:
      out['tcs_brake_light'] = tcs['BrakeLight'] == 1

    if (lamp := self._fresh('BRAKE_LIGHT_412')) is not None:
      out['stop_lamp'] = lamp['STOP_LAMP'] == 1

    if (head := self._fresh('HEADLAMP_41A')) is not None:
      state = int(head['HEADLAMP_STATE'])
      if state & ~HEADLAMP_KNOWN == 0:
        out['low_beam'] = bool(state & HEADLAMP_LOW)
        out['high_beam'] = bool(state & HEADLAMP_HIGH)
        out['auto_headlamp'] = bool(state & HEADLAMP_AUTO)

    if (doors := self._fresh('DOORS_LOCKS')) is not None:
      out['front_left_door_open'] = bool(doors['DRIVER_DOOR'])
      out['front_right_door_open'] = bool(doors['PASSENGER_DOOR'])
      out['rear_left_door_open'] = bool(doors['DRIVER_REAR_DOOR'])
      out['rear_right_door_open'] = bool(doors['PASSENGER_REAR_DOOR'])
      # locked only while all three read 0: unlocking sets them at slightly different times
      out['locked'] = not (doors['UNLOCKED_1'] or doors['UNLOCKED_2'] or doors['UNLOCKED_3'])

    if (tail := self._fresh('TAILGATE_3A6')) is not None:
      state = int(tail['TAILGATE_STATE'])
      if state in (TAILGATE_OPEN, TAILGATE_CLOSED):
        out['tailgate_open'] = state == TAILGATE_OPEN

    if (tire_frame := self._fresh('TPMS')) is not None:
      scale = tire_frame['UNIT'] * 0.725 if int(tire_frame['UNIT']) > 0 else 1.0
      out['tires'] = Tires(*(scale * tire_frame[f'PRESSURE_{w}'] for w in ('FL', 'FR', 'RL', 'RR')))

    return Ioniq9Body(**out)
