"""The compiled CAN loops against the Python ones: the same bits for every value, frame and packed byte."""
import hashlib
import importlib.machinery
import importlib.util
import logging
import math
import os
import random
import struct
import types
import unittest
from pathlib import Path
from typing import Any
from unittest import mock

from opendbc.car.carlog import carlog
from opendbc.can import CANPacker, CANParser, native
from opendbc.can.dbc import DBC, SignalType
from opendbc.can.packer import set_value
from opendbc.can.tests import TEST_DBC

DBCS = ("hyundai_canfd_generated", "hyundai_canfd_front_radar_generated", "hyundai_canfd_ioniq9_body_generated", TEST_DBC,
        "toyota_new_mc_pt_generated",  # big endian
        "rivian_primary_actuator")     # counters of 0 to 14
LENGTHS = (0, 1, 2, 3, 5, 7, 8, 12, 16, 20, 24, 31, 32, 48, 63, 64)
compiled = unittest.skipIf(native.Decoder is None, f"no compiled part here: {native.REASON}")


def bits(values):
  """type and 64 bits: 0.0 is not -0.0, 1 is not 1.0"""
  return [(type(v), struct.pack("d", v) if isinstance(v, float) else v) for v in values]


def in_python(f, *args):
  with mock.patch.multiple(native, Decoder=None, WriteField=None, publish=None):
    return f(*args)


def shown(parser):
  return ([(k, list(v), bits(v.values())) for k, v in parser.vl.items()],
          [(k, [(n, bits(s)) for n, s in v.items()]) for k, v in parser.vl_all.items()], [(k, dict(v)) for k, v in parser.ts_nanos.items()],
          [(s.counter, s.counter_fail, s.dat, list(s.timestamps), s.frequency, s.timeout_threshold, bits(s.vals)) for s in parser.message_states.values()],
          parser.can_valid, parser.bus_timeout, parser.can_invalid_cnt)


class Both:
  """The same CANParser twice, one compiled and one in Python."""
  def __init__(self, dbc, messages=None):
    messages = [(a, math.nan if a % 3 == 0 else 50) for a in DBC(dbc).addr_to_msg] if messages is None else messages
    self.c, self.p = CANParser(dbc, messages, 0), in_python(CANParser, dbc, messages, 0)

  def update(self, test, batches):
    a, b = self.c.update(batches), in_python(self.p.update, batches)
    test.assertEqual(a, b)
    test.assertEqual(shown(self.c), in_python(shown, self.p))


def setUpModule():
  unittest.addModuleCleanup(carlog.setLevel, carlog.level)
  carlog.setLevel(logging.CRITICAL)  # frames that fail are the point here


@compiled
class TestCompiled(unittest.TestCase):
  def test_every_message_but_those_with_a_long_signal_is_compiled(self):
    for dbc in DBCS:
      parser = CANParser(dbc, [(a, 1) for a in DBC(dbc).addr_to_msg], 0)
      for state in parser.message_states.values():
        self.assertEqual(state.decoder is not None, all(s.size <= 53 for s in state.signals), state.name)

  def test_every_raw_value_scales_to_the_same_bits(self):
    r = random.Random(1)
    assert native.Decoder is not None
    for dbc in DBCS:
      for msg in DBC(dbc).addr_to_msg.values():
        for sig in msg.sigs.values():
          if sig.size > 53:
            continue
          top = 1 << sig.size
          raws = range(top) if sig.size <= 10 else [0, 1, top - 1, top // 2, top // 2 - 1, *(r.randrange(top) for _ in range(300))]
          decoder = native.Decoder([sig])
          for raw in raws:
            dat = bytearray(msg.size)
            set_value(dat, sig, raw)
            (value,), _ = decoder.decode(bytes(dat))
            signed = raw - top if sig.is_signed and raw >= top // 2 else raw
            if (type(value), struct.pack("d", value)) != (float, struct.pack("d", signed * sig.factor + sig.offset)):
              self.fail(f"{dbc} {msg.name} {sig.name} {raw}: {value}")

  def test_frames_of_any_length_and_content(self):
    r = random.Random(2)
    for dbc in DBCS:
      parsers = Both(dbc)
      sizes = {a: m.size for a, m in DBC(dbc).addr_to_msg.items()}
      for step in range(120):
        frames = []
        for addr, size in sizes.items():
          if r.random() < .5:
            continue
          dat = bytearray(r.randbytes(size if r.random() < .6 else r.choice(LENGTHS)))
          state = parsers.p.message_states[addr]
          for sig in state.signals:  # most with the next counter and a good checksum, so that they are taken
            if sig.type == SignalType.COUNTER and r.random() < .9:
              set_value(dat, sig, (state.counter + 1) % (sig.max_counter + 1) >> sig.counter_shift)
          for sig in state.signals:
            if sig.calc_checksum is not None and len(dat) >= 2 and r.random() < .95:
              set_value(dat, sig, sig.calc_checksum(addr, sig, bytearray(dat)))
          frames += [(addr, bytes(dat), r.choice((0, 0, 0, 1)))] * r.choice((1, 1, 1, 2))
        r.shuffle(frames)
        t = step * 20_000_000 - (r.randrange(10**9) if r.random() < .05 else 0)
        parsers.update(self, [(t, frames[:len(frames) // 2]), (t + 5, frames[len(frames) // 2:])] if r.random() < .9 else [(t + 10**9, [])])
      taken = [len(s.timestamps) for s in parsers.p.message_states.values()]
      self.assertGreater(sum(n > 20 for n in taken) / len(taken), .9, dbc)  # else this compared nothing

  def test_the_samples_of_one_update_are_gone_in_the_next(self):
    parsers, packer = Both(TEST_DBC, [("CAN_FD_MESSAGE", 0)]), CANPacker(TEST_DBC)

    def frame():
      return packer.make_can_msg("CAN_FD_MESSAGE", 0, {})
    held = parsers.c.vl_all["CAN_FD_MESSAGE"]
    self.assertEqual(held["COUNTER"], [])  # asked for before the first frame
    parsers.p.vl_all["CAN_FD_MESSAGE"]["COUNTER"]
    parsers.update(self, [(1, [frame(), frame()]), (2, [frame()])])
    self.assertEqual(held["COUNTER"], [0, 1, 2])
    parsers.update(self, [(3, [])])
    self.assertEqual(held["COUNTER"], [])
    self.assertIs(parsers.c.vl_all[245], held)
    for t in range(4, 9):
      parsers.update(self, [(t, [frame()])])
    for parser in (parsers.c, parsers.p):  # what is to be emptied does not pile up from update to update
      self.assertEqual(len(parser._updated_lists), len(parser.message_states[245].signals))

  def test_the_last_good_frame_is_kept_as_it_came(self):
    parsers, packer = Both("hyundai_canfd_generated", [("MDPS", 100)]), CANPacker("hyundai_canfd_generated")
    addr, good, bus = packer.make_can_msg("MDPS", 0, {"COUNTER": 1})
    parsers.update(self, [(1, [(addr, bytearray(good), bus)])])
    parsers.update(self, [(2, [(addr, bytes(len(good)), bus)])])  # a wrong checksum
    for parser in (parsers.c, parsers.p):
      self.assertEqual(bits([parser.message_states[addr].dat]), [(bytes, good)])

  def test_what_the_compiled_fields_take_themselves(self):
    assert native.WriteField is not None
    field = native.WriteField(DBC(TEST_DBC).addr_to_msg[245].sigs["COUNTER"], 8)
    dat = bytearray(8)
    self.assertEqual([field.write_raw(dat, 7), field.write(dat, 7), field.write(dat, 7.0), field.write(dat, True)], [True] * 4)
    self.assertEqual([field.write_raw(dat, 7.0), field.write(dat, 1e19), field.write(dat, "7")], [False] * 3)
    self.assertEqual(dat[0], 1)  # left as it was

  def test_packing_any_value(self):
    r = random.Random(3)

    class Real(float):
      pass
    values = (0, 1, -1, True, 0.5, -0.5, 1e-9, 2.5, -2.5, 255, 256, 1e6, -1e6, 1 << 40, -(1 << 40), 1e18, -1e18, 1e19, -1e19, 1e30, 1 << 70, Real(3.7),
              math.nextafter(0.5, 0), math.nextafter(0.5, 1))
    for dbc in DBCS:
      c, p = CANPacker(dbc), CANPacker(dbc)
      for addr, msg in DBC(dbc).addr_to_msg.items():
        for _ in range(12):
          names = r.sample(list(msg.sigs), r.randint(0, len(msg.sigs)))
          chosen = {n: r.choice(values) if r.random() < .3 else r.uniform(-1.2, 1.2) * msg.sigs[n].factor * (1 << msg.sigs[n].size) + msg.sigs[n].offset
                    for n in names}
          a, b = c.pack(addr, chosen), in_python(p.pack, addr, chosen)
          self.assertEqual((type(a), a), (type(b), b), f"{dbc} {msg.name} {chosen}")
          self.assertEqual(c.counters, p.counters)

  def test_values_that_cannot_be_packed_raise_the_same(self):
    bad: list[Any] = [math.nan, math.inf, -math.inf, "1", None, 1 << 2000]
    for value in bad:
      raised = []
      for run in (lambda f: f(), in_python):
        with self.assertRaises(Exception) as e:
          run(lambda value=value: CANPacker(TEST_DBC).pack(245, {"SIGNED": value}))
        raised.append((type(e.exception), str(e.exception)))
      self.assertEqual(*raised)

  def test_each_packer_has_its_own_counters(self):
    a, b = CANPacker(TEST_DBC), CANPacker(TEST_DBC)
    self.assertEqual([a.pack(245, {})[0] for _ in range(3)] + [b.pack(245, {})[0]], [0, 1, 2, 0])


class TestChoice(unittest.TestCase):
  """native.py takes the compiled part whole and built from the source beside it, or not at all."""
  SOURCE = Path(native.__file__).with_name("_can_native.pyx")
  SUM = hashlib.sha256(SOURCE.read_bytes()).hexdigest()
  GOOD = f"{SUM},-fno-fast-math,-ffp-contract=off"

  def load(self, env="1", there=True, **module):
    """native.py as a process finds it: with (or without) this interpreter's file, holding these names"""
    spec = importlib.util.find_spec("opendbc.can.native")
    assert spec is not None and spec.loader is not None
    fresh = importlib.util.module_from_spec(spec)
    self.asked = []
    with mock.patch.dict(os.environ, {"OPENDBC_NATIVE_CAN": env}), \
         mock.patch.object(Path, "is_file", lambda path: self.asked.append(path) or there), \
         mock.patch.object(importlib, "import_module", return_value=types.SimpleNamespace(**module)) as imported:
      spec.loader.exec_module(fresh)
    self.imported = imported.called
    return fresh

  def in_python(self, fresh, reason):
    self.assertEqual((fresh.BACKEND, fresh.Decoder, fresh.WriteField, fresh.publish, fresh.BUILD), ("python", None, None, None, ""))
    self.assertIn(reason, fresh.REASON)

  def test_whole_and_of_this_source_is_taken(self):
    fresh = self.load(BUILD=self.GOOD, Decoder=1, WriteField=2, publish=3)
    self.assertEqual((fresh.BACKEND, fresh.REASON, fresh.Decoder, fresh.WriteField, fresh.publish, fresh.BUILD), ("cython", "", 1, 2, 3, self.GOOD))

  def test_another_source_or_other_flags_are_python(self):
    for build in ("", self.SUM, "0" * 64 + self.GOOD[64:], self.GOOD.replace("=off", "=fast"), self.GOOD + ",-ffast-math", f"{self.SUM},-ffp-contract=off"):
      self.in_python(self.load(BUILD=build, Decoder=1, WriteField=1, publish=1), f"is built from {build or 'an unknown source'}, not from {self.GOOD}")
    self.in_python(self.load(Decoder=1, WriteField=1, publish=1), "BUILD")  # one from before the sum

  def test_only_the_file_of_this_interpreter_is_opened(self):
    self.in_python(self.load(there=False, BUILD=self.GOOD, Decoder=1, WriteField=1, publish=1), "ImportError: no _can_native.")
    self.assertFalse(self.imported)
    self.assertEqual(self.asked, [self.SOURCE.with_name("_can_native" + importlib.machinery.EXTENSION_SUFFIXES[0])])

  def test_partial_or_switched_off_is_python(self):
    self.in_python(self.load(BUILD=self.GOOD, Decoder=1, WriteField=1), "publish")
    self.in_python(self.load(env="0", BUILD=self.GOOD, Decoder=1, WriteField=1, publish=1), "OPENDBC_NATIVE_CAN")
    self.assertFalse(self.imported)


if __name__ == "__main__":
  unittest.main()
