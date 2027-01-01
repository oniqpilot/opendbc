# cython: language_level=3
# distutils: language=c++
"""The CAN loops of parser.py and packer.py, compiled. Every result is the one the Python loops there give, bit for bit.

Decoder, publish and WriteField are CarrotPilot's (github.com/ajouatom/openpilot, branch carrot-wip, by ajouatom, MIT, see LICENSE:
opendbc_repo/opendbc/can/_can_native.pyx at 79418272, its commits bc0aa059 021594e9 50ac0296 dfcd6ff4 75aa6945 79418272).
What differs from it: write() and write_raw() say when they leave a value to packer.py instead of holding a copy of its loop, and
Carrot's pack() and raw_values() are not here. Checksums, counters and what counts as valid stay in parser.py and packer.py.
"""
from cpython.long cimport PyLong_AsUnsignedLongLongMask
from libc.math cimport floor
from libc.stdint cimport int64_t, uint64_t
from libcpp.vector cimport vector

from opendbc.can.dbc import SignalType

cdef extern from *:
  """
  #ifndef CAN_NATIVE_BUILD
  #define CAN_NATIVE_BUILD ""
  #endif
  """
  const char *CAN_NATIVE_BUILD

BUILD = CAN_NATIVE_BUILD.decode()  # from SConscript: the sha256 of this file and the flags it was compiled with. native.py takes only its own


def publish(list names, list values, list history, dict latest, dict timestamps, nanos):
  """Commit one validated sample, keeping Python values and nanoseconds intact."""
  cdef Py_ssize_t i
  cdef list samples
  for i in range(len(names)):
    name = names[i]
    value = values[i]
    samples = history[i]
    samples.append(value)
    latest[name] = value
    timestamps[name] = nanos


cdef struct Slice:
  int index, right, mask, left

cdef struct Field:
  int end
  int64_t sign
  double factor, offset
  bint check


cdef class Decoder:
  """Compile fixed DBC bit locations once, preserving short-frame traversal order."""
  cdef vector[Slice] slices
  cdef vector[Field] fields
  cdef list signals

  def __init__(self, list signals):
    cdef int i, width, lo, hi, msb, lsb
    self.signals = signals
    for sig in signals:
      msb, lsb, width = sig.msb, sig.lsb, sig.size
      if not 1 <= width <= 53:
        raise ValueError("signal not exactly representable as a double")
      i = msb // 8
      while width:
        lo = lsb % 8 if i == lsb // 8 else 0
        hi = msb % 8 if i == msb // 8 else 7
        if not (0 <= i < 64 and 0 < hi - lo + 1 <= width):
          raise ValueError("invalid signal layout")
        width -= hi - lo + 1
        self.slices.push_back(Slice(i, lo, (1 << (hi - lo + 1)) - 1, width))
        i += -1 if sig.is_little_endian else 1
      sign = 1 << (sig.size - 1) if sig.is_signed else 0
      self.fields.push_back(Field(self.slices.size(), sign, sig.factor, sig.offset,
                                  sig.calc_checksum is not None or sig.type == SignalType.COUNTER))

  def decode(self, bytes data not None):
    """(every signal's value, [(signal, raw)] of the checksums and counters)"""
    cdef size_t i
    cdef int j = 0
    cdef int64_t value
    cdef Field f
    cdef Slice part
    cdef list values = [], checks = []
    for i in range(self.fields.size()):
      f = self.fields[i]
      value = 0
      while j < f.end:
        part = self.slices[j]
        if part.index >= len(data):
          break
        value |= (<int64_t>((data[part.index] >> part.right) & part.mask)) << part.left
        j += 1
      j = f.end
      value = (value ^ f.sign) - f.sign
      if f.check:
        checks.append((self.signals[i], value))
      values.append(value * f.factor + f.offset)
    return values, checks


cdef class WriteField:
  """Immutable DBC slices, in the same LSB-first order as packer.set_value."""
  cdef double offset, factor
  cdef vector[Slice] slices

  def __init__(self, sig, int length):
    cdef int i, shift, width, used = 0
    self.offset, self.factor = sig.offset, sig.factor
    if not 0 < sig.size <= 64:
      return
    i, shift = divmod(sig.lsb, 8)
    while 0 <= i < length and used < sig.size:
      width = min(sig.size - used, 8 - shift)
      self.slices.push_back(Slice(i, used, ((1 << width) - 1) << shift, shift))
      used += width
      shift = 0
      i += 1 if sig.is_little_endian else -1

  cdef void write_bits(self, bytearray data, uint64_t raw) except *:
    cdef size_t j
    cdef Slice part
    for j in range(self.slices.size()):
      part = self.slices[j]
      data[part.index] = (data[part.index] & ~part.mask) | (((raw >> part.right) << part.left) & part.mask)

  def write_raw(self, bytearray data not None, value):
    """set_value(data, sig, value). False: nothing written, the caller does it."""
    if self.slices.empty() or type(value) is not int:
      return False
    self.write_bits(data, PyLong_AsUnsignedLongLongMask(value))
    return True

  def write(self, bytearray data not None, value):
    """A physical value, scaled and rounded as pack() does. False: nothing written, the caller does it (numbers that are not
    plain Python ones, values beyond 64 bits, not finite ones)."""
    cdef double number, rounded
    if self.slices.empty() or not (type(value) is float or type(value) is int or type(value) is bool):
      return False
    number = value
    rounded = floor((number - self.offset) / self.factor + 0.5)
    if not -9223372036854775808.0 <= rounded < 9223372036854775808.0:
      return False
    self.write_bits(data, <uint64_t><int64_t>rounded)
    return True
