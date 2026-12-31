"""The compiled CAN loops (_can_native.pyx), all of them or none, chosen once when a process starts. None: parser.py and packer.py do the
same in Python, as before. After CarrotPilot's opendbc/can/native.py (ajouatom/openpilot 79418272, MIT)."""
import importlib
import os

VERSION = 1  # of _can_native.pyx

Decoder = WriteField = publish = None
BACKEND, REASON = "python", ""  # REASON: why not "cython"

if os.environ.get("OPENDBC_NATIVE_CAN", "1") == "0":
  REASON = "switched off by OPENDBC_NATIVE_CAN"
else:
  try:
    _can_native = importlib.import_module("opendbc.can._can_native")  # built by SConscript
    if _can_native.VERSION != VERSION:
      raise ImportError(f"_can_native is version {_can_native.VERSION}, not {VERSION}")
    Decoder, WriteField, publish = _can_native.Decoder, _can_native.WriteField, _can_native.publish
    BACKEND = "cython"
  except Exception as e:  # a missing, foreign or broken file must never keep the car from starting
    REASON = f"{type(e).__name__}: {e}"
