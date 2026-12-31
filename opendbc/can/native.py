"""The compiled CAN loops (_can_native.pyx), all of them or none, chosen once when a process starts. None: parser.py and packer.py do the
same in Python, as before. After CarrotPilot's opendbc/can/native.py (ajouatom/openpilot 79418272, MIT)."""
import hashlib
import importlib
import os
import sysconfig
from pathlib import Path

# The compiler flags that change numbers, in their order: with others the last bit of a value is not that of the Python loops. SConscript has its
# own copy and builds what it really compiled with into the file, so a change in one place alone ends in Python.
FLAGS = "-fno-fast-math,-ffp-contract=off"

Decoder = WriteField = publish = None
BACKEND, REASON, BUILD = "python", "", ""  # REASON: why not "cython". BUILD: the sum of the source and the flags of what is loaded


def load():
  """The three loops and their build, if this interpreter's file is there and was built from the source beside it."""
  here = Path(__file__)
  library = here.with_name(f"_can_native{sysconfig.get_config_var('EXT_SUFFIX')}")
  if not library.is_file():  # asked first: the import would also take a _can_native.so of nobody knows which Python
    raise ImportError(f"no {library.name}")
  module = importlib.import_module("opendbc.can._can_native")
  build = f"{hashlib.sha256(here.with_name('_can_native.pyx').read_bytes()).hexdigest()},{FLAGS}"
  if module.BUILD != build:
    raise ImportError(f"{library.name} is built from {module.BUILD or 'an unknown source'}, not from {build}")
  return module.Decoder, module.WriteField, module.publish, build


if os.environ.get("OPENDBC_NATIVE_CAN", "1") == "0":
  REASON = "switched off by OPENDBC_NATIVE_CAN"
else:
  try:
    Decoder, WriteField, publish, BUILD = load()
    BACKEND = "cython"
  except Exception as e:  # a missing, foreign or broken file must never keep the car from starting
    REASON = f"{type(e).__name__}: {e}"
