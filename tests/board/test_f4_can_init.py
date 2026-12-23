import os
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


def function(source: str, signature: str) -> str:
  start = source.index(signature)
  opening = source.index("{", start)
  depth = 0
  for position in range(opening, len(source)):
    if source[position] == "{":
      depth += 1
    elif source[position] == "}":
      depth -= 1
      if depth == 0:
        return source[start:position + 1]
  raise AssertionError(f"Unclosed production function: {signature}")


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  directory = tmp_path_factory.mktemp("f4-can-init")
  init = function((ROOT / "board/drivers/bxcan.h").read_text(), "bool can_init(uint8_t can_number)")
  common = (ROOT / "board/drivers/can_common.h").read_text()
  helpers = function(common, "bool is_speed_valid(") + "\n" + function(common, "void can_init_all(void)")
  control = (ROOT / "board/main_comms.h").read_text()
  bitrate_case = control[control.index("    case 0xde:"):control.index("    // **** 0xdf:")]
  wrapper = "\nstatic void control_bitrate(const request_t *req) {\n switch (0xdeU) {\n" + bitrate_case + "\n }\n}\n"
  variants = {
    "production": init,
    "old": init.replace("ret = can_set_speed(can_number);", "ret &= can_set_speed(can_number);"),
    "naive": init.replace("bool ret = false;", "bool ret = true;"),
  }
  assert variants["old"] != init and variants["naive"] != init
  executables = {}
  for name, implementation in variants.items():
    variant = directory / name
    variant.mkdir()
    (variant / "can_init_under_test.h").write_text(implementation + "\n" + helpers + wrapper)
    executable = variant / "test"
    subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(variant),
                    str(Path(__file__).with_name("f4_can_init.c")), "-o", str(executable)],
                   capture_output=True, text=True, check=True)
    executables[name] = executable
  return executables


@pytest.mark.parametrize("number,speed_ok,init_ok", [
  (number, speed, init) for number in range(3) for speed in (0, 1) for init in (0, 1)
] + [(255, 1, 1)])
def test_production_init_result_and_call_order(native, number, speed_ok, init_ok):
  subprocess.run([str(native["production"]), "single", str(number), str(speed_ok), str(init_ok)],
                 capture_output=True, text=True, check=True)


@pytest.mark.parametrize("speed_mask,init_mask", [(7, 7), (0, 7), (7, 0), (5, 3)])
def test_init_all_preserves_all_bus_work_after_failure(native, speed_mask, init_mask):
  subprocess.run([str(native["production"]), "all", str(speed_mask), str(init_mask)],
                 capture_output=True, text=True, check=True)


@pytest.mark.parametrize("bus,speed,speed_mask,init_mask", [
  (0, 8000, 7, 7), (1, 5000, 0, 7), (2, 8000, 7, 0),
  (0, 1234, 7, 7), (3, 8000, 7, 7), (65535, 8000, 7, 7), (2, 5000, 5, 3),
])
def test_bitrate_control_keeps_validation_and_bus_mapping(native, bus, speed, speed_mask, init_mask):
  subprocess.run([str(native["production"]), "bitrate", str(bus), str(speed), str(speed_mask), str(init_mask)],
                 capture_output=True, text=True, check=True)


@pytest.mark.parametrize("variant,number", [("old", 0), ("naive", 255)])
def test_regression_vectors_reject_bad_return_initialization(native, variant, number):
  result = subprocess.run([str(native[variant]), "single", str(number), "1", "1"], capture_output=True, text=True)
  assert result.returncode == 1, result.stderr
  assert "actual == expected" in result.stderr
