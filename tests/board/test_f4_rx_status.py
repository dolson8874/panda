"""Actual F4 driver functions against write-one-to-clear MMIO semantics; no devices."""
import os
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
  start = source.index(signature)
  opening = source.index("{", start)
  depth = 1
  end = opening + 1
  while depth:
    depth += (source[end] == "{") - (source[end] == "}")
    end += 1
  return source[start:end]


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  path = tmp_path_factory.mktemp("f4-rx-status")
  low = (ROOT / "board/stm32f4/llbxcan.h").read_text()
  high = (ROOT / "board/drivers/bxcan.h").read_text()
  power = (ROOT / "board/sys/power_saving.h").read_text()
  text = "\n".join((function(low, "bool llcan_init("),
                    function(high, "static void can_ack_rx_status("),
                    function(high, "void can_rx("),
                    function(power, "void set_power_save_state(")))
  baseline = "a5df7e99bfef1a16e613b03f2979b6853435b0d2"
  old_low = subprocess.check_output(["git", "-C", str(ROOT), "show", baseline + ":board/stm32f4/llbxcan.h"], text=True)
  old_high = subprocess.check_output(["git", "-C", str(ROOT), "show", baseline + ":board/drivers/bxcan.h"], text=True)
  old = "\n".join((function(old_low, "bool llcan_init("), function(old_high, "void can_rx("),
                   function(power, "void set_power_save_state(")))
  binaries = {}
  for name, source in (("current", text), ("baseline", old)):
    directory = path / name
    directory.mkdir()
    (directory / "can_under_test.h").write_text(source)
    binary = directory / "check"
    build = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                            "-fsanitize=undefined", "-fno-sanitize-recover=undefined", "-I", str(directory),
                            str(Path(__file__).with_name("f4_rx_status.cpp")), "-o", str(binary)],
                           capture_output=True, text=True)
    assert build.returncode == 0, build.stderr
    binaries[name] = binary
  return binaries


@pytest.mark.parametrize("number", range(3))
@pytest.mark.parametrize("flags,count,inject", [(flags, count, False) for flags in (0, 8, 16, 24) for count in (0, 1, 3)]
                         + [(0, 1, True), (16, 3, True)])
@pytest.mark.parametrize("power,flipped", [(0, 0), (1, 0), (1, 1)])
def test_status_ack_drain_overrun_accounting_and_reinit_policy(native, number, flags, count, inject, power, flipped):
  result = subprocess.run([str(native["current"]), str(number), str(flags), str(count), str(power), str(flipped), str(int(inject))],
                          capture_output=True, text=True)
  assert result.returncode == 0, result.stderr


@pytest.mark.parametrize("flags,power,expected", [(16, 0, "hw[n].RF0R"), (0, 1, "irq[n]")])
def test_baseline_reproduces_uncleared_overrun_and_power_save_reinit(native, flags, power, expected):
  result = subprocess.run([str(native["baseline"]), "1", str(flags), "0", str(power), "0", "0"],
                          capture_output=True, text=True)
  assert result.returncode != 0 and expected in result.stderr, result.stderr
