import os
from pathlib import Path
import re
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  directory = tmp_path_factory.mktemp("board-diagnostics")
  flags = {"nvic": ["-DTEST_NVIC"], "f4": ["-DSTM32F4"],
           "h7": ["-DSTM32H7"], "h7-debug": ["-DSTM32H7", "-DALLOW_DEBUG"]}
  executables = {}
  for variant, defines in flags.items():
    executable = directory / variant
    result = subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                             "-fsanitize=undefined", "-fno-sanitize-recover=undefined",
                             "-I", str(ROOT), *defines, str(Path(__file__).with_name('f4_diagnostics.c')),
                             "-o", str(executable)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    executables[variant] = executable
  return executables


@pytest.mark.parametrize("variant,case", [("nvic", case) for case in range(6)] +
                         [(variant, case) for variant in ["f4", "h7", "h7-debug"] for case in range(11)] + [("f4", case) for case in (11, 12, 13)])
def test_production_board_checks(native, variant, case):
  subprocess.run([str(native[variant]), str(case)], check=True, capture_output=True, text=True)


def test_board_capabilities_are_explicit():
  for board, enabled in [("dos", True), ("red", True), ("tres", True), ("cuatro", True)]:
    source = (ROOT / "board/boards" / f"{board}.h").read_text()
    match = re.search(r"\.has_relay_readback\s*=\s*(true|false)", source)
    assert match and (match[1] == "true") == enabled


@pytest.mark.parametrize("driver", ["llfan.h", "llusb.h", "llbxcan.h"])
def test_f4_runtime_irqs_use_tracking(driver):
  source = (ROOT / "board/stm32f4" / driver).read_text()
  assert not re.search(r"\bNVIC_(?:Enable|Disable)IRQ\s*\(", source)
  assert re.search(r"\bnvic_(?:enable|disable)\s*\(", source)
