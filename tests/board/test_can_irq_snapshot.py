"""Retained pre-handler snapshots and read-only USB response, without a device."""
from pathlib import Path
import os
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
  start = source.index(signature)
  position = source.index("{", start) + 1
  depth = 1
  while depth:
    depth += (source[position] == "{") - (source[position] == "}")
    position += 1
  return source[start:position]


@pytest.fixture(scope="module")
def binaries(tmp_path_factory):
  directory = tmp_path_factory.mktemp("irq-snapshot")
  bx = (ROOT / "board/drivers/bxcan.h").read_text()
  irq = (ROOT / "board/drivers/interrupts.h").read_text()
  comms = (ROOT / "board/main_comms.h").read_text()
  control = comms[comms.index("    // **** 0xb7:"):comms.index("    // **** 0xc0:")]
  names = bx[bx.index("uint8_t can_irq_number"):bx.index("bool can_set_speed")]
  capture = names
  result = {}
  for name, flags in (("f4", ["-DSTM32F4"]), ("h7", [])):
    path = directory / name
    path.mkdir()
    text = (capture + function(irq, "void handle_interrupt(")) if name == "f4" else ""
    text += "\nstatic int read_control(ControlPacket_t *req,uint8_t *resp) { unsigned resp_len=0; switch(req->request) {\n"
    text += control + "\n } return (int)resp_len; }\n"
    (path / "snapshot_under_test.h").write_text(text)
    binary = path / "test"
    build = subprocess.run([os.environ.get("CC", "gcc"), "-std=c11", "-Wall", "-Wextra", "-Werror",
                            "-Wno-unused-function", "-Wno-unused-variable", "-fsanitize=undefined",
                            "-fno-sanitize-recover=undefined", "-I", str(path), "-I", str(ROOT), *flags,
                            str(Path(__file__).with_name("can_irq_snapshot.c")), "-o", str(binary)],
                           text=True, capture_output=True)
    assert build.returncode == 0, build.stderr
    result[name] = binary
  return result


@pytest.mark.parametrize("name,case", [("f4", x) for x in range(12)] + [("h7", 0)])
def test_capture_retains_first_pre_handler_state_and_optional_read_never_clears(binaries, name, case):
  run = subprocess.run([str(binaries[name]), str(case)], text=True, capture_output=True)
  assert run.returncode == 0, run.stderr
