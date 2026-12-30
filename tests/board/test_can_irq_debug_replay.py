"""F4 debug replay and unchanged H7 B6 behavior; CPU mocks only."""
from pathlib import Path
import os
import subprocess

import pytest

from panda.tests.board.test_can_irq_snapshot import function

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope='module')
def replay_binaries(tmp_path_factory):
  root = tmp_path_factory.mktemp('irq-b6')
  body = function((ROOT / 'board/main_comms.h').read_text(), 'static uint32_t read_debug_output(')
  result = {}
  for name, flags in [('f4', ['-DSTM32F4']), ('h7', [])]:
    directory = root / name
    directory.mkdir()
    (directory / 'b6_under_test.h').write_text(body)
    binary = directory / 'test'
    r = subprocess.run([os.getenv('CC', 'gcc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                        '-Wno-unused-function', '-Wno-unused-variable', '-fsanitize=undefined', '-fno-sanitize-recover=undefined',
                        '-I', str(ROOT), '-I', str(directory), *flags,
                        str(Path(__file__).with_name('can_irq_debug_replay.c')), '-o', str(binary)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    result[name] = binary
  return result


@pytest.mark.parametrize('name,case', [('f4', x) for x in range(11)] + [('h7', 0)])
def test_late_host_bounded_replay_partial_interleave_and_reset(replay_binaries, name, case):
  r = subprocess.run([str(replay_binaries[name]), str(case)], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr


def test_formatting_is_only_in_the_main_loop_and_capture_stays_pre_handler():
  main = (ROOT / 'board/main.c').read_text()
  irq = (ROOT / 'board/drivers/interrupts.h').read_text()
  assert main.index('can_irq_debug_prepare(') > main.index('while (true)')
  assert 'if (hw_type == HW_TYPE_DOS)' in main
  assert 'can_irq_debug_prepare' not in irq
  assert irq.index('can_irq_snapshot_capture(') < irq.index('interrupts[irq_type].handler()')
