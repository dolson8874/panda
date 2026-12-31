"""Exercise real safety initialization phases and unchanged F4/H7 call order."""
from pathlib import Path
import os
import subprocess

import pytest

from panda.tests.board.test_can_irq_snapshot import function

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope='module')
def phases(tmp_path_factory):
  root = tmp_path_factory.mktemp('irq-config-phase')
  body = function((ROOT / 'board/main.c').read_text(), 'void set_safety_mode(')
  (root / 'phase_under_test.h').write_text(body)
  binaries = []
  for name, flags in (('f4', ['-DSTM32F4']), ('h7', [])):
    binary = root / name
    build = subprocess.run([os.getenv('CC', 'gcc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                            '-fsanitize=undefined', '-fno-sanitize-recover=undefined', '-I', str(ROOT), '-I', str(root),
                            *flags, str(Path(__file__).with_name('can_irq_config_phase.c')), '-o', str(binary)], capture_output=True, text=True)
    assert build.returncode == 0, build.stderr
    binaries.append(binary)
  return binaries


@pytest.mark.parametrize('case,expected', [(0, 'HRNI 1'), (1, 'HRNI 0'), (2, 'HRCOI 0'), (3, 'HRCNI 0'),
                                         (4, 'HRNI 0'), (5, 'HRNI 1'), (6, 'HHRNI 1')])
def test_phase_observation_does_not_change_initialization_order(phases, case, expected):
  for binary in phases:
    result = subprocess.run([str(binary), str(case)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == expected
