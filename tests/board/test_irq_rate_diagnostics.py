"""Production interrupt checks; no device, firmware upload or safety relaxation."""
from pathlib import Path
import os
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope='module')
def executables(tmp_path_factory):
  root = tmp_path_factory.mktemp('irq-rate-diagnostics')
  # Pin the pre-diagnostic source so this regression remains valid after commit.
  baseline = subprocess.check_output(['git', '-C', str(ROOT), 'show',
                                      '864d13f628aca80e1905c6e8cdbcc81fd76ebe37:board/drivers/interrupts.h'])
  binaries = {}
  for variant, source, flags in (
    ('f4', (ROOT / 'board/drivers/interrupts.h').read_bytes(), ['-DSTM32F4', '-DEXPECT_FIRST_REPORT']),
    ('f4-service', (ROOT / 'board/drivers/interrupts.h').read_bytes(), ['-DSTM32F4', '-DEXPECT_FIRST_REPORT', '-DCAN_SERVICE_DIAGNOSTICS']),
    ('f4-baseline', baseline, ['-DSTM32F4']),
    ('h7', (ROOT / 'board/drivers/interrupts.h').read_bytes(), ['-DSTM32H7']),
  ):
    directory = root / variant
    directory.mkdir()
    (directory / 'interrupts_under_test.h').write_bytes(source)
    binary = directory / 'check'
    result = subprocess.run([os.environ.get('CC', 'gcc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                             '-fsanitize=undefined', '-fno-sanitize-recover=undefined',
                             '-I', str(directory), '-I', str(ROOT), *flags,
                             str(Path(__file__).with_name('irq_rate_diagnostics.c')), '-o', str(binary)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    binaries[variant] = binary
  return binaries


@pytest.mark.parametrize('case', range(9))
def test_first_irq_diagnostic_preserves_threshold_handler_timer_and_latched_fault(executables, case):
  results = []
  for binary in executables.values():
    results.append(subprocess.run([str(binary), str(case)], check=True, capture_output=True, text=True).stdout)
  assert results[0] == results[1] == results[2]
