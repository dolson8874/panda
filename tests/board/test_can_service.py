"""Actual F4 receive/SCE bodies, bounded diagnostics and B6; no devices."""
from pathlib import Path
import os
import subprocess

import pytest
from panda.tests.board.test_can_irq_snapshot import function

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope='module')
def binaries(tmp_path_factory):
  root = tmp_path_factory.mktemp('can-service')
  high = (ROOT / 'board/drivers/bxcan.h').read_text()
  low = (ROOT / 'board/stm32f4/llbxcan.h').read_text()
  old = subprocess.check_output(['git', '-C', str(ROOT), 'show', '935b5b06ba53d090c91a4b9858bb59eae981b393:board/drivers/bxcan.h'], text=True)
  out = {}
  for name, text in [('current', high), ('baseline', old)]:
    p = root / name
    p.mkdir()
    signatures = ['void can_clear_send(', 'static void can_ack_rx_status(', 'void update_can_health_pkt(',
                  'static void can_sce(', 'void can_rx(']
    bodies = [function(low, 'void llcan_clear_send(')]
    if name == 'current':
      bodies.append(function(text, 'static can_service_record_t can_service_sample('))
    bodies += [function(text, x) for x in signatures]
    (p / 'driver_under_test.h').write_text('\n'.join(bodies))
    binary = p / 'check'
    cmd = [os.environ.get('CXX', 'g++'), '-std=c++17', '-Wall', '-Wextra', '-Werror', '-Wno-unused-function',
           '-Wno-unused-variable', '-Wno-missing-field-initializers', '-fsanitize=undefined', '-fno-sanitize-recover=undefined',
           '-I', str(ROOT), '-I', str(p), '-DCAN_SERVICE_DIAGNOSTICS']
    if name == 'baseline':
      cmd += ['-DBASELINE']
    run = subprocess.run(cmd + [str(Path(__file__).with_suffix('.cpp')), '-o', str(binary)], text=True, capture_output=True)
    assert run.returncode == 0, run.stderr
    out[name] = binary
  return out


@pytest.mark.parametrize('bus', range(3))
@pytest.mark.parametrize('enabled', [0, 1])
@pytest.mark.parametrize('burst', [0, 1])
@pytest.mark.parametrize('forward', [0, 1])
@pytest.mark.parametrize('flipped', [0, 1])
def test_mailbox_copy_order_hooks_w1c_and_dos_can1_burst(binaries, bus, enabled, burst, forward, flipped):
  results = {}
  for name, binary in binaries.items():
    r = subprocess.run([str(binary), 'rx', str(bus), str(enabled), str(burst), str(forward), str(flipped)], text=True, capture_output=True)
    assert r.returncode == 0, r.stderr
    results[name] = r.stdout
  logical_bus = 2 - bus if flipped and bus != 1 else bus
  if not ((bus == 1 or logical_bus == 0) and enabled and burst):
    assert results['baseline'] == results['current']
  else:
    assert 'received=4 lost=0' in results['current']
    assert 'received=3 lost=1' in results['baseline']


@pytest.mark.parametrize('case', ['sce', 'wrap', 'bounded', 'replay', 'phases', 'recent', 'sample'])
def test_sce_before_after_and_diagnostic_limits(binaries, case):
  r = subprocess.run([str(binaries['current']), case], text=True, capture_output=True)
  assert r.returncode == 0, r.stderr


def test_actual_nested_critical_mask_wrap_and_disabled_boot(tmp_path):
  binary = tmp_path / 'critical'
  cmd = [os.environ.get('CC', 'gcc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
         '-DCAN_SERVICE_DIAGNOSTICS', '-fsanitize=undefined', '-fno-sanitize-recover=undefined',
         '-I', str(ROOT), str(Path(__file__).with_name('test_can_service_critical.c')), '-o', str(binary)]
  run = subprocess.run(cmd, text=True, capture_output=True)
  assert run.returncode == 0, run.stderr
  run = subprocess.run([str(binary)], text=True, capture_output=True)
  assert run.returncode == 0, run.stderr
