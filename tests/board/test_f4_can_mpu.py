"""Exercise the real F4 receive and MPU tracking functions without a device."""
import os
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
  start = source.index(signature)
  opening = source.index('{', start)
  depth = 0
  for position in range(opening, len(source)):
    depth += (source[position] == '{') - (source[position] == '}')
    if not depth:
      return source[start:position + 1]
  raise AssertionError(signature)


@pytest.fixture(scope='module')
def native(tmp_path_factory):
  path = tmp_path_factory.mktemp('f4-can-mpu')
  mpu = (ROOT / 'board/stm32h7/llmpu.h').read_text()
  tracking = function(mpu, 'void mpu_safety_open(void)') + '\n' + function(mpu, 'void mpu_safety_close(void)')
  rx = function((ROOT / 'board/drivers/bxcan.h').read_text(), 'void can_rx(uint8_t can_number)')
  old = rx.replace('    mpu_safety_open();\n', '').replace('    mpu_safety_close();\n', '')
  assert old != rx
  binaries = {}
  for name, implementation in (('production', rx), ('unprotected', old)):
    folder = path / name
    folder.mkdir()
    (folder / 'mpu_under_test.h').write_text(tracking)
    (folder / 'rx_under_test.h').write_text(implementation)
    binary = folder / 'test'
    flags = [] if name == 'production' else ['-DEXPECT_UNPROTECTED']
    # ARM records a 32-bit diagnostic address; native pointer width is wider.
    # We test the actual tracker/critical scopes, not an emulated MPU/MMIO unit.
    result = subprocess.run([os.environ.get('CC', 'gcc'), '-std=c11', '-Wall', '-Wextra', '-Werror',
                             '-Wno-pointer-to-int-cast', '-fsanitize=undefined', '-fno-sanitize-recover=undefined',
                             '-I', str(folder), *flags, str(Path(__file__).with_name('f4_can_mpu.c')),
                             '-o', str(binary)], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    binaries[name] = binary
  return binaries


@pytest.mark.parametrize('initial', range(4))
@pytest.mark.parametrize('forward_change,receive_change', [(0, 0), (0, 1), (0, 2), (0, 3), (1, 0), (2, 0), (3, 0), (2, 2)])
@pytest.mark.parametrize('forward', [False, True])
def test_hooks_keep_mpu_tracking_and_forwarding_order(native, initial, forward_change, receive_change, forward):
  for binary in native.values():
    result = subprocess.run([str(binary), str(initial), str(forward_change), str(receive_change), str(int(forward))],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
