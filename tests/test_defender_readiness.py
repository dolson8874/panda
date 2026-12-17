"""Native safety plus the health bit packing extracted from main_comms.h."""
from pathlib import Path
import subprocess

import pytest

from opendbc.car import structs
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from opendbc.safety.tests.libsafety import libsafety_py

LATERAL_ALLOWED = 1
PCM_ALLOWED = 2
BUTTON_ON = bytes(7) + b'\x20'
BRAKE_ON = bytes(2) + b'\x40' + bytes(5)


@pytest.fixture
def health(tmp_path):
  import opendbc
  root = Path(__file__).resolve().parents[1]
  source = (root / 'board/main_comms.h').read_text()
  start = source.index('  bool lateral_ready =')
  end = source.index('\n\n  return sizeof(*health);', start)
  body = source[start:end]
  native = tmp_path / 'health.c'
  native.write_text('''#include "opendbc/safety/tests/libsafety/safety.c"
#define mpu_safety_open() ((void)0)
#define mpu_safety_close() ((void)0)
uint8_t defender_health_test(void) {
struct { uint8_t controls_allowed_sp_pkt; } output;
__typeof__(output) *health = &output;
''' + body + '\nreturn health->controls_allowed_sp_pkt;\n}\n')
  library = tmp_path / 'health.so'
  subprocess.run(['cc', '-shared', '-fPIC', '-std=gnu11', '-Wall', '-Wextra', '-Werror',
                  '-Wno-pointer-to-int-cast', '-DALLOW_DEBUG', '-fsanitize=undefined',
                  '-fno-sanitize-recover=undefined', '-I', str(opendbc.INCLUDE_PATH), str(native), '-o', str(library)], check=True)
  ffi = libsafety_py.ffi
  ffi.cdef('uint8_t defender_health_test(void);', override=True)
  safety = ffi.dlopen(str(library))
  assert safety.set_safety_hooks(structs.CarParams.SafetyModel.landrover, 7) == 0
  safety.init_tests()
  safety.mads_apply_alternative_experience(AE.ENABLE_MADS | AE.MADS_DISENGAGE_LATERAL_ON_BRAKE)

  def rx(us, address, bus, data):
    safety.set_timer(us)
    safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def hud(count, on):
    data = bytes([(0x30 if on else 0xC0) | count, 3 if on else 6, 80, 0, 0, 0, 0])
    return bytes([defender_crc(data[:4])]) + data

  return safety, rx, hud


def test_health_reports_actual_lateral_permission(health):
  safety, rx, hud = health
  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, bytes(8))
  assert safety.defender_health_test() == 0
  rx(10_001, 0x24, 0, BUTTON_ON)
  # A deliberate LKAS edge can enable MADS independently of inactive ACC.
  assert safety.defender_health_test() == LATERAL_ALLOWED
  rx(50_001, 0x1FB, 1, hud(1, True))
  assert safety.defender_health_test() == LATERAL_ALLOWED | PCM_ALLOWED
  rx(60_001, 0x84, 0, BRAKE_ON)
  assert safety.defender_health_test() == 0
  rx(70_001, 0x84, 0, bytes(8))
  assert safety.defender_health_test() == 0
  # Deliberately separate PCM permission from actual MADS permission.
  safety.set_controls_allowed(True)
  assert safety.defender_health_test() == PCM_ALLOWED
  safety.set_timer(250_001)
  assert safety.defender_health_test() == 0
  assert safety.set_safety_hooks(structs.CarParams.SafetyModel.landrover, 3) == 0
  safety.set_controls_allowed(True)
  assert safety.defender_health_test() == LATERAL_ALLOWED | PCM_ALLOWED  # Legacy independent health API is unchanged.


@pytest.mark.parametrize('initial_on', [False, True])
def test_each_latched_button_edge_toggles_but_held_reports_do_not(health, initial_on):
  safety, rx, hud = health
  initial = BUTTON_ON if initial_on else bytes(8)
  changed = bytes(8) if initial_on else BUTTON_ON
  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, initial)
  rx(10_001, 0x24, 0, initial)
  assert safety.defender_health_test() == 0
  rx(20_001, 0x24, 0, changed)
  assert safety.defender_health_test() == LATERAL_ALLOWED
  rx(30_001, 0x24, 0, changed)
  assert safety.defender_health_test() == LATERAL_ALLOWED
  rx(40_001, 0x24, 0, initial)
  assert safety.defender_health_test() == 0


def test_startup_acc_on_is_not_a_new_lateral_request(health):
  safety, rx, hud = health
  rx(1, 0x1FB, 1, hud(0, True))
  rx(5_001, 0x24, 0, BUTTON_ON)
  rx(10_001, 0x24, 0, BUTTON_ON)
  assert safety.defender_health_test() == 0


def test_brake_release_and_held_acc_require_a_new_acc_edge(health):
  safety, rx, hud = health
  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, BUTTON_ON)
  rx(10_001, 0x1FB, 1, hud(1, True))
  assert safety.defender_health_test() == LATERAL_ALLOWED | PCM_ALLOWED
  rx(20_001, 0x84, 0, BRAKE_ON)
  assert safety.defender_health_test() == 0
  rx(30_001, 0x84, 0, bytes(8))
  assert safety.defender_health_test() == 0
  rx(40_001, 0x1FB, 1, hud(2, True))
  rx(50_001, 0x24, 0, BUTTON_ON)
  # A held ACC report is not a new request; the link gate keeps permission off.
  assert safety.defender_health_test() == 0
  rx(60_001, 0x1FB, 1, hud(3, False))
  assert safety.defender_health_test() == 0
  rx(70_001, 0x1FB, 1, hud(4, True))
  assert safety.defender_health_test() == LATERAL_ALLOWED | PCM_ALLOWED


@pytest.mark.parametrize('fault', ['crc', 'timeout'])
def test_fault_recovery_does_not_reuse_the_old_button_request(health, fault):
  safety, rx, hud = health
  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, bytes(8))
  rx(10_001, 0x24, 0, BUTTON_ON)
  assert safety.defender_health_test() == LATERAL_ALLOWED
  if fault == 'crc':
    corrupt = bytearray(hud(1, False))
    corrupt[0] ^= 1
    rx(20_001, 0x1FB, 1, bytes(corrupt))
    recovered_at = 30_001
  else:
    safety.set_timer(200_001)
    recovered_at = 210_001
  assert safety.defender_health_test() == 0
  rx(recovered_at, 0x1FB, 1, hud(1, False))
  rx(recovered_at + 5_000, 0x24, 0, BUTTON_ON)
  rx(recovered_at + 10_000, 0x24, 0, BUTTON_ON)
  assert safety.defender_health_test() == 0
  rx(recovered_at + 20_000, 0x24, 0, bytes(8))
  assert safety.defender_health_test() == LATERAL_ALLOWED


def test_button_timeout_clears_lateral_with_fresh_acc(health):
  safety, rx, hud = health
  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, bytes(8))
  rx(10_001, 0x24, 0, BUTTON_ON)
  rx(100_001, 0x1FB, 1, hud(1, True))
  rx(200_001, 0x1FB, 1, hud(2, True))
  rx(300_001, 0x1FB, 1, hud(3, True))
  assert safety.defender_health_test() == LATERAL_ALLOWED | PCM_ALLOWED
  safety.set_timer(310_001)
  assert safety.defender_health_test() == PCM_ALLOWED
