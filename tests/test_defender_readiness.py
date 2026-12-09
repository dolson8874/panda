"""Native safety plus the health bit packing extracted from main_comms.h."""
from pathlib import Path
import subprocess

from opendbc.car import structs
from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.safety.tests.libsafety import libsafety_py


def test_health_reports_actual_lateral_permission(tmp_path):
  import opendbc
  root = Path(__file__).resolve().parents[1]
  source = (root / 'board/main_comms.h').read_text()
  start = source.index('  bool lateral_ready =')
  end = source.index('\n\n  return sizeof(*health);', start)
  body = source[start:end]
  native = tmp_path / 'health.c'
  native.write_text('''#include "opendbc/safety/tests/libsafety/safety.c"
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
  safety.mads_apply_alternative_experience(3072)

  def rx(us, address, bus, data):
    safety.set_timer(us)
    safety.safety_rx_hook(libsafety_py.make_CANPacket(address, bus, data))

  def hud(count, on):
    data = bytes([(0x30 if on else 0xC0) | count, 3 if on else 6, 80, 0, 0, 0, 0])
    return bytes([defender_crc(data[:4])]) + data

  rx(1, 0x1FB, 1, hud(0, False))
  rx(5_001, 0x24, 0, bytes(8))
  rx(10_001, 0x24, 0, bytes(7) + b'\x20')
  assert safety.defender_health_test() == 0
  rx(50_001, 0x1FB, 1, hud(1, True))
  assert safety.defender_health_test() == 3
  rx(60_001, 0x84, 0, bytes(2) + b'\x40' + bytes(5))
  assert safety.defender_health_test() == 0
  rx(70_001, 0x84, 0, bytes(8))
  assert safety.defender_health_test() == 0
  # Deliberately separate PCM permission from actual MADS permission.
  safety.set_controls_allowed(True)
  assert safety.defender_health_test() == 2
  safety.set_timer(250_001)
  assert safety.defender_health_test() == 0
  assert safety.set_safety_hooks(structs.CarParams.SafetyModel.landrover, 3) == 0
  safety.set_controls_allowed(True)
  assert safety.defender_health_test() == 3  # Existing independent health API is unchanged.
