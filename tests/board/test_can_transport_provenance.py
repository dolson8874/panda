"""Native USB assembler observations only; no board, USB handle or safety enable.

Compile the real common assembler with can_send replaced by a bounded capture
callback. A captured packet means assembled, not safety accepted, queued on a
real MCU, CAN transmitted or received/acknowledged by an ECU.
"""
import ctypes
import os
from pathlib import Path
import subprocess

import pytest

from panda import pack_can_buffer

ROOT = Path(__file__).resolve().parents[2]
FRAMES = [(0x1F1, bytes.fromhex('5078563412e803cc'), 1), (0x1F1, bytes.fromhex('6078563412000031'), 1)]
WIRE = b''.join(pack_can_buffer(FRAMES))


@pytest.fixture(scope='module')
def native(tmp_path_factory):
  directory = tmp_path_factory.mktemp('can-assembler-provenance')
  source = directory / 'probe.c'
  source.write_text('''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "board/can.h"
#define MIN(a,b) (((a) < (b)) ? (a) : (b))
#define MAX_CAN_MSGS_PER_USB_BULK_TRANSFER 1U
#define MAX_CAN_MSGS_PER_SPI_BULK_TRANSFER 1U
static CANPacket_t captured[32];
static unsigned captured_count;
static int can_rx_q;
static bool can_pop(int *q, CANPacket_t *packet) { (void)q; (void)packet; return false; }
static bool can_tx_check_min_slots_free(uint32_t slots) { (void)slots; return true; }
static void can_tx_comms_resume_usb(void) { }
static void can_tx_comms_resume_spi(void) { }
static void can_send(CANPacket_t *packet, uint8_t bus, bool skip) {
  (void)bus; (void)skip; assert(captured_count < 32U); captured[captured_count++] = *packet;
}
void refresh_can_tx_slots_available(void);
#include "board/can_comms.h"
void reset_probe(void) { captured_count = 0U; comms_can_reset(); }
unsigned assembled(void) { return captured_count; }
unsigned partial_bytes(void) { return can_write_buffer.ptr; }
unsigned packet_address(unsigned i) { assert(i < captured_count); return captured[i].addr; }
unsigned packet_bus(unsigned i) { assert(i < captured_count); return captured[i].bus; }
void packet_data(unsigned i, uint8_t *out) { assert(i < captured_count); memcpy(out, captured[i].data, 8U); }
''')
  output = directory / 'probe.so'
  subprocess.run([os.environ.get('CC', 'gcc'), '-shared', '-fPIC', '-std=c11', '-Wall', '-Wextra', '-Werror',
                  '-fsanitize=undefined', '-fno-sanitize-recover=undefined', '-I', str(ROOT),
                  '-I', str(ROOT.parent / 'opendbc_repo'), str(source), '-o', str(output)],
                 capture_output=True, text=True, check=True)
  library = ctypes.CDLL(str(output))
  library.comms_can_write.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
  library.comms_can_write.restype = None
  library.comms_can_reset.restype = None
  library.reset_probe.restype = None
  for name in ('assembled', 'partial_bytes'):
    getattr(library, name).restype = ctypes.c_uint
  for name in ('packet_address', 'packet_bus'):
    getattr(library, name).argtypes = [ctypes.c_uint]
    getattr(library, name).restype = ctypes.c_uint
  library.packet_data.argtypes = [ctypes.c_uint, ctypes.POINTER(ctypes.c_uint8)]
  library.packet_data.restype = None
  return library


def observed(native):
  result = []
  for index in range(native.assembled()):
    data = (ctypes.c_uint8 * 8)()
    native.packet_data(index, data)
    result.append((native.packet_address(index), bytes(data), native.packet_bus(index)))
  return result


@pytest.mark.parametrize('split', range(29))
def test_every_classic_packet_split_preserves_order_and_payload(native, split):
  native.reset_probe()
  native.comms_can_write(WIRE[:split], split)
  native.comms_can_write(WIRE[split:], len(WIRE) - split)
  assert observed(native) == FRAMES and native.partial_bytes() == 0


def test_bytewise_bulk_fragments_are_not_packet_boundaries(native):
  native.reset_probe()
  for byte in WIRE:
    native.comms_can_write(bytes([byte]), 1)
  assert observed(native) == FRAMES


@pytest.mark.parametrize('prefix', range(29))
def test_error_after_prefix_does_not_undo_already_assembled_complete_records(native, prefix):
  native.reset_probe()
  native.comms_can_write(WIRE[:prefix], prefix)
  assert observed(native) == FRAMES[:prefix // 14]
  assert native.partial_bytes() == prefix % 14
  # Host returning an error performs no implicit rollback inside this assembler.
  before = native.assembled()
  native.comms_can_reset()
  assert native.assembled() == before and native.partial_bytes() == 0


@pytest.mark.parametrize('partial', range(1, 14))
def test_comms_reset_drops_partial_bytes_before_new_connection_data(native, partial):
  native.reset_probe()
  native.comms_can_write(WIRE[:partial], partial)
  assert native.assembled() == 0 and native.partial_bytes() == partial
  native.comms_can_reset()
  second = WIRE[14:]
  native.comms_can_write(second, len(second))
  assert observed(native) == FRAMES[1:] and native.partial_bytes() == 0


def test_brand_formatter_survives_actual_assembler_without_transmission(native):
  from opendbc.can.packer import CANPacker
  from opendbc.car.landrover.defender_longitudinal_can import DefenderLongitudinalPacker, RequestKind
  from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, MESSAGE, FixtureFrame, RequestCodec

  formatter = DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=1)
  intents = [(RequestKind.INACTIVE, 0, 0), (RequestKind.ACTIVE, 1, 1),
             (RequestKind.ACTIVE, 2, 1), (RequestKind.CANCEL, 2, 0)]
  messages = [formatter.pack(kind=kind, sequence=seq, activation_id=1, acceleration_mps2=value)
              for kind, seq, value in intents]
  frames = [tuple(message) for message in messages]
  wire = b''.join(pack_can_buffer(frames))
  reference = RequestCodec()
  for split in range(len(wire) + 1):
    native.reset_probe()
    native.comms_can_write(wire[:split], split)
    native.comms_can_write(wire[split:], len(wire) - split)
    assert observed(native) == frames and native.partial_bytes() == 0
    decoded = [reference.unpack(FixtureFrame(address, data, bus)) for address, data, bus in observed(native)]
    assert [(int(frame.kind), frame.sequence, frame.acceleration_mps2) for frame in decoded] == intents


def test_brand_formatter_partial_reset_never_reassembles_an_old_active(native):
  from opendbc.can.packer import CANPacker
  from opendbc.car.landrover.defender_longitudinal_can import DefenderLongitudinalPacker, RequestKind
  from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, MESSAGE

  formatter = DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=1)
  inactive = tuple(formatter.pack(kind=RequestKind.INACTIVE, sequence=0, activation_id=1, acceleration_mps2=0))
  active = tuple(formatter.pack(kind=RequestKind.ACTIVE, sequence=1, activation_id=1, acceleration_mps2=1))
  cancel = tuple(formatter.pack(kind=RequestKind.CANCEL, sequence=1, activation_id=1, acceleration_mps2=0))
  pending = b''.join(pack_can_buffer([inactive, active]))
  native.reset_probe()
  native.comms_can_write(pending[:19], 19)
  assert observed(native) == [inactive] and native.partial_bytes() == 5
  native.comms_can_reset()
  cancellation = b''.join(pack_can_buffer([cancel]))
  native.comms_can_write(cancellation, len(cancellation))
  assert observed(native) == [inactive, cancel] and native.partial_bytes() == 0


def test_local_latest_target_and_cancel_feed_real_assembler_without_old_pending_target(native):
  from opendbc.can.packer import CANPacker
  from opendbc.car.landrover.defender_longitudinal_can import DefenderLongitudinalPacker, RequestKind
  from opendbc.car.landrover.defender_longitudinal_pending import DefenderLongitudinalPending
  from opendbc.car.landrover.tests.longitudinal_fixture import FIXTURE_DBC, MESSAGE, FixtureFrame, RequestCodec

  formatter = DefenderLongitudinalPacker(CANPacker(str(FIXTURE_DBC)), message_name=MESSAGE, bus=1)
  pending = DefenderLongitudinalPending(max_origin_age_ns=100)  # Synthetic bound, not an operational TTL.
  frames = [tuple(formatter.pack(kind=RequestKind.INACTIVE, sequence=0, activation_id=1, acceleration_mps2=0))]
  assert pending.offer(1, generated_ns=10, now_ns=10)
  assert pending.offer(2, generated_ns=11, now_ns=11)
  for sequence, now in ((1, 12), (2, 14), (3, 17)):
    if sequence == 2:
      assert pending.offer(2, generated_ns=13, now_ns=13)
    elif sequence == 3:
      assert pending.offer(9, generated_ns=15, now_ns=15)
      assert pending.cancel(generated_ns=16, now_ns=16)
      assert not pending.offer(9, generated_ns=17, now_ns=17)
    request = pending.take(now_ns=now)
    frames.append(tuple(formatter.pack(kind=request.kind, sequence=sequence, activation_id=1,
                                       acceleration_mps2=request.acceleration_mps2)))
  assert pending.take(now_ns=18) is None
  wire = b''.join(pack_can_buffer(frames))
  codec = RequestCodec()
  for split in range(len(wire) + 1):
    native.reset_probe()
    native.comms_can_write(wire[:split], split)
    native.comms_can_write(wire[split:], len(wire) - split)
    assert observed(native) == frames and native.partial_bytes() == 0
    decoded = [codec.unpack(FixtureFrame(address, data, bus)) for address, data, bus in observed(native)]
    assert [(int(frame.kind), frame.sequence, frame.acceleration_mps2) for frame in decoded] == [
      (0, 0, 0), (1, 1, 2), (1, 2, 2), (2, 3, 0),
    ]
