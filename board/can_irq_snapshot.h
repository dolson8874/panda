#pragma once

#include <stdint.h>

// Optional read-only diagnostic, separate from the health/CAN packet ABI.
// All multibyte values are little-endian. MCU timer_us wraps at 2^32.
#define CAN_IRQ_SNAPSHOT_REQUEST 0xb7U
#define CAN_IRQ_SNAPSHOT_MAGIC 0x51524943U  // "CIRQ"
#define CAN_IRQ_SNAPSHOT_VERSION 1U
#define CAN_IRQ_SNAPSHOT_COUNT 9U
#define CAN_IRQ_SNAPSHOT_VALID 1U
#define CAN_IRQ_SNAPSHOT_POWER_SAVE 2U
#define CAN_IRQ_SNAPSHOT_FLIPPED 4U

// Optional text replay over the existing debug reader, not a new USB ABI.
#define CAN_IRQ_DEBUG_LINE_BYTES 512U
#define CAN_IRQ_DEBUG_PASSES 2U
#define CAN_IRQ_DEBUG_REPEAT_S 2U
#define CAN_IRQ_DEBUG_PREFIX "CAN IRQ snapshot replay v=1"

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t version;
  uint8_t record_size;
  uint8_t capacity;
  uint8_t supported;
} can_irq_snapshot_info_t;

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t version;
  uint8_t size;
  uint8_t index;
  uint8_t flags;
  uint32_t irq;
  uint32_t count;
  uint32_t limit;
  uint32_t window;
  uint32_t uptime_s;
  uint32_t timer_us;
  uint32_t ier;
  uint32_t rf0r;
  uint32_t msr;
  uint32_t esr;
  uint32_t nvic_enabled;
  uint32_t nvic_pending;
  uint32_t fault;
  uint32_t can_number;  // hardware controller index 0..2, not a Panda wire bus
} can_irq_snapshot_t;
