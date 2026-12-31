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
#define CAN_IRQ_CONTEXT_PREFIX "CAN IRQ context replay v=1"
#define CAN_SERVICE_DEBUG_PREFIX "CAN service replay v=1"
#define CAN_IRQ_CONTEXT_VALID 1U
#define CAN_IRQ_CONTEXT_SILENT 2U
#define CAN_IRQ_CONTEXT_LOOPBACK 4U
#define CAN_IRQ_CONTEXT_DOS_GPIO 8U

// set_safety_mode phases only; RETURNED is not proof of successful hardware
// initialization. Never used to permit traffic or change safety.
#define CAN_IRQ_CONFIG_COLD 0U
#define CAN_IRQ_CONFIG_HOOKS 1U
#define CAN_IRQ_CONFIG_ROUTING 2U
#define CAN_IRQ_CONFIG_CAN_INIT 3U
#define CAN_IRQ_CONFIG_RETURNED 4U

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

// Companion RAM/text record. The B7 capability and 64-byte v1 ABI stay intact.
// GPIO values are configured register state, not an electrical measurement.
typedef struct {
  uint32_t uptime_s;
  uint32_t timer_us;
  uint32_t btr;
  uint32_t mcr;
  uint32_t safety_mode;
  uint32_t safety_param;
  uint32_t init_phase;
  uint32_t config_flags;
  uint32_t pb_moder;
  uint32_t pb_afr0;
  uint32_t pb_afr1;
  uint32_t pb_odr;
  uint32_t pc_odr;
} can_irq_context_t;
