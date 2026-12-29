#pragma once

#include <stdint.h>

// A separate selector in the existing optional 0xb7 read; health/CIRQ v1 unchanged.
#define RELAY_READBACK_SELECTOR 0xfffeU
#define RELAY_READBACK_MAGIC 0x594c4552U  // "RELY", little endian
#define RELAY_READBACK_FIRST_VALID 1U
#define RELAY_READBACK_MISMATCH 2U
#define RELAY_READBACK_RECOVERED 4U
#define RELAY_READBACK_EVALUATED 8U

typedef struct __attribute__((packed)) {
  uint32_t magic;
  uint8_t version;
  uint8_t size;
  uint8_t flags;
  uint8_t harness_status;
  uint32_t first_uptime_s;
  uint32_t first_timer_us;
  uint32_t last_uptime_s;
  uint32_t last_timer_us;
  uint32_t consecutive;
  uint32_t recoveries;
  // pin: MODER[1:0], ODR[2], IDR[3], OTYPER[4], PUPDR[6:5], pin number[12:8].
  uint32_t first_pin1;
  uint32_t first_pin2;
  uint32_t last_pin1;
  uint32_t last_pin2;
  // context: harness orientation[1:0], relay driven[2], ADC lock[3].
  uint32_t first_context;
  uint32_t last_context;
  uint32_t first_rx_overflow;
  uint32_t last_rx_overflow;
} relay_readback_snapshot_t;
