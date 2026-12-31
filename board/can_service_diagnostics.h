#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "board/can_irq_snapshot.h"

// F4/DOS measurement only. No CAN/health/USB packet ABI or safety decision.
#define CAN_SERVICE_SCE_COUNT 4U
#define CAN_SERVICE_FIFO_COUNT 3U
#define CAN_SERVICE_RECORDS (CAN_SERVICE_SCE_COUNT + CAN_SERVICE_FIFO_COUNT)
#define CAN_SERVICE_THREAD 0xffffffffU

typedef struct {
  uint32_t irq;
  uint32_t start_us;
  uint32_t end_us;
  uint32_t duration_us;
} can_service_span_t;

typedef struct {
  uint32_t valid;
  uint32_t uptime_s;
  uint32_t timer_us;
  uint32_t done_us;
  uint32_t safety_mode;
  uint32_t window;
  uint32_t count;
  uint32_t ier;
  uint32_t rf0r;
  uint32_t msr;
  uint32_t esr;
  uint32_t after_rf0r;
  uint32_t after_msr;
  uint32_t after_esr;
  can_service_span_t last_isr;
  can_service_span_t peak_isr;
  can_service_span_t peak_critical;
  can_service_span_t tick;
} can_service_record_t;

typedef struct {
  bool enabled;
  uint32_t critical_start_us;
  uint32_t critical_irq;
  can_service_span_t last_isr;
  can_service_span_t peak_isr;
  can_service_span_t peak_critical;
  can_service_span_t tick;
  can_service_record_t records[CAN_SERVICE_RECORDS];
} can_service_diagnostics_t;

static inline can_service_span_t can_service_span(uint32_t irq, uint32_t start, uint32_t end) {
  const can_service_span_t span = {.irq = irq, .start_us = start, .end_us = end, .duration_us = end - start};
  return span;  // Unsigned MCU timer wrap; brackets, not a latency/WCET proof.
}

static inline void can_service_record_isr(can_service_diagnostics_t *d, uint32_t irq, uint32_t start, uint32_t end) {
  if (d->enabled) {
    d->last_isr = can_service_span(irq, start, end);
    if (d->last_isr.duration_us > d->peak_isr.duration_us) {
      d->peak_isr = d->last_isr;
    }
  }
}

static inline void can_service_record_critical(can_service_diagnostics_t *d, uint32_t end) {
  if (d->enabled) {
    const can_service_span_t span = can_service_span(d->critical_irq, d->critical_start_us, end);
    if (span.duration_us > d->peak_critical.duration_us) {
      d->peak_critical = span;
    }
  }
}

static inline uint8_t can_service_sce_slot(const can_service_diagnostics_t *d, uint32_t count, uint32_t limit) {
  uint8_t slot = CAN_SERVICE_RECORDS;
  if (count == 1U) {
    slot = 0U;
  } else if (count == 2U) {
    slot = 1U;
  } else if ((limit < (UINT32_MAX - 2U)) && (count == (limit + 1U))) {
    slot = 2U;
  } else if ((limit < (UINT32_MAX - 2U)) && (count == (limit + 2U))) {
    slot = 3U;
  } else {
    // Other IRQ counts are not retained.
  }
  if (!d->enabled || ((slot < CAN_SERVICE_RECORDS) && (d->records[slot].valid != 0U))) {
    slot = CAN_SERVICE_RECORDS;
  }
  return slot;
}

static inline uint8_t can_service_fifo_slot(const can_service_diagnostics_t *d, bool car_mode, uint32_t uptime_s) {
  uint8_t slot = CAN_SERVICE_RECORDS;
  if (d->records[4].valid == 0U) {
    slot = 4U;
  } else if (car_mode && (d->records[5].valid == 0U)) {
    slot = 5U;
  } else if ((uptime_s >= 60U) && (d->records[6].valid == 0U)) {
    slot = 6U;
  } else {
    // All selected FIFO observations are already retained.
  }
  // 60s selects a later diagnostic sample only, never an operating deadline.
  return d->enabled ? slot : CAN_SERVICE_RECORDS;
}

static inline void can_service_context(const can_service_diagnostics_t *d, can_service_record_t *r) {
  r->last_isr = d->last_isr;
  r->peak_isr = d->peak_isr;
  r->peak_critical = d->peak_critical;
  r->tick = d->tick;
}
