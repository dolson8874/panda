#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "board/can_irq_snapshot.h"

// F4/DOS measurement only. No CAN/health/USB packet ABI or safety decision.
#define CAN_SERVICE_SCE_COUNT 4U
#define CAN_SERVICE_FIFO_COUNT 6U
#define CAN_SERVICE_RECORDS (CAN_SERVICE_SCE_COUNT + CAN_SERVICE_FIFO_COUNT)
#define CAN_SERVICE_THREAD 0xffffffffU
#define CAN_SERVICE_RECENT_US 1000000U
#define CAN_SERVICE_RX_SAMPLE_MASK 63U
#define CAN_SERVICE_RX_PHASES 4U

typedef struct {
  uint32_t irq;
  uint32_t start_us;
  uint32_t end_us;
  uint32_t duration_us;
} can_service_span_t;

typedef struct {
  uint32_t start_us;
  uint32_t end_us;
  uint32_t samples;
  uint32_t max_us[CAN_SERVICE_RX_PHASES];
  uint32_t sum_us[CAN_SERVICE_RX_PHASES];
} can_service_rx_profile_t;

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
  uint32_t controller;
  uint32_t bus;
  can_service_span_t recent_isr;
  can_service_span_t recent_critical;
  can_service_rx_profile_t rx;
} can_service_record_t;

typedef struct {
  bool enabled;
  uint32_t critical_start_us;
  uint32_t critical_irq;
  can_service_span_t last_isr;
  can_service_span_t peak_isr;
  can_service_span_t peak_critical;
  can_service_span_t tick;
  uint32_t recent_isr_start_us;
  uint32_t recent_critical_start_us;
  can_service_span_t recent_isr;
  can_service_span_t recent_critical;
  uint32_t rx_sequence[3];
  can_service_rx_profile_t rx[3];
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
    if ((end - d->recent_isr_start_us) >= CAN_SERVICE_RECENT_US) {
      d->recent_isr_start_us = end;
      d->recent_isr = d->last_isr;
    } else if (d->last_isr.duration_us > d->recent_isr.duration_us) {
      d->recent_isr = d->last_isr;
    } else {
      // Retain the largest completed ISR within this window.
    }
  }
}

static inline void can_service_record_critical(can_service_diagnostics_t *d, uint32_t end) {
  if (d->enabled) {
    const can_service_span_t span = can_service_span(d->critical_irq, d->critical_start_us, end);
    if (span.duration_us > d->peak_critical.duration_us) {
      d->peak_critical = span;
    }
    if ((end - d->recent_critical_start_us) >= CAN_SERVICE_RECENT_US) {
      d->recent_critical_start_us = end;
      d->recent_critical = span;
    } else if (span.duration_us > d->recent_critical.duration_us) {
      d->recent_critical = span;
    } else {
      // Retain the largest outer critical section within this window.
    }
  }
}

static inline void can_service_record_rx(can_service_diagnostics_t *d, uint8_t controller, const uint32_t times[5]) {
  if (d->enabled && (controller < 3U)) {
    can_service_rx_profile_t *r = &d->rx[controller];
    if ((r->samples == 0U) || ((times[0] - r->start_us) >= CAN_SERVICE_RECENT_US)) {
      *r = (can_service_rx_profile_t){.start_us = times[0]};
    }
    if (r->samples < UINT32_MAX) {
      r->samples += 1U;
    }
    r->end_us = times[4];
    for (uint8_t i = 0U; i < CAN_SERVICE_RX_PHASES; i++) {
      const uint32_t elapsed = times[i + 1U] - times[i];
      if (elapsed > r->max_us[i]) {
        r->max_us[i] = elapsed;
      }
      r->sum_us[i] = (elapsed > (UINT32_MAX - r->sum_us[i])) ? UINT32_MAX : (r->sum_us[i] + elapsed);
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

static inline uint8_t can_service_fifo_bus_slot(const can_service_diagnostics_t *d, uint8_t bus, bool car_mode, uint32_t uptime_s) {
  uint8_t slot = CAN_SERVICE_RECORDS;
  const uint8_t first = (bus == 1U) ? 4U : 7U;
  if ((bus != 0U) && (bus != 1U)) {
    // No observer slots for the other bus.
  } else if (d->records[first].valid == 0U) {
    slot = first;
  } else if (car_mode && (d->records[first + 1U].valid == 0U)) {
    slot = first + 1U;
  } else if ((uptime_s >= 60U) && (d->records[first + 2U].valid == 0U)) {
    slot = first + 2U;
  } else {
    // All selected FIFO observations are already retained.
  }
  // 60s selects a later diagnostic sample only, never an operating deadline.
  return d->enabled ? slot : CAN_SERVICE_RECORDS;
}

static inline uint8_t can_service_fifo_slot(const can_service_diagnostics_t *d, bool car_mode, uint32_t uptime_s) {
  return can_service_fifo_bus_slot(d, 1U, car_mode, uptime_s);
}

static inline void can_service_context(const can_service_diagnostics_t *d, can_service_record_t *r) {
  r->last_isr = d->last_isr;
  r->peak_isr = d->peak_isr;
  r->peak_critical = d->peak_critical;
  r->tick = d->tick;
  const can_service_span_t empty = {0};
  r->recent_isr = ((r->timer_us - d->recent_isr.end_us) < CAN_SERVICE_RECENT_US) ? d->recent_isr : empty;
  r->recent_critical = ((r->timer_us - d->recent_critical.end_us) < CAN_SERVICE_RECENT_US) ? d->recent_critical : empty;
  if ((r->controller < 3U) && ((r->timer_us - d->rx[r->controller].end_us) < CAN_SERVICE_RECENT_US)) {
    r->rx = d->rx[r->controller];
  }
}
