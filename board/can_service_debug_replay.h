#pragma once

#include "board/can_irq_debug_replay.h"

static uint16_t can_service_debug_format(char *text, const can_service_record_t *record, uint8_t index) {
  uint16_t length = 0U;
  can_irq_debug_text(text, &length, "\n" CAN_SERVICE_DEBUG_PREFIX);
  can_irq_debug_hex(text, &length, "slot", index);
  can_irq_debug_hex(text, &length, "kind", (index < CAN_SERVICE_SCE_COUNT) ? 1U : 2U);
  can_irq_debug_hex(text, &length, "uptime_s", record->uptime_s);
  can_irq_debug_hex(text, &length, "timer_us", record->timer_us);
  can_irq_debug_hex(text, &length, "safety", record->safety_mode);
  can_irq_debug_hex(text, &length, "window", record->window);
  can_irq_debug_hex(text, &length, "count", record->count);
  can_irq_debug_hex(text, &length, "ier", record->ier);
  can_irq_debug_hex(text, &length, "rf0r", record->rf0r);
  can_irq_debug_hex(text, &length, "msr", record->msr);
  can_irq_debug_hex(text, &length, "esr", record->esr);
  if (index < CAN_SERVICE_SCE_COUNT) {
    can_irq_debug_hex(text, &length, "done_us", record->done_us);
    can_irq_debug_hex(text, &length, "post_rf0r", record->after_rf0r);
    can_irq_debug_hex(text, &length, "post_msr", record->after_msr);
    can_irq_debug_hex(text, &length, "post_esr", record->after_esr);
  }  // FIFO samples have no post-handler observation; do not report zeros as one.
  can_irq_debug_hex(text, &length, "last_irq", record->last_isr.irq);
  can_irq_debug_hex(text, &length, "last_us", record->last_isr.duration_us);
  can_irq_debug_hex(text, &length, "last_end", record->last_isr.end_us);
  can_irq_debug_hex(text, &length, "peak_irq", record->peak_isr.irq);
  can_irq_debug_hex(text, &length, "peak_us", record->peak_isr.duration_us);
  can_irq_debug_hex(text, &length, "peak_end", record->peak_isr.end_us);
  can_irq_debug_hex(text, &length, "crit_irq", record->peak_critical.irq);
  can_irq_debug_hex(text, &length, "crit_us", record->peak_critical.duration_us);
  can_irq_debug_hex(text, &length, "crit_end", record->peak_critical.end_us);
  can_irq_debug_hex(text, &length, "tick_us", record->tick.duration_us);
  can_irq_debug_hex(text, &length, "tick_end", record->tick.end_us);
  can_irq_debug_text(text, &length, "\n");
  return length;
}

static uint16_t can_service_debug_profile(char *text, const can_service_record_t *record, uint8_t index) {
  uint16_t length = 0U;
  can_irq_debug_text(text, &length, "\n" CAN_SERVICE_DEBUG_PREFIX);
  can_irq_debug_hex(text, &length, "stage_profile", 1U);
  can_irq_debug_hex(text, &length, "slot", index);
  can_irq_debug_hex(text, &length, "controller", record->controller);
  can_irq_debug_hex(text, &length, "bus", record->bus);
  can_irq_debug_hex(text, &length, "timer_us", record->timer_us);
  can_irq_debug_hex(text, &length, "irq", record->recent_isr.irq);
  can_irq_debug_hex(text, &length, "us", record->recent_isr.duration_us);
  can_irq_debug_hex(text, &length, "end", record->recent_isr.end_us);
  can_irq_debug_hex(text, &length, "ci", record->recent_critical.irq);
  can_irq_debug_hex(text, &length, "cu", record->recent_critical.duration_us);
  can_irq_debug_hex(text, &length, "ce", record->recent_critical.end_us);
  can_irq_debug_hex(text, &length, "mask", CAN_SERVICE_RX_SAMPLE_MASK);
  can_irq_debug_hex(text, &length, "start", record->rx.start_us);
  can_irq_debug_hex(text, &length, "last", record->rx.end_us);
  can_irq_debug_hex(text, &length, "n", record->rx.samples);
  can_irq_debug_hex(text, &length, "copy_max", record->rx.max_us[0]);
  can_irq_debug_hex(text, &length, "fwd_max", record->rx.max_us[1]);
  can_irq_debug_hex(text, &length, "safety_max", record->rx.max_us[2]);
  can_irq_debug_hex(text, &length, "queue_max", record->rx.max_us[3]);
  can_irq_debug_hex(text, &length, "copy_sum", record->rx.sum_us[0]);
  can_irq_debug_hex(text, &length, "fwd_sum", record->rx.sum_us[1]);
  can_irq_debug_hex(text, &length, "safety_sum", record->rx.sum_us[2]);
  can_irq_debug_hex(text, &length, "queue_sum", record->rx.sum_us[3]);
  can_irq_debug_text(text, &length, "\n");
  return length;
}

// Share the existing prepared buffer/B6 owner. No print or format in an ISR.
static void can_service_debug_prepare(can_irq_debug_replay_t *state, const can_service_diagnostics_t *d, uint32_t now_s) {
  if (d->enabled && state->requested && (state->length == 0U)) {
    bool prepared = false;
    for (uint8_t pass = 0U; (pass < CAN_IRQ_DEBUG_PASSES) && !prepared; pass++) {
      for (uint8_t index = 0U; (index < CAN_SERVICE_RECORDS) && !prepared; index++) {
        const uint8_t slot = CAN_IRQ_SNAPSHOT_COUNT + index;
        if ((state->attempts[slot] != pass) ||
            ((pass != 0U) && ((now_s - state->sent_s[slot]) < CAN_IRQ_DEBUG_REPEAT_S))) continue;
        can_service_record_t r;
        ENTER_CRITICAL();
        r = d->records[index];
        EXIT_CRITICAL();
        if (r.valid != 0U) {
          uint16_t length = can_service_debug_format(state->text, &r, index);
          if (length < CAN_IRQ_DEBUG_LINE_BYTES) {
            const uint16_t profile_length = can_service_debug_profile(&state->text[length], &r, index);
            if (profile_length >= CAN_IRQ_DEBUG_LINE_BYTES) continue;
            length += profile_length;
            // Identical text on both bounded passes permits host dedup.
            ENTER_CRITICAL();
            state->slot = slot;
            state->offset = 0U;
            state->length = length;
            EXIT_CRITICAL();
            prepared = true;
          }
        }
      }
    }
  }
}
