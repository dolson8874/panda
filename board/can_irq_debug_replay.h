#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "board/can_irq_snapshot.h"

#ifdef CAN_SERVICE_DIAGNOSTICS
#include "board/can_service_diagnostics.h"
#define CAN_IRQ_DEBUG_SLOTS (CAN_IRQ_SNAPSHOT_COUNT + CAN_SERVICE_RECORDS)
#else
#define CAN_IRQ_DEBUG_SLOTS CAN_IRQ_SNAPSHOT_COUNT
#endif

// Prepared in the main loop, copied by the existing B6 USB reader. Neither
// formatting nor UART printing is added to the CAN IRQ capture/handler.

typedef struct {
  char text[2U * CAN_IRQ_DEBUG_LINE_BYTES];  // Two separately bounded lines.
  volatile uint16_t length;
  uint16_t offset;
  uint8_t slot;
  uint8_t attempts[CAN_IRQ_DEBUG_SLOTS];
  uint32_t sent_s[CAN_IRQ_DEBUG_SLOTS];
  volatile bool requested;
  bool normal_boundary;
} can_irq_debug_replay_t;

static void can_irq_debug_text(char *out, uint16_t *length, const char *text) {
  while ((*text != '\0') && (*length < CAN_IRQ_DEBUG_LINE_BYTES)) {
    out[*length] = *text;
    *length += 1U;
    text++;
  }
}

static void can_irq_debug_hex(char *out, uint16_t *length, const char *key, uint32_t value) {
  static const char digits[] = "0123456789abcdef";
  can_irq_debug_text(out, length, " ");
  can_irq_debug_text(out, length, key);
  can_irq_debug_text(out, length, "=0x");
  for (uint8_t i = 0U; (i < 8U) && (*length < CAN_IRQ_DEBUG_LINE_BYTES); i++) {
    out[*length] = digits[(value >> ((7U - i) * 4U)) & 15U];
    *length += 1U;
  }
}

static void can_irq_debug_prepare(can_irq_debug_replay_t *state, const can_irq_snapshot_t *records,
                                  const can_irq_context_t *contexts, uint32_t now_s) {
  if (!state->requested || (state->length != 0U)) return;
  // Deliver every newly captured slot before any slot's second bounded pass.
  for (uint8_t pass = 0U; pass < CAN_IRQ_DEBUG_PASSES; pass++) {
    for (uint8_t slot = 0U; slot < CAN_IRQ_SNAPSHOT_COUNT; slot++) {
      if ((state->attempts[slot] != pass) ||
          ((pass != 0U) && ((now_s - state->sent_s[slot]) < CAN_IRQ_DEBUG_REPEAT_S))) continue;
      can_irq_snapshot_t r;
      can_irq_context_t c = {0};
      ENTER_CRITICAL();
      r = records[slot];
      if (contexts != NULL) c = contexts[slot];
      EXIT_CRITICAL();
      if ((r.magic != CAN_IRQ_SNAPSHOT_MAGIC) || (r.version != CAN_IRQ_SNAPSHOT_VERSION) ||
          (r.size != sizeof(r)) || (r.index != slot) || ((r.flags & CAN_IRQ_SNAPSHOT_VALID) == 0U)) continue;
      uint16_t length = 0U;
      can_irq_debug_text(state->text, &length, "\n" CAN_IRQ_DEBUG_PREFIX);
      can_irq_debug_hex(state->text, &length, "slot", slot);
      can_irq_debug_hex(state->text, &length, "pass", pass + 1U);
      can_irq_debug_hex(state->text, &length, "irq", r.irq);
      can_irq_debug_hex(state->text, &length, "fault", r.fault);
      can_irq_debug_hex(state->text, &length, "count", r.count);
      can_irq_debug_hex(state->text, &length, "limit", r.limit);
      can_irq_debug_hex(state->text, &length, "window", r.window);
      can_irq_debug_hex(state->text, &length, "uptime_s", r.uptime_s);
      can_irq_debug_hex(state->text, &length, "timer_us", r.timer_us);
      can_irq_debug_hex(state->text, &length, "ier", r.ier);
      can_irq_debug_hex(state->text, &length, "rf0r", r.rf0r);
      can_irq_debug_hex(state->text, &length, "msr", r.msr);
      can_irq_debug_hex(state->text, &length, "esr", r.esr);
      can_irq_debug_hex(state->text, &length, "nvic_enabled", r.nvic_enabled);
      can_irq_debug_hex(state->text, &length, "nvic_pending", r.nvic_pending);
      can_irq_debug_hex(state->text, &length, "flags", r.flags);
      can_irq_debug_hex(state->text, &length, "can_number", r.can_number);
      if (length >= CAN_IRQ_DEBUG_LINE_BYTES) return;
      can_irq_debug_text(state->text, &length, "\n");
      if (((c.config_flags & CAN_IRQ_CONTEXT_VALID) != 0U) &&
          (c.uptime_s == r.uptime_s) && (c.timer_us == r.timer_us)) {
        uint16_t context_length = 0U;
        char *text = &state->text[length];
        can_irq_debug_text(text, &context_length, CAN_IRQ_CONTEXT_PREFIX);
        can_irq_debug_hex(text, &context_length, "slot", slot);
        can_irq_debug_hex(text, &context_length, "pass", pass + 1U);
        can_irq_debug_hex(text, &context_length, "irq", r.irq);
        can_irq_debug_hex(text, &context_length, "uptime_s", c.uptime_s);
        can_irq_debug_hex(text, &context_length, "timer_us", c.timer_us);
        can_irq_debug_hex(text, &context_length, "btr", c.btr);
        can_irq_debug_hex(text, &context_length, "mcr", c.mcr);
        can_irq_debug_hex(text, &context_length, "safety_mode", c.safety_mode);
        can_irq_debug_hex(text, &context_length, "safety_param", c.safety_param);
        can_irq_debug_hex(text, &context_length, "init_phase", c.init_phase);
        can_irq_debug_hex(text, &context_length, "config_flags", c.config_flags);
        can_irq_debug_hex(text, &context_length, "pb_moder", c.pb_moder);
        can_irq_debug_hex(text, &context_length, "pb_afr0", c.pb_afr0);
        can_irq_debug_hex(text, &context_length, "pb_afr1", c.pb_afr1);
        can_irq_debug_hex(text, &context_length, "pb_odr", c.pb_odr);
        can_irq_debug_hex(text, &context_length, "pc_odr", c.pc_odr);
        if (context_length >= CAN_IRQ_DEBUG_LINE_BYTES) return;
        can_irq_debug_text(text, &context_length, "\n");
        length += context_length;
      }
      // The ISR sees a complete immutable buffer only after this publication.
      ENTER_CRITICAL();
      state->slot = slot;
      state->offset = 0U;
      state->length = length;
      EXIT_CRITICAL();
      return;
    }
  }
}

static uint32_t can_irq_debug_read(can_irq_debug_replay_t *state, uint8_t *out, uint32_t capacity, uint32_t now_s) {
  uint32_t count = 0U;
  while ((count < capacity) && (state->offset < state->length)) {
    out[count] = (uint8_t)state->text[state->offset];
    count++;
    state->offset++;
  }
  if ((state->length != 0U) && (state->offset == state->length)) {
    // Counts bytes handed to USB, not host file delivery or acknowledgement.
    state->attempts[state->slot] += 1U;
    state->sent_s[state->slot] = now_s;
    state->offset = 0U;
    state->length = 0U;
    state->normal_boundary = true;
  }
  return count;
}
