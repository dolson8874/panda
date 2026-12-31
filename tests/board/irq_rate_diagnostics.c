// Actual interrupt/fault headers with native register and logging mocks.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define BOARD_DRIVERS_DRIVERS_H
#define BOARD_SYS_SYS_H
#define ENTER_CRITICAL() do {} while (0)
#define EXIT_CRITICAL() do {} while (0)
#define NUM_INTERRUPTS 163U
#define FAULT_INTERRUPT_RATE_CAN_1 (1U << 2)
#define FAULT_INTERRUPT_RATE_CAN_2 (1U << 3)
#define FAULT_INTERRUPT_RATE_CAN_3 (1U << 4)
#define FAULT_INTERRUPT_RATE_USB (1U << 15)
#define FAULT_REGISTER_DIVERGENT (1U << 18)
#define FAULT_UNUSED_INTERRUPT_HANDLED (1U << 1)
#define FAULT_TIMER (1U << 29)
#define FAULT_INTERRUPT_MISSING (1U << 17)
#define PERMANENT_FAULTS 0U
#define FAULT_STATUS_NONE 0U
#define FAULT_STATUS_TEMPORARY 1U
#define FAULT_STATUS_PERMANENT 2U
#define fault_occurred_value(f, v) fault_occurred_at((f), (v), "native")
typedef int IRQn_Type;
typedef struct {
  void (*handler)(void);
  uint32_t call_counter, call_rate, max_call_rate, min_call_rate, call_rate_fault;
} interrupt;
typedef struct { uint32_t unused; } timer_check_t;
static struct { uint32_t ISER[8]; uint8_t IP[240]; } nvic;
#define NVIC (&nvic)
static struct { uint32_t SR; } timer;
#define INTERRUPT_TIMER (&timer)
static unsigned handled;
static uint32_t clock_us;
static char output[16384];
static size_t output_size;
void print(const char *s) {
  size_t len = strlen(s); assert(output_size + len < sizeof(output));
  memcpy(output + output_size, s, len + 1U); output_size += len;
}
void puth(uint32_t n) { char b[16]; (void)snprintf(b, sizeof(b), "%x", n); print(b); }
void fault_safe_state(void) { assert(false); }
void NVIC_EnableIRQ(int n) { nvic.ISER[n >> 5] |= 1U << (n & 31); }
void NVIC_DisableIRQ(int n) { nvic.ISER[n >> 5] &= ~(1U << (n & 31)); }
uint32_t __RBIT(uint32_t n) {
  uint32_t r = 0U;
  for (unsigned i = 0U; i < 32U; i++) { r = (r << 1) | (n & 1U); n >>= 1; }
  return r;
}
#define __CLZ(n) __builtin_clz(n)
unsigned __get_IPSR(void) { return 0U; }
uint32_t microsecond_timer_get(void) { return clock_us++; }
uint32_t get_ts_elapsed(uint32_t a, uint32_t b) { return a - b; }
bool timer_check(timer_check_t *t, uint32_t *dt) { (void)t; (void)dt; return false; }
void interrupt_timer_init(void) {}
#include "board/sys/faults.h"
#if defined(STM32F4) && !defined(BOOTSTUB)
void can_irq_snapshot_capture(IRQn_Type irq, uint32_t count, uint32_t limit, uint32_t window) {
  (void)irq; (void)window; assert(count > limit);
}
#endif
#ifdef CAN_SERVICE_DIAGNOSTICS
#include "board/can_service_diagnostics.h"
static can_service_diagnostics_t can_service_diagnostics;
#endif
#include "interrupts_under_test.h"
static void handler(void) { handled++; }
static void configure(unsigned irq, uint32_t fault, uint32_t maximum) {
  interrupts[irq] = (interrupt){.handler=handler, .max_call_rate=maximum, .call_rate_fault=fault};
}
static void calls(unsigned irq, unsigned count) {
  for (unsigned i = 0U; i < count; i++) handle_interrupt((IRQn_Type)irq);
}
static unsigned occurrences(const char *needle) {
  unsigned n = 0U;
  for (char *p = output; (p = strstr(p, needle)) != NULL; p += strlen(needle)) n++;
  return n;
}
int main(int argc, char **argv) {
  assert(argc == 2);
  unsigned test = (unsigned)strtoul(argv[1], NULL, 10);
#ifdef CAN_SERVICE_DIAGNOSTICS
  can_service_diagnostics.enabled = true;
#endif
  init_interrupts(test != 5U);
  configure(64U, FAULT_INTERRUPT_RATE_CAN_2, 3U);
  if (test == 0U) {
    calls(64U, 3U); assert(faults == 0U && handled == 3U);
  } else if (test == 1U || test == 2U) {
    unsigned maximum = test == 1U ? 3U : 12000U;
    configure(64U, FAULT_INTERRUPT_RATE_CAN_2, maximum);
    calls(64U, maximum); assert(faults == 0U);
    calls(64U, 1001U); assert(faults == FAULT_INTERRUPT_RATE_CAN_2);
  } else if (test == 3U) {
    calls(64U, 4U); configure(66U, FAULT_INTERRUPT_RATE_CAN_2, 3U); calls(66U, 4U);
    assert(faults == FAULT_INTERRUPT_RATE_CAN_2);
  } else if (test == 4U || test == 7U) {
    calls(64U, 4U); timer.SR = 1U; interrupt_timer_handler();
    assert(interrupts[64].call_rate == 4U && interrupts[64].call_counter == 0U);
    calls(64U, test == 7U ? 4U : 3U);
    assert(faults == FAULT_INTERRUPT_RATE_CAN_2 && fault_status == FAULT_STATUS_TEMPORARY);
  } else if (test == 5U) {
    calls(64U, 10U); assert(faults == 0U && handled == 10U);
  } else if (test == 6U) {
    configure(67U, FAULT_INTERRUPT_RATE_USB, 3U); calls(67U, 4U);
    assert(faults == FAULT_INTERRUPT_RATE_USB);
  } else if (test == 8U) {
    configure(65U, FAULT_INTERRUPT_RATE_CAN_1, 3U); configure(66U, FAULT_INTERRUPT_RATE_CAN_3, 3U);
    calls(64U, 4U); calls(65U, 4U); calls(66U, 4U);
    assert(faults == (FAULT_INTERRUPT_RATE_CAN_1 | FAULT_INTERRUPT_RATE_CAN_2 | FAULT_INTERRUPT_RATE_CAN_3));
  } else { assert(false); }
#if defined(EXPECT_FIRST_REPORT)
  unsigned expected = (test == 0U || test == 5U || test == 6U) ? 0U : test == 3U ? 2U : test == 8U ? 3U : 1U;
  assert(occurrences("CAN IRQ rate first:") == expected);
  if (expected != 0U) {
    assert(strstr(output, "irq=0x40 fault=0x8 count=0x") != NULL);
    assert(strstr(output, test == 2U ? "count=0x2ee1 limit=0x2ee0 window=0x0" : "count=0x4 limit=0x3 window=0x0") != NULL);
  }
#else
  assert(occurrences("CAN IRQ rate first:") == 0U);
#endif
  printf("%u %u %u %u %u\n", faults, fault_status, handled, interrupts[64].call_counter, interrupts[64].call_rate);
  return 0;
}
