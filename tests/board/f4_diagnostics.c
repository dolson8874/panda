// Native register mocks; the driver implementations below are production headers.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BOARD_DRIVERS_DRIVERS_H
#define ENTER_CRITICAL() do {} while (0)
#define EXIT_CRITICAL() do {} while (0)
#define FAULT_REGISTER_DIVERGENT (1U << 18)
#define FAULT_OUTPUT_READBACK (1U << 13)
#define FAULT_ADC (1U << 24)
#define ABS(x) ((x) < 0 ? -(x) : (x))
static uint32_t faults, fault_value;
void fault_occurred(uint32_t f) { faults |= f; }
void fault_occurred_value(uint32_t f, uint32_t v) { faults |= f; fault_value = v; }
static unsigned unsupported_messages;
void print(const char *s) {
  if (strstr(s, "Relay pin readback not evaluated") != NULL) unsupported_messages++;
}
void puth(unsigned n) { (void)n; }

#ifdef TEST_NVIC

typedef int IRQn_Type;
typedef struct {
  void (*handler)(void);
  uint32_t call_counter, call_rate, max_call_rate, min_call_rate, call_rate_fault;
} interrupt;
#define NUM_INTERRUPTS 163U
static struct { uint32_t ISER[8]; uint8_t IP[240]; } regs;
#define NVIC (&regs)
static struct { uint32_t SR; } timer;
#define INTERRUPT_TIMER (&timer)
typedef struct { uint32_t unused; } timer_check_t;
void NVIC_EnableIRQ(int n) { regs.ISER[n >> 5] |= 1U << (n & 31); }
void NVIC_DisableIRQ(int n) { regs.ISER[n >> 5] &= ~(1U << (n & 31)); }
uint32_t __RBIT(uint32_t n) {
  uint32_t r = 0;
  for (int i = 0; i < 32; i++) { r = (r << 1) | (n & 1U); n >>= 1; }
  return r;
}
#define __CLZ(n) __builtin_clz(n)
unsigned __get_IPSR(void) { return 0; }
uint32_t microsecond_timer_get(void) { return 0; }
uint32_t get_ts_elapsed(uint32_t a, uint32_t b) { return a - b; }
bool timer_check(timer_check_t *t, uint32_t *dt) { (void)t; (void)dt; return false; }
void interrupt_timer_init(void) {}
#define FAULT_UNUSED_INTERRUPT_HANDLED (1U << 1)
#define FAULT_TIMER (1U << 29)
#define FAULT_INTERRUPT_MISSING (1U << 17)
#include "board/drivers/interrupts.h"

int main(int argc, char **argv) {
  assert(argc == 2);
  const int test = atoi(argv[1]);
  if (test == 0) {
    NVIC_EnableIRQ(67); nvic_check();
    assert(faults == FAULT_REGISTER_DIVERGENT && fault_value == 67);
  } else if (test == 1 || test == 2) {
    const int count = test == 1 ? 102 : 163;
    for (int i = 0; i < count; i++) { nvic_enable(i); nvic_check(); assert(!faults); }
    for (int i = count - 1; i >= 0; i--) { nvic_disable(i); nvic_check(); assert(!faults); }
  } else if (test == 3) {
    nvic_enable(67); regs.ISER[2] ^= 8U; nvic_check();
    assert(faults == FAULT_REGISTER_DIVERGENT && fault_value == 67);
  } else if (test == 4) {
    nvic_enable(67); regs.IP[67] = 16; nvic_check();
    assert(faults == FAULT_REGISTER_DIVERGENT && fault_value == 0x143);
  } else {
    nvic_enable(67); nvic_disable(67); NVIC_EnableIRQ(67); nvic_check();
    assert(faults == FAULT_REGISTER_DIVERGENT);
  }
  return 0;
}

#else

typedef struct { uint32_t MODER, OTYPER, ODR, IDR, PUPDR; } GPIO_TypeDef;
typedef struct { void *adc; unsigned channel; } adc_signal_t;
typedef struct harness_configuration {
  GPIO_TypeDef *GPIO_SBU1, *GPIO_SBU2, *GPIO_relay_SBU1, *GPIO_relay_SBU2;
  uint8_t pin_SBU1, pin_SBU2, pin_relay_SBU1, pin_relay_SBU2;
  adc_signal_t adc_signal_SBU1, adc_signal_SBU2;
} harness_configuration;
typedef struct board board;
#include "board/boards/board_declarations.h"
#define MODE_INPUT 0U
#define MODE_OUTPUT 1U
#define MODE_ANALOG 3U
#define OUTPUT_TYPE_OPEN_DRAIN 1U
#define HARNESS_STATUS_NC 0U
#define HARNESS_STATUS_NORMAL 1U
#define HARNESS_STATUS_FLIPPED 2U
struct harness_t {
  uint8_t status;
  uint16_t sbu1_voltage_mV, sbu2_voltage_mV;
  bool relay_driven, sbu_adc_lock;
};
static GPIO_TypeDef gpio;
uint32_t uptime_cnt = 7U;
uint32_t rx_buffer_overflow = 123U;
uint32_t microsecond_timer_get(void) { return uptime_cnt * 1000000U; }
static harness_configuration cfg = {
  .GPIO_SBU1 = &gpio, .GPIO_SBU2 = &gpio,
  .GPIO_relay_SBU1 = &gpio, .GPIO_relay_SBU2 = &gpio,
  .pin_SBU1 = 0, .pin_SBU2 = 3, .pin_relay_SBU1 = 10, .pin_relay_SBU2 = 11,
};
static board supported = {.harness_config = &cfg, .avdd_mV = 3300, .has_relay_readback = true};
static board unsupported = {.harness_config = &cfg, .avdd_mV = 3300, .has_relay_readback = false};
static board *current_board = &supported;
static unsigned output_writes;
void set_gpio_mode(GPIO_TypeDef *g, unsigned pin, unsigned mode) {
  g->MODER = (g->MODER & ~(3U << (pin * 2))) | (mode << (pin * 2));
}
void set_gpio_output(GPIO_TypeDef *g, unsigned pin, bool value) {
  output_writes++;
  g->ODR = (g->ODR & ~(1U << pin)) | ((uint32_t)value << pin);
  set_gpio_mode(g, pin, MODE_OUTPUT);
}
void set_gpio_output_type(GPIO_TypeDef *g, unsigned pin, unsigned type) {
  g->OTYPER = (g->OTYPER & ~(1U << pin)) | (type << pin);
}
int get_gpio_input(const GPIO_TypeDef *g, unsigned pin) { return (g->IDR & (1U << pin)) != 0; }
#ifdef STM32H7
static bool adc2_busy;
#define ADC2 ((void *)2)
#endif
uint16_t adc_get_mV(const adc_signal_t *signal) { (void)signal; return 3300; }
#include "board/drivers/harness.h"

int main(int argc, char **argv) {
  assert(argc == 2);
  const int test = atoi(argv[1]);
  gpio.MODER = (1U << 20) | (1U << 22);
  gpio.ODR = (1U << 10) | (1U << 11);
  if (test == 0) {
    current_board = &unsupported;
    harness_init(); assert(unsupported_messages == 1);
    assert(output_writes == 4 && gpio.ODR == ((1U << 10) | (1U << 11)));
    assert((gpio.OTYPER & gpio.ODR) == gpio.ODR);
    for (int i = 0; i < 20; i++) harness_tick();
    assert(harness.status == HARNESS_STATUS_NC && !faults);
  } else if (test == 1) {
    harness_tick(); assert(!faults); harness_tick(); assert(faults == FAULT_OUTPUT_READBACK);
  } else if (test == 2) {
    gpio.IDR = gpio.ODR; harness_tick(); harness_tick(); assert(!faults);
    gpio.ODR = 0; gpio.IDR = 0; harness_tick(); harness_tick(); assert(!faults);
    gpio.IDR = 1U << 11; harness_tick(); assert(!faults); harness_tick();
    assert(faults == FAULT_OUTPUT_READBACK);
  } else if (test == 3) {
    harness_tick(); gpio.IDR = gpio.ODR; harness_tick(); harness_tick(); assert(!faults);
  } else if (test == 4) {
    gpio.MODER = 0; harness_tick(); harness_tick(); assert(!faults);
  } else if (test == 5) {
    harness_tick(); harness_tick(); assert(faults == FAULT_OUTPUT_READBACK);
    gpio.IDR = gpio.ODR; harness_tick(); assert(faults == FAULT_OUTPUT_READBACK);
  } else if (test == 6) {
    harness_tick(); current_board = &unsupported; harness_tick();
    current_board = &supported; harness_tick(); assert(!faults);
    harness_tick(); assert(faults == FAULT_OUTPUT_READBACK);
  } else if (test == 7 || test == 8) {
    if (test == 8) current_board = &unsupported;
    gpio.IDR = gpio.ODR;
#ifdef ALLOW_DEBUG
    relay_readback_inject = true;
#endif
    harness_tick(); harness_tick();
#if defined(ALLOW_DEBUG)
    assert(faults == (test == 7 ? FAULT_OUTPUT_READBACK : 0));
#else
    assert(!faults);
#endif
  } else if (test >= 11) {
#ifdef STM32F4
    assert(sizeof(relay_readback_snapshot_t) == 64);
    gpio.OTYPER = gpio.ODR;
    harness_tick();
    assert(!(relay_readback_snapshot.flags & RELAY_READBACK_FIRST_VALID));
    uptime_cnt++;
    if (test == 12) gpio.IDR = gpio.ODR;  // A single mismatch is not a captured fault.
    harness_tick();
    if (test == 12) {
      assert(!faults && !(relay_readback_snapshot.flags & RELAY_READBACK_FIRST_VALID));
    } else {
      assert(faults == FAULT_OUTPUT_READBACK);
      assert(relay_readback_snapshot.flags & RELAY_READBACK_FIRST_VALID);
      assert(relay_readback_snapshot.first_uptime_s == 7);
      assert((relay_readback_snapshot.first_pin1 & 31U) == 21U);
      uint32_t first = relay_readback_snapshot.first_pin1;
      if (test == 13) {
        gpio.MODER = 0;
        harness_tick();
        assert(!(relay_readback_snapshot.flags & RELAY_READBACK_EVALUATED));
        assert(!relay_readback_snapshot.recoveries);
        gpio.MODER = (1U << 20) | (1U << 22);
      }
      gpio.IDR = gpio.ODR; uptime_cnt++; rx_buffer_overflow++;
      harness_tick();
      assert((relay_readback_snapshot.flags & RELAY_READBACK_RECOVERED) && relay_readback_snapshot.recoveries == 1);
      assert(!(relay_readback_snapshot.flags & RELAY_READBACK_MISMATCH));
      assert(relay_readback_snapshot.first_pin1 == first && relay_readback_snapshot.first_rx_overflow == 123);
      assert(relay_readback_snapshot.last_rx_overflow == 124 && faults == FAULT_OUTPUT_READBACK);
    }
#endif
  } else {
    current_board = &unsupported;
    harness.status = test == 9 ? HARNESS_STATUS_NORMAL : HARNESS_STATUS_FLIPPED;
    set_intercept_relay(true, false);
    assert(harness.relay_driven && output_writes == 2);
    assert(gpio.ODR == (test == 9 ? (1U << 10) : (1U << 11)));
    set_intercept_relay(false, false);
    assert(!harness.relay_driven && output_writes == 4);
    assert(gpio.ODR == ((1U << 10) | (1U << 11)));
  }
  return 0;
}
#endif
