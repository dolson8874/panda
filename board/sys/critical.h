#ifndef BOARD_SYS_CRITICAL_H
#define BOARD_SYS_CRITICAL_H

#include "board/sys/sys.h"
#ifdef CAN_SERVICE_DIAGNOSTICS
#include "board/can_service_diagnostics.h"
#endif

// ********************* Critical section helpers *********************
uint8_t global_critical_depth = 0U;

static volatile bool interrupts_enabled = false;

void enable_interrupts(void) {
  interrupts_enabled = true;
  __enable_irq();
}

void disable_interrupts(void) {
  interrupts_enabled = false;
  __disable_irq();
}

#ifdef CAN_SERVICE_DIAGNOSTICS
static can_service_diagnostics_t can_service_diagnostics;

void can_service_critical_enter(void) {
  if (can_service_diagnostics.enabled && (global_critical_depth == 0U)) {
    can_service_diagnostics.critical_start_us = MICROSECOND_TIMER->CNT;
    const uint32_t exception = __get_IPSR();
    can_service_diagnostics.critical_irq = (exception >= 16U) ? (exception - 16U) : CAN_SERVICE_THREAD;
  }
}

void can_service_critical_exit(void) {
  if (can_service_diagnostics.enabled && (global_critical_depth == 1U)) {
    can_service_record_critical(&can_service_diagnostics, MICROSECOND_TIMER->CNT);
  }
}
#endif

#endif  // BOARD_SYS_CRITICAL_H
