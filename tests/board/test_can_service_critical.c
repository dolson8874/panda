#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
static struct {uint32_t CNT;} timer;
static bool cpu_enabled=false;
static uint32_t ipsr=0;
#define MICROSECOND_TIMER (&timer)
static uint32_t __get_IPSR(void){return ipsr;}
static void __enable_irq(void){cpu_enabled=true;}
static void __disable_irq(void){cpu_enabled=false;}
#include "board/sys/critical.h"
int main(void) {
  enable_interrupts();assert(cpu_enabled);
  ENTER_CRITICAL();assert(!cpu_enabled && global_critical_depth==1);
  timer.CNT=10;EXIT_CRITICAL();assert(cpu_enabled && global_critical_depth==0);
  assert(!can_service_diagnostics.enabled && can_service_diagnostics.peak_critical.duration_us==0);
  can_service_diagnostics.enabled=true;timer.CNT=0xfffffff0U;ipsr=16+66;
  ENTER_CRITICAL();timer.CNT=0xfffffffeU;ENTER_CRITICAL();timer.CNT=8;EXIT_CRITICAL();
  assert(!cpu_enabled && global_critical_depth==1 && can_service_diagnostics.peak_critical.duration_us==0);
  EXIT_CRITICAL();assert(cpu_enabled && global_critical_depth==0);
  assert(can_service_diagnostics.peak_critical.duration_us==24 && can_service_diagnostics.peak_critical.irq==66);
  disable_interrupts();timer.CNT=100;ipsr=0;ENTER_CRITICAL();timer.CNT=200;EXIT_CRITICAL();
  assert(!cpu_enabled && global_critical_depth==0 && can_service_diagnostics.peak_critical.irq==CAN_SERVICE_THREAD);
  assert(can_service_diagnostics.peak_critical.duration_us==100);
  enable_interrupts();assert(cpu_enabled);
  printf("critical_bytes=%zu record_bytes=%zu\n",sizeof(can_service_diagnostics),sizeof(can_service_record_t));
  return 0;
}
