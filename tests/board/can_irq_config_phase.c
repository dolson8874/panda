// The actual set_safety_mode body with no device access. Mode labels below
// select branches in the mock; they are not new wire-format definitions.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "board/can_irq_snapshot.h"
#define SAFETY_SILENT 0U
#define SAFETY_NOOUTPUT 19U
#define SAFETY_ELM327 0x7fffU
#define CAN_MODE_NORMAL 0U
#define CAN_MODE_OBD_CAN2 1U
#define PERMANENT_FAULTS 0x80000000U
#define CANIF_FROM_CAN_NUM(x) (x)
static volatile uint32_t can_irq_config_phase;
static uint32_t faults;
static uint32_t safety_tx_blocked = 9, safety_rx_invalid = 8, heartbeat_counter = 7;
static bool can_silent, heartbeat_lost = true, fail_hook;
static unsigned calls;
static char trace[32];
static unsigned used;
static void check_phase(unsigned phase) {
#ifdef STM32F4
  assert(can_irq_config_phase == phase);
#else
  (void)phase;
#endif
}
static void mpu_safety_open(void) { check_phase(CAN_IRQ_CONFIG_HOOKS); }
static void mpu_safety_close(void) {}
static int set_safety_hooks(uint16_t mode, uint16_t param) {
  (void)mode; (void)param; calls++; trace[used++] = 'H';
  return fail_hook && calls == 1 ? -1 : 0;
}
static void print(const char *text) { (void)text; }
static void assert_fatal(bool ok, const char *text) { (void)text; assert(ok); }
static void set_intercept_relay(bool intercept, bool ignition) {
  (void)intercept; (void)ignition; check_phase(CAN_IRQ_CONFIG_ROUTING); trace[used++] = 'R';
}
static void set_can_mode(uint8_t mode) {
  check_phase(CAN_IRQ_CONFIG_ROUTING); trace[used++] = mode == CAN_MODE_NORMAL ? 'N' : 'O';
}
static void can_clear_send(unsigned controller, unsigned number) {
  assert(controller == 1 && number == 1); check_phase(CAN_IRQ_CONFIG_ROUTING); trace[used++] = 'C';
}
static void can_init_all(void) { check_phase(CAN_IRQ_CONFIG_CAN_INIT); trace[used++] = 'I'; }
static struct {void (*set_can_mode)(uint8_t);} board = {set_can_mode};
static const typeof(board) *current_board = &board;
#include "phase_under_test.h"
int main(int argc, char **argv) {
  assert(argc == 2); unsigned test = (unsigned)strtoul(argv[1], NULL, 10);
  uint16_t mode = test == 0 ? SAFETY_SILENT : test == 1 ? SAFETY_NOOUTPUT : test < 4 ? SAFETY_ELM327 : 39;
  if (test == 5) faults = PERMANENT_FAULTS;
  if (test == 6) fail_hook = true;
  set_safety_mode(mode, test == 3 ? 1 : 0);
  check_phase(CAN_IRQ_CONFIG_RETURNED);
  assert(safety_tx_blocked == 0 && safety_rx_invalid == 0);
  assert(can_silent == (test == 0 || test == 5 || test == 6));
  if (test == 2 || test == 3 || test == 4) assert(!heartbeat_lost && heartbeat_counter == 0);
  printf("%s %u\n", trace, can_silent);
}
