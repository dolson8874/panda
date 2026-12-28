// Production function bodies are included by the native test generator.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static struct { bool controls_allowed, controls_allowed_lateral; } safety;
static struct { uint32_t CTRL; } fake_mpu = {1U};
#define MPU (&fake_mpu)
#define MPU_CTRL_ENABLE_Msk 1U
#define ARM_MPU_AP_PRIV 1U
#define MPU_SAFETY_CLOSED 1U
static unsigned critical_depth, maximum_depth;
#define ENTER_CRITICAL() do { critical_depth++; if (critical_depth > maximum_depth) maximum_depth = critical_depth; } while (0)
#define EXIT_CRITICAL() do { assert(critical_depth > 0U); critical_depth--; } while (0)
static uint8_t mpu_safety_depth;
static bool mpu_safety_controls_allowed_copy, mpu_safety_controls_allowed_lateral_copy, mpu_safety_changed;
static uint32_t mpu_safety_changed_addr;
static void mpu_set_safety_access(uint32_t access) { (void)access; }
#include "mpu_under_test.h"

typedef struct { uint32_t RIR, RDTR, RDLR, RDHR; } Mailbox;
typedef struct { uint32_t RF0R; Mailbox sFIFOMailBox[1]; } CAN_TypeDef;
static CAN_TypeDef can_hw;
#define CANIF_FROM_CAN_NUM(n) ((void)(n), &can_hw)
#define BUS_NUM_FROM_CAN_NUM(n) (n)
#define CAN_RF0R_FMP0 3U
#define CAN_RF0R_RFOM0 32U
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define WORD_TO_BYTE_ARRAY(p, v) do { uint32_t word = (v); memcpy((p), &word, 4U); } while (0)
typedef struct { uint32_t fd, returned, rejected, extended, addr, data_len_code, bus; uint8_t data[64]; } CANPacket_t;
static struct { uint32_t total_rx_cnt, total_fwd_cnt; } can_health[3];
static uint32_t safety_rx_invalid, rx_buffer_overflow;
static unsigned can_rx_q, forward_change, receive_change, calls;
static bool forwarding;
static char order[8];
static CANPacket_t received, sent;
static const uint8_t dlc_to_len[16] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
#define LED_BLUE 1
static void can_ack_rx_status(uint8_t number) { (void)number; }
static void can_set_checksum(CANPacket_t *p) { (void)p; }
static void change(unsigned mask) {
  if (mask & 1U) safety.controls_allowed = !safety.controls_allowed;
  if (mask & 2U) safety.controls_allowed_lateral = !safety.controls_allowed_lateral;
}
static int safety_fwd_hook(uint8_t number, uint32_t address) {
  assert(number == 0U && address == 0x123U);
#ifndef EXPECT_UNPROTECTED
  assert(mpu_safety_depth == 1U && critical_depth == 1U);
#endif
  order[calls++] = 'F'; change(forward_change);
  return forwarding ? 1 : -1;
}
static void can_send(CANPacket_t *p, int bus, bool skip) {
  assert(bus == 1 && skip);
  // Forwarding stays outside the writable safety region and in the old order.
  assert(mpu_safety_depth == 0U && critical_depth == 0U);
  order[calls++] = 'T'; sent = *p;
}
static bool safety_rx_hook(CANPacket_t *p) {
  received = *p;
#ifndef EXPECT_UNPROTECTED
  assert(mpu_safety_depth == 1U && critical_depth == 1U);
#endif
  order[calls++] = 'R'; change(receive_change);
  // An inner owner may already be in a protected scope. Nesting stays balanced.
  mpu_safety_open(); mpu_safety_close();
  return false;
}
static void ignition_can_hook(CANPacket_t *p) {
  (void)p;
  assert(mpu_safety_depth == 0U && critical_depth == 0U);
  order[calls++] = 'I';
}
static void led_set(int led, bool value) { (void)led; (void)value; }
static bool can_push(unsigned *q, CANPacket_t *p) { (void)q; assert(p->addr == 0x123U); return false; }
#include "rx_under_test.h"

int main(int argc, char **argv) {
  assert(argc == 5);
  unsigned initial = (unsigned)strtoul(argv[1], NULL, 10);
  forward_change = (unsigned)strtoul(argv[2], NULL, 10);
  receive_change = (unsigned)strtoul(argv[3], NULL, 10);
  forwarding = strtoul(argv[4], NULL, 10) != 0U;
  safety.controls_allowed = (initial & 1U) != 0U;
  safety.controls_allowed_lateral = (initial & 2U) != 0U;
  mpu_safety_controls_allowed_copy = safety.controls_allowed;
  mpu_safety_controls_allowed_lateral_copy = safety.controls_allowed_lateral;
  can_hw.RF0R = 1U;
  can_hw.sFIFOMailBox[0] = (Mailbox){.RIR = 0x123U << 21U, .RDTR = 8U, .RDLR = 0x03020100U, .RDHR = 0x07060504U};
  can_rx(0);
  assert(strcmp(order, forwarding ? "FTRI" : "FRI") == 0);
  assert(safety_rx_invalid == 1U && rx_buffer_overflow == 1U);
  assert(can_health[0].total_rx_cnt == 1U && can_health[0].total_fwd_cnt == (forwarding ? 1U : 0U));
  unsigned final = initial ^ forward_change ^ receive_change;
  assert(safety.controls_allowed == ((final & 1U) != 0U));
  assert(safety.controls_allowed_lateral == ((final & 2U) != 0U));
  for (unsigned i = 0U; i < 8U; i++) {
    assert(received.data[i] == i);
    if (forwarding) assert(sent.data[i] == i);
  }
  assert(critical_depth == 0U && mpu_safety_depth == 0U);
  mpu_safety_open(); mpu_safety_close();
#ifdef EXPECT_UNPROTECTED
  // A transient change restored before the next open is invisible to the old tracker.
  assert(mpu_safety_changed == ((forward_change ^ receive_change) != 0U));
#else
  assert(!mpu_safety_changed && maximum_depth == 2U);
#endif
  return 0;
}
