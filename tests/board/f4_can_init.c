// Compile actual isolated production functions; mock only their board dependencies.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STM32F4
#define PANDA_CAN_CNT 3U
#define UNUSED(value) ((void)(value))
#define CHECK(condition) do { if (!(condition)) { fprintf(stderr, "CHECK failed: %s\n", #condition); return 1; } } while (0)

typedef struct { unsigned number; } CAN_TypeDef;
typedef struct { unsigned number; } can_ring;
typedef struct { bool canfd_enabled; uint32_t can_data_speed, can_speed; uint8_t can_num_lookup; } bus_config_t;
typedef struct { uint16_t param1, param2; } request_t;
static CAN_TypeDef regs[PANDA_CAN_CNT] = {{0}, {1}, {2}};
static CAN_TypeDef *cans[PANDA_CAN_CNT] = {&regs[0], &regs[1], &regs[2]};
static can_ring queues[PANDA_CAN_CNT] = {{0}, {1}, {2}};
static can_ring *can_queues[PANDA_CAN_CNT] = {&queues[0], &queues[1], &queues[2]};
static bus_config_t bus_config[PANDA_CAN_CNT];
static const uint32_t speeds[] = {5000U, 8000U};
static unsigned speed_mask, init_mask, irq_count, event_count;
static unsigned irqs[32];
static struct { char kind; unsigned number; } events[16];

enum { CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn,
       CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn,
       CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn };
#define REGISTER_INTERRUPT(irq, ...) do { irqs[irq_count++] = (irq); } while (0);
#define CANIF_FROM_CAN_NUM(number) (cans[(number)])
#define CAN_NUM_FROM_BUS_NUM(number) (bus_config[(number)].can_num_lookup)

static void event(char kind, unsigned number) {
  events[event_count].kind = kind;
  events[event_count++].number = number;
}
static bool can_set_speed(uint8_t number) {
  event('S', number);
  return (speed_mask & (1U << number)) != 0U;
}
static bool llcan_init(CAN_TypeDef *can) {
  event('I', can->number);
  return (init_mask & (1U << can->number)) != 0U;
}
static void process_can(uint8_t number) { event('P', number); }
static void can_clear(can_ring *queue) { event('C', queue->number); }

#include "can_init_under_test.h"

static void setup(unsigned speed, unsigned init) {
  speed_mask = speed;
  init_mask = init;
  irq_count = event_count = 0;
  for (unsigned i = 0; i < PANDA_CAN_CNT; i++) {
    bus_config[i] = (bus_config_t){.canfd_enabled = true, .can_data_speed = 20000U,
                                 .can_speed = 1234U, .can_num_lookup = (uint8_t)(2U - i)};
  }
}
static int check_irqs(unsigned calls) {
  CHECK(irq_count == 9U * calls);
  for (unsigned i = 0; i < irq_count; i++) CHECK(irqs[i] == i % 9U);
  return 0;
}
static int check_triplet(unsigned start, unsigned number) {
  CHECK(events[start].kind == 'S' && events[start].number == number);
  CHECK(events[start + 1U].kind == 'I' && events[start + 1U].number == number);
  CHECK(events[start + 2U].kind == 'P' && events[start + 2U].number == number);
  return 0;
}
int main(int argc, char **argv) {
  CHECK(argc >= 2);
  if (strcmp(argv[1], "single") == 0) {
    CHECK(argc == 5);
    unsigned number = (unsigned)strtoul(argv[2], NULL, 10);
    bool speed = strtoul(argv[3], NULL, 10) != 0;
    bool init = strtoul(argv[4], NULL, 10) != 0;
    CHECK(number < PANDA_CAN_CNT || number == 255U);
    setup(speed ? 7U : 0U, init ? 7U : 0U);
    bool actual = can_init((uint8_t)number);
    bool expected = number != 255U && speed && init;
    CHECK(actual == expected);
    CHECK(check_irqs(1) == 0);
    CHECK(event_count == (number == 255U ? 0U : 3U));
    if (number != 255U) CHECK(check_triplet(0, number) == 0);
  } else if (strcmp(argv[1], "all") == 0) {
    CHECK(argc == 4);
    setup((unsigned)strtoul(argv[2], NULL, 10), (unsigned)strtoul(argv[3], NULL, 10));
    can_init_all();
    CHECK(check_irqs(3) == 0 && event_count == 12U);
    for (unsigned i = 0; i < PANDA_CAN_CNT; i++) {
      CHECK(!bus_config[i].canfd_enabled && bus_config[i].can_data_speed == 0U);
      CHECK(events[4U * i].kind == 'C' && events[4U * i].number == i);
      CHECK(check_triplet(4U * i + 1U, i) == 0);
    }
  } else if (strcmp(argv[1], "bitrate") == 0) {
    CHECK(argc == 6);
    unsigned bus = (unsigned)strtoul(argv[2], NULL, 10);
    unsigned speed = (unsigned)strtoul(argv[3], NULL, 10);
    setup((unsigned)strtoul(argv[4], NULL, 10), (unsigned)strtoul(argv[5], NULL, 10));
    request_t request = {.param1 = (uint16_t)bus, .param2 = (uint16_t)speed};
    control_bitrate(&request);
    bool valid = bus < PANDA_CAN_CNT && (speed == 5000U || speed == 8000U);
    CHECK(check_irqs(valid ? 1U : 0U) == 0 && event_count == (valid ? 3U : 0U));
    if (valid) CHECK(check_triplet(0, 2U - bus) == 0);
    for (unsigned i = 0; i < PANDA_CAN_CNT; i++) {
      CHECK(bus_config[i].can_speed == (valid && i == bus ? speed : 1234U));
      CHECK(bus_config[i].canfd_enabled && bus_config[i].can_data_speed == 20000U);
    }
  } else {
    CHECK(false);
  }
  return 0;
}
