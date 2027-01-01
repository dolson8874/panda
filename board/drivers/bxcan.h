#include "bxcan_declarations.h"
#include "board/can_irq_snapshot.h"

// IRQs: CAN1_TX, CAN1_RX0, CAN1_SCE
//       CAN2_TX, CAN2_RX0, CAN2_SCE
//       CAN3_TX, CAN3_RX0, CAN3_SCE

CAN_TypeDef *cans[PANDA_CAN_CNT] = {CAN1, CAN2, CAN3};
uint8_t can_irq_number[PANDA_CAN_CNT][3] = {
  { CAN1_TX_IRQn, CAN1_RX0_IRQn, CAN1_SCE_IRQn },
  { CAN2_TX_IRQn, CAN2_RX0_IRQn, CAN2_SCE_IRQn },
  { CAN3_TX_IRQn, CAN3_RX0_IRQn, CAN3_SCE_IRQn },
};

static can_irq_snapshot_t can_irq_snapshots[CAN_IRQ_SNAPSHOT_COUNT];
static can_irq_context_t can_irq_contexts[CAN_IRQ_SNAPSHOT_COUNT];
static volatile uint32_t can_irq_config_phase = CAN_IRQ_CONFIG_COLD;

void can_irq_snapshot_capture(IRQn_Type irq, uint32_t count, uint32_t limit, uint32_t window) {
  for (uint8_t can = 0U; can < PANDA_CAN_CNT; can++) {
    for (uint8_t kind = 0U; kind < 3U; kind++) {
      uint8_t index = (can * 3U) + kind;
      if (((uint32_t)irq == can_irq_number[can][kind]) &&
          ((can_irq_snapshots[index].flags & CAN_IRQ_SNAPSHOT_VALID) == 0U)) {
        CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can);
        ENTER_CRITICAL();
        can_irq_snapshot_t record = {
          .magic = CAN_IRQ_SNAPSHOT_MAGIC, .version = CAN_IRQ_SNAPSHOT_VERSION,
          .size = sizeof(can_irq_snapshot_t), .index = index,
          .flags = (power_save_enabled ? CAN_IRQ_SNAPSHOT_POWER_SAVE : 0U) |
                   ((harness.status == HARNESS_STATUS_FLIPPED) ? CAN_IRQ_SNAPSHOT_FLIPPED : 0U),
          .irq = (uint32_t)irq, .count = count, .limit = limit, .window = window,
          .uptime_s = uptime_cnt, .timer_us = microsecond_timer_get(),
          .ier = CANx->IER, .rf0r = CANx->RF0R, .msr = CANx->MSR, .esr = CANx->ESR,
          .nvic_enabled = (NVIC->ISER[(uint32_t)irq >> 5U] >> ((uint32_t)irq & 31U)) & 1U,
          .nvic_pending = (NVIC->ISPR[(uint32_t)irq >> 5U] >> ((uint32_t)irq & 31U)) & 1U,
          .fault = interrupts[irq].call_rate_fault, .can_number = can,
        };
        if (hw_type == HW_TYPE_DOS) {
          const can_irq_context_t context = {
            .uptime_s = record.uptime_s, .timer_us = record.timer_us,
            .btr = CANx->BTR, .mcr = CANx->MCR,
            .safety_mode = safety_setup.current_safety_mode, .safety_param = safety_setup.current_safety_param,
            .init_phase = can_irq_config_phase,
            .config_flags = CAN_IRQ_CONTEXT_VALID | CAN_IRQ_CONTEXT_DOS_GPIO |
                            (can_silent ? CAN_IRQ_CONTEXT_SILENT : 0U) |
                            (can_loopback ? CAN_IRQ_CONTEXT_LOOPBACK : 0U),
            .pb_moder = GPIOB->MODER, .pb_afr0 = GPIOB->AFR[0], .pb_afr1 = GPIOB->AFR[1],
            .pb_odr = GPIOB->ODR, .pc_odr = GPIOC->ODR,
          };
          can_irq_contexts[index] = context;
        }
        can_irq_snapshots[index] = record;
        can_irq_snapshots[index].flags |= CAN_IRQ_SNAPSHOT_VALID;
        EXIT_CRITICAL();
      }
    }
  }
}

bool can_set_speed(uint8_t can_number) {
  bool ret = true;
  CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
  uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

  ret &= llcan_set_speed(
    CANx,
    bus_config[bus_number].can_speed,
    can_loopback,
    can_silent
  );
  return ret;
}

void can_clear_send(CAN_TypeDef *CANx, uint8_t can_number) {
  can_health[can_number].can_core_reset_cnt += 1U;
  llcan_clear_send(CANx);
}

#ifdef CAN_SERVICE_DIAGNOSTICS
static can_service_record_t can_service_sample(const CAN_TypeDef *CANx, uint32_t now, uint8_t controller) {
  can_service_record_t r = {.uptime_s = uptime_cnt, .timer_us = now,
    .safety_mode = safety_setup.current_safety_mode, .window = interrupt_timer_windows,
    .ier = CANx->IER, .rf0r = CANx->RF0R, .msr = CANx->MSR, .esr = CANx->ESR,
    .controller = controller, .bus = BUS_NUM_FROM_CAN_NUM(controller)};
  can_service_context(&can_service_diagnostics, &r);
  return r;
}
#endif

static void can_ack_rx_status(uint8_t can_number) {
  CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
  uint32_t status = CANx->RF0R & (CAN_RF0R_FOVR0 | CAN_RF0R_FULL0);
  if ((status & CAN_RF0R_FOVR0) != 0U) {
#ifdef CAN_SERVICE_DIAGNOSTICS
    if (((can_number == 1U) || (BUS_NUM_FROM_CAN_NUM(can_number) == 0U)) && can_service_diagnostics.enabled) {
      const uint8_t slot = can_service_fifo_bus_slot(&can_service_diagnostics, BUS_NUM_FROM_CAN_NUM(can_number),
        is_car_safety_mode(safety_setup.current_safety_mode), uptime_cnt);
      if (slot < CAN_SERVICE_RECORDS) {
        can_service_record_t r = can_service_sample(CANx, microsecond_timer_get(), can_number);
        r.count = can_health[can_number].total_rx_lost_cnt + 1U;
        r.valid = 1U;
        can_service_diagnostics.records[slot] = r;
      }
    }
#endif
    // Count observed overrun events, not the unknown number of lost frames.
    can_health[can_number].total_rx_lost_cnt += 1U;
  }
  // A read-modify-write could acknowledge an uncounted overrun or pop a frame.
  CANx->RF0R = status;
}

void update_can_health_pkt(uint8_t can_number, uint32_t ir_reg) {
  CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
  uint32_t esr_reg = CANx->ESR;

  can_health[can_number].bus_off = ((esr_reg & CAN_ESR_BOFF) >> CAN_ESR_BOFF_Pos);
  can_health[can_number].bus_off_cnt += can_health[can_number].bus_off;
  can_health[can_number].error_warning = ((esr_reg & CAN_ESR_EWGF) >> CAN_ESR_EWGF_Pos);
  can_health[can_number].error_passive = ((esr_reg & CAN_ESR_EPVF) >> CAN_ESR_EPVF_Pos);

  can_health[can_number].last_error = ((esr_reg & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos);
  if ((can_health[can_number].last_error != 0U) && (can_health[can_number].last_error != 7U)) {
    can_health[can_number].last_stored_error = can_health[can_number].last_error;
  }

  can_health[can_number].receive_error_cnt = ((esr_reg & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
  can_health[can_number].transmit_error_cnt = ((esr_reg & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);

  can_health[can_number].irq0_call_rate = interrupts[can_irq_number[can_number][0]].call_rate;
  can_health[can_number].irq1_call_rate = interrupts[can_irq_number[can_number][1]].call_rate;
  can_health[can_number].irq2_call_rate = interrupts[can_irq_number[can_number][2]].call_rate;

  if (ir_reg != 0U) {
    can_health[can_number].total_error_cnt += 1U;

    // RX message lost due to FIFO overrun
    can_ack_rx_status(can_number);
    can_clear_send(CANx, can_number);
  }
}

// ***************************** CAN *****************************
// CANx_SCE IRQ Handler
static void can_sce(uint8_t can_number) {
#ifdef CAN_SERVICE_DIAGNOSTICS
  const uint8_t slot = (can_number == 1U) ? can_service_sce_slot(&can_service_diagnostics,
    interrupts[can_irq_number[can_number][2]].call_counter, CAN_INTERRUPT_RATE) : CAN_SERVICE_RECORDS;
  if (slot < CAN_SERVICE_RECORDS) {
    can_service_diagnostics.records[slot] = can_service_sample(CANIF_FROM_CAN_NUM(can_number), microsecond_timer_get(), can_number);
    can_service_diagnostics.records[slot].count = interrupts[can_irq_number[can_number][2]].call_counter;
  }
#endif
  update_can_health_pkt(can_number, 1U);
#ifdef CAN_SERVICE_DIAGNOSTICS
  if (slot < CAN_SERVICE_RECORDS) {
    const CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
    can_service_record_t *r = &can_service_diagnostics.records[slot];
    r->done_us = microsecond_timer_get();
    r->after_rf0r = CANx->RF0R;
    r->after_msr = CANx->MSR;
    r->after_esr = CANx->ESR;
    r->valid = 1U;
  }
#endif
}

// CANx_TX IRQ Handler
void process_can(uint8_t can_number) {
  if (can_number != 0xffU) {

    ENTER_CRITICAL();

    CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
    uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);

    // check for empty mailbox
    CANPacket_t to_send = {0};
    if ((CANx->TSR & (CAN_TSR_TERR0 | CAN_TSR_ALST0)) != 0U) { // last TX failed due to error arbitration lost
      can_health[can_number].total_tx_lost_cnt += 1U;
      CANx->TSR |= (CAN_TSR_TERR0 | CAN_TSR_ALST0);
    }
    if ((CANx->TSR & CAN_TSR_TME0) == CAN_TSR_TME0) {
      // add successfully transmitted message to my fifo
      if ((CANx->TSR & CAN_TSR_RQCP0) == CAN_TSR_RQCP0) {
        if ((CANx->TSR & CAN_TSR_TXOK0) == CAN_TSR_TXOK0) {
          CANPacket_t to_push = {0};
          to_push.fd = 0U;
          to_push.returned = 1U;
          to_push.rejected = 0U;
          to_push.extended = (CANx->sTxMailBox[0].TIR >> 2) & 0x1U;
          to_push.addr = (to_push.extended != 0U) ? (CANx->sTxMailBox[0].TIR >> 3) : (CANx->sTxMailBox[0].TIR >> 21);
          to_push.data_len_code = MIN(CANx->sTxMailBox[0].TDTR & 0xFU, 8U);
          to_push.bus = bus_number;
          WORD_TO_BYTE_ARRAY(&to_push.data[0], CANx->sTxMailBox[0].TDLR);
          WORD_TO_BYTE_ARRAY(&to_push.data[4], CANx->sTxMailBox[0].TDHR);
          can_set_checksum(&to_push);

          rx_buffer_overflow += can_push(&can_rx_q, &to_push) ? 0U : 1U;
        }

        // clear interrupt
        // careful, this can also be cleared by requesting a transmission
        CANx->TSR |= CAN_TSR_RQCP0;
      }

      if (can_pop(can_queues[bus_number], &to_send)) {
        if (can_check_checksum(&to_send)) {
          can_health[can_number].total_tx_cnt += 1U;
          // only send if we have received a packet
          CANx->sTxMailBox[0].TIR = ((to_send.extended != 0U) ? (to_send.addr << 3) : (to_send.addr << 21)) | (to_send.extended << 2);
          CANx->sTxMailBox[0].TDTR = to_send.data_len_code;
          BYTE_ARRAY_TO_WORD(CANx->sTxMailBox[0].TDLR, &to_send.data[0]);
          BYTE_ARRAY_TO_WORD(CANx->sTxMailBox[0].TDHR, &to_send.data[4]);
          // Send request TXRQ
          CANx->sTxMailBox[0].TIR |= 0x1U;
        } else {
          can_health[can_number].total_tx_checksum_error_cnt += 1U;
        }

        refresh_can_tx_slots_available();
      }
    }

    EXIT_CRITICAL();
  }
}

// CANx_RX0 IRQ Handler
// blink blue when we are receiving CAN messages
void can_rx(uint8_t can_number) {
  CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
  uint8_t bus_number = BUS_NUM_FROM_CAN_NUM(can_number);
  bool release_early = false;
#ifdef CAN_SERVICE_DIAGNOSTICS
  release_early = (hw_type == HW_TYPE_DOS) && ((can_number == 1U) || (bus_number == 0U));
#endif

  can_ack_rx_status(can_number);

  while ((CANx->RF0R & CAN_RF0R_FMP0) != 0U) {
    can_health[can_number].total_rx_cnt += 1U;
#ifdef CAN_SERVICE_DIAGNOSTICS
    bool sampled = false;
    if (release_early && can_service_diagnostics.enabled) {
      const uint32_t sequence = can_service_diagnostics.rx_sequence[can_number];
      can_service_diagnostics.rx_sequence[can_number] = sequence + 1U;
      sampled = (sequence & CAN_SERVICE_RX_SAMPLE_MASK) == 0U;
    }
    uint32_t rx_times[5] = {0};
    if (sampled) {
      rx_times[0] = microsecond_timer_get();
    }
#endif

    // add to my fifo
    CANPacket_t to_push = {0};

    to_push.fd = 0U;
    to_push.returned = 0U;
    to_push.rejected = 0U;
    to_push.extended = (CANx->sFIFOMailBox[0].RIR >> 2) & 0x1U;
    to_push.addr = (to_push.extended != 0U) ? (CANx->sFIFOMailBox[0].RIR >> 3) : (CANx->sFIFOMailBox[0].RIR >> 21);
    to_push.data_len_code = MIN(CANx->sFIFOMailBox[0].RDTR & 0xFU, 8U);
    to_push.bus = bus_number;
    WORD_TO_BYTE_ARRAY(&to_push.data[0], CANx->sFIFOMailBox[0].RDLR);
    WORD_TO_BYTE_ARRAY(&to_push.data[4], CANx->sFIFOMailBox[0].RDHR);
    // All mailbox words are now local. DOS CAN0/1 can free the hardware slot
    // before checksum/forwarding/safety/queue work; their order stays intact.
    if (release_early) {
      CANx->RF0R = CAN_RF0R_RFOM0;
    }
#ifdef CAN_SERVICE_DIAGNOSTICS
    if (sampled) {
      rx_times[1] = microsecond_timer_get();
    }
#endif
    can_set_checksum(&to_push);

    // forwarding (panda only)
    mpu_safety_open();
    int bus_fwd_num = safety_fwd_hook(bus_number, to_push.addr);
    mpu_safety_close();
    if (bus_fwd_num >= 0) {
      // The canonical RX packet already has these flags and its checksum.
      // Existing stock forwarding does not mutate it or run a host TX hook.
      can_send(&to_push, bus_fwd_num, true);
      can_health[can_number].total_fwd_cnt += 1U;
    }
#ifdef CAN_SERVICE_DIAGNOSTICS
    if (sampled) {
      rx_times[2] = microsecond_timer_get();
    }
#endif

    mpu_safety_open();
    safety_rx_invalid += safety_rx_hook(&to_push) ? 0U : 1U;
    mpu_safety_close();
#ifdef CAN_SERVICE_DIAGNOSTICS
    if (sampled) {
      rx_times[3] = microsecond_timer_get();
    }
#endif
    ignition_can_hook(&to_push);

    led_set(LED_BLUE, true);
    rx_buffer_overflow += can_push(&can_rx_q, &to_push) ? 0U : 1U;

    // Other boards/buses retain the original release point.
    if (!release_early) {
      CANx->RF0R = CAN_RF0R_RFOM0;
    }
#ifdef CAN_SERVICE_DIAGNOSTICS
    if (sampled) {
      rx_times[4] = microsecond_timer_get();
      can_service_record_rx(&can_service_diagnostics, can_number, rx_times);
    }
#endif
  }
  // Handle FIFO-full/overrun IRQs even when no unread message remains.
  can_ack_rx_status(can_number);
}

static void CAN1_TX_IRQ_Handler(void) { process_can(0); }
static void CAN1_RX0_IRQ_Handler(void) { can_rx(0); }
static void CAN1_SCE_IRQ_Handler(void) { can_sce(0); }

static void CAN2_TX_IRQ_Handler(void) { process_can(1); }
static void CAN2_RX0_IRQ_Handler(void) { can_rx(1); }
static void CAN2_SCE_IRQ_Handler(void) { can_sce(1); }

static void CAN3_TX_IRQ_Handler(void) { process_can(2); }
static void CAN3_RX0_IRQ_Handler(void) { can_rx(2); }
static void CAN3_SCE_IRQ_Handler(void) { can_sce(2); }

bool can_init(uint8_t can_number) {
  bool ret = false;

  REGISTER_INTERRUPT(CAN1_TX_IRQn, CAN1_TX_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_1)
  REGISTER_INTERRUPT(CAN1_RX0_IRQn, CAN1_RX0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_1)
  REGISTER_INTERRUPT(CAN1_SCE_IRQn, CAN1_SCE_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_1)
  REGISTER_INTERRUPT(CAN2_TX_IRQn, CAN2_TX_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_2)
  REGISTER_INTERRUPT(CAN2_RX0_IRQn, CAN2_RX0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_2)
  REGISTER_INTERRUPT(CAN2_SCE_IRQn, CAN2_SCE_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_2)
  REGISTER_INTERRUPT(CAN3_TX_IRQn, CAN3_TX_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_3)
  REGISTER_INTERRUPT(CAN3_RX0_IRQn, CAN3_RX0_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_3)
  REGISTER_INTERRUPT(CAN3_SCE_IRQn, CAN3_SCE_IRQ_Handler, CAN_INTERRUPT_RATE, FAULT_INTERRUPT_RATE_CAN_3)

  if (can_number != 0xffU) {
    CAN_TypeDef *CANx = CANIF_FROM_CAN_NUM(can_number);
    ret = can_set_speed(can_number);
    ret &= llcan_init(CANx);
    // in case there are queued up messages
    process_can(can_number);
  }
  return ret;
}
