// Production capture/IRQ/USB-control bodies with mock registers; no hardware.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board/can_irq_snapshot.h"
#include "board/relay_readback_snapshot.h"
#ifdef STM32F4
static relay_readback_snapshot_t relay_readback_snapshot;
#endif
#define PANDA_CAN_CNT 3U
#define HARNESS_STATUS_FLIPPED 1U
#define ENTER_CRITICAL() do {} while(0)
#define EXIT_CRITICAL() do {} while(0)
#define COMPILE_TIME_ASSERT(x) _Static_assert((x), #x)
typedef int IRQn_Type;
enum {CAN1_TX_IRQn=19,CAN1_RX0_IRQn=20,CAN1_SCE_IRQn=22,
      CAN2_TX_IRQn=63,CAN2_RX0_IRQn=64,CAN2_SCE_IRQn=66,
      CAN3_TX_IRQn=74,CAN3_RX0_IRQn=75,CAN3_SCE_IRQn=77};
typedef struct {uint32_t IER,RF0R,MSR,ESR,BTR,MCR;} CAN_TypeDef;
static CAN_TypeDef hardware[3];
#define HW_TYPE_DOS 6U
static uint8_t hw_type=HW_TYPE_DOS;
static bool can_silent=true, can_loopback=false;
static struct {uint16_t current_safety_mode,current_safety_param;} safety_setup;
static struct {uint32_t MODER,AFR[2],ODR;} gpio_b,gpio_c;
#define GPIOB (&gpio_b)
#define GPIOC (&gpio_c)

#define CAN1 (&hardware[0])
#define CAN2 (&hardware[1])
#define CAN3 (&hardware[2])
#define CANIF_FROM_CAN_NUM(n) (&hardware[n])
static struct {uint32_t ISER[8],ISPR[8];} nvic;
#define NVIC (&nvic)
static struct {unsigned status;} harness;
static bool power_save_enabled=true;
static uint32_t uptime_cnt=1234U, clock_us=0xfffffff0U;
static uint32_t flags_before_handler, handled, faults;
static bool check_interrupt_rate=true;
static bool can_irq_rate_reported[102];
#define FAULT_INTERRUPT_RATE_CAN_1 4U
#define FAULT_INTERRUPT_RATE_CAN_2 8U
#define FAULT_INTERRUPT_RATE_CAN_3 16U
static uint32_t interrupt_timer_windows=17U,idle_time,busy_time;
typedef struct {void (*handler)(void);uint32_t call_counter,max_call_rate,call_rate_fault;} interrupt;
static interrupt interrupts[102];
static uint32_t microsecond_timer_get(void) {return clock_us++;}
static uint32_t get_ts_elapsed(uint32_t now,uint32_t old) {return now-old;}
static void fault_occurred(uint32_t f) {faults|=f;}
static void report_can_irq_rate(IRQn_Type irq) {can_irq_rate_reported[irq]=true;}
typedef struct {uint8_t request;uint16_t param1,param2,length;} ControlPacket_t;
#include "snapshot_under_test.h"
#ifdef STM32F4
static void handler(void) {flags_before_handler=hardware[1].RF0R;hardware[1].RF0R=0;handled++;}
static can_irq_snapshot_t read_slot(unsigned slot) {
 uint8_t output[65];memset(output,0xcc,sizeof(output));
 ControlPacket_t request={.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=slot,.length=64};
 assert(read_control(&request,output)==64 && output[64]==0xcc);
 can_irq_snapshot_t record;memcpy(&record,output,sizeof(record));return record;
}
#endif
int main(int argc,char**argv) {
 assert(argc==2);unsigned test=(unsigned)strtoul(argv[1],NULL,10);
 assert(sizeof(can_irq_snapshot_t)==64 && sizeof(can_irq_snapshot_info_t)==8);
 ControlPacket_t request={.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=0xffff,.length=8};
 uint8_t output[65];memset(output,0xcc,sizeof(output));
 assert(read_control(&request,output)==8 && output[8]==0xcc);
 can_irq_snapshot_info_t info;memcpy(&info,output,sizeof(info));
 assert(info.magic==CAN_IRQ_SNAPSHOT_MAGIC && info.version==1 && info.record_size==64);
#ifdef STM32F4
 assert(info.supported==1 && info.capacity==9);
 if(test==0) {
  for(unsigned slot=0;slot<9;slot++){can_irq_snapshot_t r=read_slot(slot);assert(r.flags==0);}
 } else if(test==1 || test==2) {
  harness.status=test==2;
  hardware[1]=(CAN_TypeDef){.IER=0x000f0017,.RF0R=0x1b,.MSR=0x123,.ESR=0x76543210};
  nvic.ISER[2]=nvic.ISPR[2]=1;
  interrupts[64]=(interrupt){handler,12000,12000,0x8};
  handle_interrupt(64);
  can_irq_snapshot_t r=read_slot(4);
  assert(r.flags==(test==2?7:3) && r.index==4 && r.irq==64 && r.can_number==1);
  assert(r.count==12001 && r.limit==12000 && r.window==17 && r.uptime_s==1234);
  assert(r.ier==0xf0017 && r.rf0r==0x1b && r.msr==0x123 && r.esr==0x76543210);
  assert(r.nvic_enabled==1 && r.nvic_pending==1 && r.fault==8);
  assert(flags_before_handler==0x1b && hardware[1].RF0R==0 && faults==8 && handled==1);
  for(unsigned i=0;i<100;i++) handle_interrupt(64);
  can_irq_snapshot_t again=read_slot(4);assert(memcmp(&r,&again,64)==0);
  assert(handled==101 && faults==8);
 } else if(test==3) {
  for(unsigned can=0;can<3;can++)for(unsigned kind=0;kind<3;kind++) {
   unsigned irq=can_irq_number[can][kind];interrupts[irq].call_rate_fault=can+1;
   can_irq_snapshot_capture(irq,42,40,17);
   can_irq_snapshot_t r=read_slot(can*3+kind);assert(r.irq==irq && r.can_number==can && r.count==42);
  }
  can_irq_snapshot_t saved[9];memcpy(saved,can_irq_snapshots,sizeof(saved));
  can_irq_snapshot_capture(67,4000,3000,20);assert(memcmp(saved,can_irq_snapshots,sizeof(saved))==0);
 } else if(test==4) {
  interrupts[64]=(interrupt){handler,11999,12000,8};handle_interrupt(64);
  can_irq_snapshot_t r=read_slot(4);assert(r.flags==0 && faults==0);
  check_interrupt_rate=false;handle_interrupt(64);r=read_slot(4);assert(r.flags==0 && faults==0);
 } else if(test==5) {
  for(unsigned n=0;n<64;n++) {
   request=(ControlPacket_t){.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=4,.length=n};
   memset(output,0xcc,sizeof(output));assert(read_control(&request,output)==0);
   for(unsigned i=0;i<65;i++)assert(output[i]==0xcc);
  }
  request=(ControlPacket_t){.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=9,.length=64};assert(read_control(&request,output)==0);
  request.param1=4;request.param2=1;assert(read_control(&request,output)==0);
 } else if(test==6) {
  for(unsigned size=0;size<8;size++){request.length=size;assert(read_control(&request,output)==0);}
 } else if(test>=7 && test<=9) {
  relay_readback_snapshot.magic=RELAY_READBACK_MAGIC;
  relay_readback_snapshot.version=1;relay_readback_snapshot.size=64;
  relay_readback_snapshot.flags=RELAY_READBACK_FIRST_VALID;
  relay_readback_snapshot.first_uptime_s=7;
  relay_readback_snapshot_t before=relay_readback_snapshot;
  request=(ControlPacket_t){.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=RELAY_READBACK_SELECTOR,.length=64};
  if(test==8) request.length=63;
  if(test==9) request.param2=1;
  memset(output,0xcc,sizeof(output));
  int n=read_control(&request,output);
  assert(n==(test==7?64:0) && output[64]==0xcc);
  if(test==7) assert(memcmp(output,&before,64)==0);
  else for(unsigned i=0;i<65;i++)assert(output[i]==0xcc);
  assert(memcmp(&before,&relay_readback_snapshot,64)==0);
 } else if(test==10 || test==11) {
  hw_type=test==10?HW_TYPE_DOS:0;
  hardware[1]=(CAN_TypeDef){.BTR=0x81080004,.MCR=0x40,.IER=0x8f0f};
  safety_setup.current_safety_mode=0; safety_setup.current_safety_param=7;
  can_irq_config_phase=CAN_IRQ_CONFIG_CAN_INIT;
  gpio_b.MODER=0x2800;gpio_b.AFR[0]=0x9900000;gpio_b.AFR[1]=0x990000;
  gpio_b.ODR=0x400;gpio_c.ODR=0x2000;
  can_irq_snapshot_capture(66,12001,12000,0);
  can_irq_context_t c=can_irq_contexts[5];
  assert(read_slot(5).flags!=0);
  if(test==10) {
   assert(c.btr==0x81080004 && c.mcr==0x40 && c.safety_mode==0 && c.safety_param==7);
   assert(c.config_flags==11 && c.init_phase==CAN_IRQ_CONFIG_CAN_INIT);
   assert(c.timer_us==read_slot(5).timer_us && c.uptime_s==1234);
   assert(c.pb_moder==0x2800 && c.pb_afr0==0x9900000 && c.pb_afr1==0x990000 && c.pb_odr==0x400 && c.pc_odr==0x2000);
   hardware[1].BTR=0;can_silent=false;gpio_c.ODR=0;can_irq_config_phase=CAN_IRQ_CONFIG_RETURNED;
   can_irq_snapshot_capture(66,13000,12000,1);
   assert(memcmp(&c,&can_irq_contexts[5],sizeof(c))==0);
  } else assert(c.config_flags==0);
 } else {assert(false);}
#else
 assert(info.supported==0 && info.capacity==0);
 request=(ControlPacket_t){.request=CAN_IRQ_SNAPSHOT_REQUEST,.param1=4,.length=64};assert(read_control(&request,output)==0);
 request.param1=RELAY_READBACK_SELECTOR;assert(read_control(&request,output)==0);
 (void)test;
#endif
 return 0;
}
