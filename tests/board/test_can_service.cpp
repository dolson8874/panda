#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>
#define ENTER_CRITICAL() do {} while (0)
#define EXIT_CRITICAL() do {} while (0)
#include "board/can_service_debug_replay.h"
#define CAN_RF0R_FMP0 3U
#define CAN_RF0R_FULL0 8U
#define CAN_RF0R_FOVR0 16U
#define CAN_RF0R_RFOM0 32U
#define CAN_MSR_ERRI 4U
#define CAN_TSR_ABRQ0 128U
#define CAN_ESR_BOFF 4U
#define CAN_ESR_BOFF_Pos 2U
#define CAN_ESR_EWGF 1U
#define CAN_ESR_EWGF_Pos 0U
#define CAN_ESR_EPVF 2U
#define CAN_ESR_EPVF_Pos 1U
#define CAN_ESR_LEC 0x70U
#define CAN_ESR_LEC_Pos 4U
#define CAN_ESR_REC 0xff000000U
#define CAN_ESR_REC_Pos 24U
#define CAN_ESR_TEC 0x00ff0000U
#define CAN_ESR_TEC_Pos 16U
#define CAN_INTERRUPT_RATE 12000U
#define MIN(a,b) ((a)<(b)?(a):(b))
#define LED_BLUE 0U
#define HW_TYPE_DOS 6U
static unsigned hw_type=HW_TYPE_DOS;
#define WORD_TO_BYTE_ARRAY(p,w) std::memcpy((p), &(w), 4)
struct Mail {uint32_t RIR=0, RDTR=8, RDLR=0, RDHR=0;};
struct CAN_TypeDef;
struct Fifo {
  CAN_TypeDef *owner=nullptr;
  uint32_t flags=0;
  operator uint32_t() const;
  Fifo& operator=(uint32_t write);
};
struct Msr {
  uint32_t value=0;
  operator uint32_t() const {return value;}
  Msr& operator|=(uint32_t write) {value &= ~(value|write); return *this;}
};
struct CAN_TypeDef {uint32_t TSR=0, IER=0x8f0f, ESR=0;Msr MSR;Fifo RF0R;Mail sFIFOMailBox[1];std::deque<unsigned> q;};
static CAN_TypeDef hw[3];
static void mailbox(CAN_TypeDef *h) {
  if (!h->q.empty()) {
    unsigned a=h->q.front();h->sFIFOMailBox[0]={a<<21,8,a,~a};
  }
}
Fifo::operator uint32_t() const {return static_cast<uint32_t>(owner->q.size())|flags;}
Fifo& Fifo::operator=(uint32_t write) {
  if ((write&CAN_RF0R_RFOM0) && !owner->q.empty()) {owner->q.pop_front();mailbox(owner);}
  flags &= ~(write&(CAN_RF0R_FULL0|CAN_RF0R_FOVR0));return *this;
}
static void arrive(unsigned n,unsigned addr) {
  if(hw[n].q.size()==3) {hw[n].q.back()=addr;hw[n].RF0R.flags|=CAN_RF0R_FOVR0;}
  else hw[n].q.push_back(addr);
  if(hw[n].q.size()==3) hw[n].RF0R.flags|=CAN_RF0R_FULL0;
  mailbox(&hw[n]);
}
#define CANIF_FROM_CAN_NUM(n) (&hw[n])
static bool flipped=false;
#define BUS_NUM_FROM_CAN_NUM(n) ((flipped && ((n)!=1U)) ? 2U-(n) : (n))
static struct Health {
  uint32_t total_rx_lost_cnt=0,total_rx_cnt=0,total_fwd_cnt=0,can_core_reset_cnt=0,total_error_cnt=0;
  uint32_t bus_off=0,bus_off_cnt=0,error_warning=0,error_passive=0,last_error=0,last_stored_error=0;
  uint32_t receive_error_cnt=0,transmit_error_cnt=0,irq0_call_rate=0,irq1_call_rate=0,irq2_call_rate=0;
} can_health[3];
static struct {unsigned call_rate=0,call_counter=0;} interrupts[100];
static unsigned can_irq_number[3][3]={{19,20,22},{63,64,66},{74,75,77}};
static unsigned uptime_cnt=1,interrupt_timer_windows=0,now_us=100;
static struct {uint16_t current_safety_mode=15;} safety_setup;
static bool is_car_safety_mode(uint16_t mode){return mode==15;}
static unsigned microsecond_timer_get(){return now_us++;}
static can_service_diagnostics_t can_service_diagnostics;
struct CANPacket_t {unsigned fd=0,returned=0,rejected=0,extended=0,addr=0,data_len_code=0,bus=0;uint8_t data[64]={};};
static unsigned dlc_to_len[16]={0,1,2,3,4,5,6,7,8};
static unsigned safety_rx_invalid=0,rx_buffer_overflow=0,can_rx_q=0,bus=1;
static bool inject=false,forward=false;
static std::vector<unsigned> received,forwarded;
static std::vector<std::string> hooks;
static unsigned checksum_calls=0;
static void verify(const CANPacket_t *p){unsigned a,b;std::memcpy(&a,p->data,4);std::memcpy(&b,p->data+4,4);assert(a==p->addr && b==~p->addr);}
static void can_set_checksum(CANPacket_t *p) {checksum_calls++;verify(p);if(inject && p->addr==0x100){inject=false;arrive(bus,0x103);}}
static void mpu_safety_open(){}
static void mpu_safety_close(){}
static int safety_fwd_hook(unsigned,unsigned){return forward?2:-1;}
static void can_send(CANPacket_t *p,int,bool){verify(p);assert(!p->fd && !p->returned && !p->rejected && !p->extended && p->data_len_code==8 && p->bus==BUS_NUM_FROM_CAN_NUM(bus));forwarded.push_back(p->addr);hooks.push_back("forward");}
static bool safety_rx_hook(CANPacket_t *p){verify(p);hooks.push_back("safety");return true;}
static void ignition_can_hook(CANPacket_t*){hooks.push_back("ignition");}
static void led_set(unsigned,bool){}
static bool can_push(unsigned*,CANPacket_t *p){verify(p);received.push_back(p->addr);hooks.push_back("queue");return true;}
#include "driver_under_test.h"
int main(int argc,char **argv) {
  assert(argc>=2);
  for(auto &h:hw)h.RF0R.owner=&h;
  can_service_diagnostics.enabled=true;
  std::string mode=argv[1];
  if(mode=="rx") {
    assert(argc==7);bus=std::strtoul(argv[2],nullptr,10);can_service_diagnostics.enabled=std::strtoul(argv[3],nullptr,10);
    hw_type=can_service_diagnostics.enabled?HW_TYPE_DOS:0;
    bool burst=std::strtoul(argv[4],nullptr,10);inject=burst;forward=std::strtoul(argv[5],nullptr,10);
    flipped=std::strtoul(argv[6],nullptr,10);
    arrive(bus,0x100);arrive(bus,0x101);arrive(bus,0x102);
    can_rx(bus);assert(hw[bus].q.empty());assert(!(uint32_t(hw[bus].RF0R)&(CAN_RF0R_FULL0|CAN_RF0R_FOVR0)));
    bool early=false;
#ifndef BASELINE
    early=(bus==1 || BUS_NUM_FROM_CAN_NUM(bus)==0) && hw_type==HW_TYPE_DOS;
#endif
    std::vector<unsigned> expect={0x100,0x101,0x102};
    if(burst){if(early)expect.push_back(0x103);else expect={0x100,0x101,0x103};}
    assert(received==expect);assert(can_health[bus].total_rx_cnt==expect.size());
#ifdef BASELINE
    assert(checksum_calls==expect.size()*(forward?2:1));
#else
    assert(checksum_calls==expect.size());
#endif
    assert(can_health[bus].total_rx_lost_cnt==unsigned(burst&&!early));
    if(forward)assert(forwarded==expect);else assert(forwarded.empty());
    std::vector<std::string> order;
    for(auto a:expect){(void)a;if(forward)order.push_back("forward");order.insert(order.end(),{"safety","ignition","queue"});}
    assert(hooks==order);can_rx(bus);assert(received==expect);
    std::printf("received=%zu lost=%u\n",received.size(),can_health[bus].total_rx_lost_cnt);return 0;
  }
  if(mode=="sce") {
    for(unsigned count:{1U,2U,3U,12001U,12002U,12003U}) {
      interrupts[66].call_counter=count;hw[1].MSR.value=4;hw[1].ESR=0xff000023;
      can_sce(1);
    }
    assert(can_health[1].total_error_cnt==6 && can_health[1].can_core_reset_cnt==6);
    for(unsigned slot=0;slot<4;slot++) {
      const auto &r=can_service_diagnostics.records[slot];assert(r.valid && r.msr==4 && r.after_msr==0 && r.esr==r.after_esr);
      assert(r.count==(slot<2?slot+1:12001+slot-2));assert(r.done_us>=r.timer_us);
    }
    auto before=can_service_diagnostics.records[0];interrupts[66].call_counter=1;can_sce(1);
    assert(!std::memcmp(&before,&can_service_diagnostics.records[0],sizeof(before)));return 0;
  }
  if(mode=="wrap") {
    can_service_record_isr(&can_service_diagnostics,64,0xfffffff0U,8);assert(can_service_diagnostics.peak_isr.duration_us==24);
    can_service_diagnostics.critical_start_us=0xfffffffeU;can_service_diagnostics.critical_irq=CAN_SERVICE_THREAD;
    can_service_record_critical(&can_service_diagnostics,2);assert(can_service_diagnostics.peak_critical.duration_us==4);
    can_service_record_isr(&can_service_diagnostics,66,1,2);assert(can_service_diagnostics.peak_isr.irq==64);return 0;
  }
  if(mode=="bounded") {
    auto &d=can_service_diagnostics;assert(can_service_fifo_slot(&d,false,0)==4);
    d.records[4].valid=1;assert(can_service_fifo_slot(&d,false,0)==CAN_SERVICE_RECORDS);assert(can_service_fifo_slot(&d,true,1)==5);
    d.records[5].valid=1;assert(can_service_fifo_slot(&d,true,59)==CAN_SERVICE_RECORDS);assert(can_service_fifo_slot(&d,true,60)==6);
    d.records[6].valid=1;
    for(unsigned n=0;n<100000;n++)assert(can_service_fifo_slot(&d,true,n)==CAN_SERVICE_RECORDS);
    assert(can_service_fifo_bus_slot(&d,0,false,0)==7);d.records[7].valid=1;
    assert(can_service_fifo_bus_slot(&d,0,true,1)==8);d.records[8].valid=1;
    assert(can_service_fifo_bus_slot(&d,0,true,60)==9);d.records[9].valid=1;
    assert(can_service_fifo_bus_slot(&d,0,true,100)==CAN_SERVICE_RECORDS);
    assert(can_service_fifo_bus_slot(&d,2,true,100)==CAN_SERVICE_RECORDS);
    d.enabled=false;assert(can_service_sce_slot(&d,1,12000)==CAN_SERVICE_RECORDS);assert(can_service_fifo_slot(&d,true,60)==CAN_SERVICE_RECORDS);return 0;
  }
  if(mode=="phases") {
    auto &d=can_service_diagnostics;
    const uint32_t a[5]={0xfffffff0U,0xfffffff4U,0xfffffffeU,4U,8U};
    can_service_record_rx(&d,1,a);assert(d.rx[1].samples==1 && d.rx[1].max_us[0]==4 && d.rx[1].max_us[1]==10 && d.rx[1].max_us[2]==6 && d.rx[1].max_us[3]==4);
    const uint32_t b[5]={1000100,1000102,1000105,1000109,1000114};
    can_service_record_rx(&d,1,b);assert(d.rx[1].samples==1 && d.rx[1].max_us[0]==2);
    d.rx[1].sum_us[0]=UINT32_MAX;can_service_record_rx(&d,1,b);assert(d.rx[1].sum_us[0]==UINT32_MAX);
    d.enabled=false;can_service_record_rx(&d,1,b);assert(d.rx[1].samples==2);return 0;
  }
  if(mode=="recent") {
    auto &d=can_service_diagnostics;
    can_service_record_isr(&d,24,1,27001);can_service_record_isr(&d,75,1100000,1100010);
    assert(d.peak_isr.duration_us==27000 && d.recent_isr.duration_us==10);
    can_service_record_t r={};r.timer_us=1100020;can_service_context(&d,&r);assert(r.recent_isr.irq==75);
    r={};r.timer_us=2200020;can_service_context(&d,&r);assert(r.recent_isr.end_us==0);
    return 0;
  }
  if(mode=="sample") {
    bus=0;
    for(unsigned i=0;i<130;i++){arrive(bus,0x200+i);can_rx(bus);}
    assert(can_service_diagnostics.rx_sequence[0]==130 && can_service_diagnostics.rx[0].samples==3);
    assert(can_service_diagnostics.rx[0].max_us[0]>0 && can_service_diagnostics.rx[0].max_us[3]>0);return 0;
  }
  if(mode=="replay") {
    auto &d=can_service_diagnostics;
    for(auto &r:d.records){std::memset(&r,0xff,sizeof(r));r.valid=1;}
    can_irq_debug_replay_t state={};state.requested=true;char all[40000];unsigned total=0;uint8_t bytes[64];
    for(unsigned pass=0;pass<2;pass++) {
      for(unsigned i=0;i<CAN_SERVICE_RECORDS;i++) {
        can_service_debug_prepare(&state,&d,10+pass*2);assert(state.length>0 && state.length<2*CAN_IRQ_DEBUG_LINE_BYTES);
        unsigned n;while((n=can_irq_debug_read(&state,bytes,13,10+pass*2))){assert(total+n<sizeof(all));std::memcpy(all+total,bytes,n);total+=n;}
      }
    }
    can_service_debug_prepare(&state,&d,100);assert(state.length==0);all[total]=0;
    assert(total<2U*CAN_SERVICE_RECORDS*2U*CAN_IRQ_DEBUG_LINE_BYTES);
    assert(std::strstr(all,"stage_profile=") && std::strstr(all,"safety_max="));
    std::printf("service_bytes=%u state_bytes=%zu diag_bytes=%zu\n",total,sizeof(state),sizeof(d));return 0;
  }
  assert(false);
}
