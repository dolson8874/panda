#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#define CAN_RF0R_FMP0 3U
#define CAN_RF0R_FULL0 8U
#define CAN_RF0R_FOVR0 16U
#define CAN_RF0R_RFOM0 32U
#define CAN_FMR_FINIT 1U
#define CAN_MSR_INAK 1U
#define CAN_INIT_TIMEOUT_MS 10U
#define CAN_IER_TMEIE 1U
#define CAN_IER_FMPIE0 2U
#define CAN_IER_FFIE0 4U
#define CAN_IER_FOVIE0 8U
#define CAN_IER_EWGIE 256U
#define CAN_IER_EPVIE 512U
#define CAN_IER_BOFIE 1024U
#define CAN_IER_LECIE 2048U
#define CAN_IER_ERRIE 32768U
#define PANDA_CAN_CNT 3U
#define HARNESS_STATUS_FLIPPED 1U
#define LED_BLUE 0U
static bool inject_overrun=false;
struct Rf0 {
 uint32_t value=0;
 operator uint32_t() const {return value;}
 Rf0& operator=(uint32_t write) {
  if ((write&CAN_RF0R_RFOM0) && (value&CAN_RF0R_FMP0)) {
   value--;
   if (inject_overrun) {value|=CAN_RF0R_FOVR0;inject_overrun=false;}
  }
  value &= ~(write & (CAN_RF0R_FULL0|CAN_RF0R_FOVR0));
  return *this;
 }
 Rf0& operator&=(uint32_t mask) {return *this=uint32_t(*this)&mask;}
 Rf0& operator|=(uint32_t mask) {return *this=uint32_t(*this)|mask;}
};
struct Filter {uint32_t FR1=0,FR2=0;};
struct Mail {uint32_t RIR=0,RDTR=0,RDLR=0,RDHR=0;};
struct CAN_TypeDef {uint32_t FMR=0,MSR=0,FA1R=0,IER=0;Rf0 RF0R;Filter sFilterRegister[28];Mail sFIFOMailBox[2];};
#define CAN1 (&hw[0])
#define CAN2 (&hw[1])
#define CAN3 (&hw[2])
CAN_TypeDef hw[3];CAN_TypeDef *cans[3]={&hw[0],&hw[1],&hw[2]};
struct Health {unsigned total_rx_cnt=0,total_fwd_cnt=0,total_rx_lost_cnt=0;} can_health[3];
struct CANPacket_t {uint32_t fd=0,returned=0,rejected=0,extended=0,addr=0,data_len_code=0,bus=0;uint8_t data[64]={};};
unsigned dlc_to_len[16]={0,1,2,3,4,5,6,7,8};
unsigned safety_rx_invalid=0,rx_buffer_overflow=0,can_rx_q=0,pushed=0;
#define CANIF_FROM_CAN_NUM(n) cans[n]
#define BUS_NUM_FROM_CAN_NUM(n) (n)
#define CAN_NAME_FROM_CANIF(p) "mock"
#define MIN(a,b) ((a)<(b)?(a):(b))
#define WORD_TO_BYTE_ARRAY(a,b) do {(void)(a);(void)(b);}while(0)
void can_set_checksum(CANPacket_t*){}
// FIFO/MMIO behavior is tested here; real MPU tracking has its own native test.
void mpu_safety_open(){}
void mpu_safety_close(){}
int safety_fwd_hook(unsigned,unsigned){return -1;}
void can_send(CANPacket_t*,int,bool){}
bool safety_rx_hook(CANPacket_t*){return true;}
void ignition_can_hook(CANPacket_t*){}
void led_set(unsigned,bool){}
bool can_push(unsigned*,CANPacket_t*){pushed++;return true;}
void print(const char*){}
void delay(unsigned){}
void register_set_bits(uint32_t *p,uint32_t v){*p|=v;}
void register_clear_bits(uint32_t *p,uint32_t v){*p&=~v;}
bool irq[3]={true,true,true};
void llcan_irq_enable(const CAN_TypeDef *p){for(unsigned i=0;i<3;i++)if(p==cans[i])irq[i]=true;}
void llcan_irq_disable(const CAN_TypeDef *p){for(unsigned i=0;i<3;i++)if(p==cans[i])irq[i]=false;}
struct {unsigned status=0;} harness;
struct Board {void (*set_ir_power)(unsigned);};
void ir(unsigned){};Board board={ir};Board *current_board=&board;
bool power_save_enabled=false,transceivers=true;
void enable_can_transceivers(bool v){transceivers=v;}
struct Bus {bool canfd_enabled=false;unsigned can_data_speed=0;} bus_config[3];
unsigned queue[3];unsigned *can_queues[3]={&queue[0],&queue[1],&queue[2]};
void can_clear(unsigned*){}

#include "can_under_test.h"
bool pending(unsigned n) {
 uint32_t flags=hw[n].RF0R;
 return irq[n] && (((hw[n].IER&CAN_IER_FMPIE0) && (flags&CAN_RF0R_FMP0)) ||
 ((hw[n].IER&CAN_IER_FOVIE0) && (flags&CAN_RF0R_FOVR0)) ||
 ((hw[n].IER&CAN_IER_FFIE0) && (flags&CAN_RF0R_FULL0)));
}
int main(int argc,char **argv) {
 assert(argc==7);
 unsigned n=std::strtoul(argv[1],nullptr,10);
 unsigned flags=std::strtoul(argv[2],nullptr,10);
 unsigned count=std::strtoul(argv[3],nullptr,10);
 bool power=std::strtoul(argv[4],nullptr,10)!=0;
 harness.status=std::strtoul(argv[5],nullptr,10);
 bool inject=std::strtoul(argv[6],nullptr,10)!=0;
 assert(n<3 && count<=3);
 hw[n].RF0R.value=count|flags;
 assert(llcan_init(cans[n]));
 // Initialization acknowledges stale W1C bits without releasing unread frames.
 assert(uint32_t(hw[n].RF0R)==count);
 power_save_enabled=power;
 assert(llcan_init(cans[n]));
 bool main_can=n==(harness.status==HARNESS_STATUS_FLIPPED?2U:0U);
 assert(irq[n]==(!power||main_can));
 hw[n].RF0R.value=count|flags;
 inject_overrun=inject;
 can_rx(n);
 assert(uint32_t(hw[n].RF0R)==0 && !pending(n));
 assert(pushed==count && can_health[n].total_rx_cnt==count);
 assert(can_health[n].total_rx_lost_cnt==unsigned((flags&CAN_RF0R_FOVR0)!=0)+unsigned(inject&&count));
 // An acknowledged status must neither retrigger nor be counted twice.
 for (unsigned i=0;i<10;i++) can_rx(n);
 assert(pushed==count);
 assert(can_health[n].total_rx_lost_cnt==unsigned((flags&CAN_RF0R_FOVR0)!=0)+unsigned(inject&&count));
 // Explicit wake-up is still allowed by the existing power-save API.
 if (power) {
  set_power_save_state(false);
  assert(!power_save_enabled && irq[1] && irq[harness.status==HARNESS_STATUS_FLIPPED?0:2]);
 }
 return 0;
}
