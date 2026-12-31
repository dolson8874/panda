// Actual firmware formatter/B6 handler with a mock UART ring, no USB device.
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define ENTER_CRITICAL() do {} while (0)
#define EXIT_CRITICAL() do {} while (0)
#define MIN(a,b) ((a)<(b)?(a):(b))
#define UNUSED(x) ((void)(x))
#define USBPACKET_MAX_SIZE 64U
#define HW_TYPE_DOS 6U
#include "board/can_irq_debug_replay.h"
static can_irq_debug_replay_t can_irq_debug_replay;
static uint8_t hw_type = HW_TYPE_DOS;
static uint32_t uptime_cnt = 30;
static const char *uart = "";
static bool debug_get_char(char *out) {if (!*uart) return false; *out=*uart++; return true;}
#include "b6_under_test.h"
static can_irq_snapshot_t records[9];
static can_irq_snapshot_t capture(unsigned slot) {
  const uint32_t irqs[]={19,20,22,63,64,66,74,75,77};
  can_irq_snapshot_t r={.magic=CAN_IRQ_SNAPSHOT_MAGIC,.version=1,.size=64,.index=slot,.flags=1,
    .irq=irqs[slot],.fault=1U<<(slot/3+2),.count=12001,.limit=12000,.uptime_s=1,.timer_us=707978,
    .ier=0x8f0f,.msr=4,.esr=0xff000013,.nvic_enabled=1,.can_number=slot/3};return r;
}
static unsigned read_bytes(char *out, unsigned capacity) {
  uint8_t temp[65];memset(temp,0xaa,sizeof(temp));
  unsigned n=read_debug_output(temp,capacity,true);
  assert(n<=64 && n<=capacity && temp[64]==0xaa);memcpy(out,temp,n);return n;
}
static unsigned drain(char *out,unsigned size,unsigned chunk) {
  unsigned n=0,k;
  do {assert(n+64<size);k=read_bytes(out+n,chunk);n+=k;}while(k);
  out[n]=0;return n;
}
int main(int argc,char **argv) {
  assert(argc==2 || argc==3);unsigned test=(unsigned)strtoul(argv[1],NULL,10);char out[20000];
  records[5]=capture(5);
  if(argc==3) {FILE *f=fopen(argv[2],"rb");assert(f && fread(&records[5],1,64,f)==64);fclose(f);}
  can_irq_snapshot_t before=records[5];
#ifndef STM32F4
  uart="original debug\r\n";
  assert(drain(out,sizeof(out),64)==16 && strcmp(out,"original debug\r\n")==0);
  assert(!can_irq_debug_replay.requested);return 0;
#else
  if(test==0) {
    for(unsigned i=0;i<2000;i++)can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,i);
    assert(!can_irq_debug_replay.length);assert(read_bytes(out,0)==0 && !can_irq_debug_replay.requested);
    // Fault was captured long before host. The ordinary ring no longer has it.
    uart="overwritten old text\n";drain(out,sizeof(out),64);
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,300);
    assert(can_irq_debug_replay.length>0 && can_irq_debug_replay.length<CAN_IRQ_DEBUG_LINE_BYTES);
    drain(out,sizeof(out),64);assert(strstr(out,CAN_IRQ_DEBUG_PREFIX));
    assert(strstr(out,"timer_us=0x000acd8a"));
  } else if(test==1) {
    read_bytes(out,1);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);
    unsigned len=can_irq_debug_replay.length;assert(len>64);
    char expected[512];memcpy(expected,can_irq_debug_replay.text,len);
    unsigned n=read_bytes(out,3);assert(n==3 && can_irq_debug_replay.attempts[5]==0);
    for(unsigned i=0;i<1000;i++)can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,100+i);
    n+=drain(out+n,sizeof(out)-n,1);assert(n==len && memcmp(out,expected,len)==0);
    assert(can_irq_debug_replay.attempts[5]==1);
  } else if(test==2) {
    read_bytes(out,1);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);drain(out,sizeof(out),64);
    assert(can_irq_debug_replay.attempts[5]==1);
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,31);assert(!can_irq_debug_replay.length);
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,32);assert(can_irq_debug_replay.length);
    uptime_cnt=32;drain(out,sizeof(out),64);assert(can_irq_debug_replay.attempts[5]==2);
    for(unsigned i=33;i<3000;i++)can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,i);
    assert(!can_irq_debug_replay.length);uart="still ordinary\n";drain(out,sizeof(out),64);assert(strcmp(out,"still ordinary\n")==0);
  } else if(test==3) {
    for(unsigned slot=0;slot<9;slot++)records[slot]=capture(slot);
    read_bytes(out,1);
    for(unsigned n=0;n<18;n++) {
      uptime_cnt=30+n*3;can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,uptime_cnt);
      assert(can_irq_debug_replay.length && can_irq_debug_replay.slot==n%9);
      drain(out,sizeof(out),64);
    }
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,100);assert(!can_irq_debug_replay.length);
    for(unsigned i=0;i<9;i++)assert(can_irq_debug_replay.attempts[i]==2);
  } else if(test==4) {
    read_bytes(out,1);uart="partial ordinary line\nnext ordinary line\n";
    assert(read_bytes(out,3)==3);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);
    unsigned n=drain(out+3,sizeof(out)-3,64)+3;
    assert(n>can_irq_debug_replay.attempts[5]);
    assert(strncmp(out,"partial ordinary line\n\n" CAN_IRQ_DEBUG_PREFIX,strlen("partial ordinary line\n\n" CAN_IRQ_DEBUG_PREFIX))==0);
    assert(strstr(out,"\nnext ordinary line\n"));
  } else if(test==5) {
    hw_type=0;uart="another F4\n";drain(out,sizeof(out),64);assert(!can_irq_debug_replay.requested);
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);assert(!can_irq_debug_replay.length);
  } else if(test==6) {
    read_bytes(out,1);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);drain(out,sizeof(out),64);
    records[4]=capture(4);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,31);
    assert(can_irq_debug_replay.slot==4);drain(out,sizeof(out),64);
  } else if(test==7) {
    can_irq_debug_replay.requested=true;can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);
    uint8_t data[64];assert(read_debug_output(data,64,false)==0 && can_irq_debug_replay.offset==0);
    drain(out,sizeof(out),128);assert(can_irq_debug_replay.attempts[5]==1);
  } else if(test==8) {
    can_irq_debug_replay.requested=true;records[5].flags=0;
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);assert(!can_irq_debug_replay.length);
    records[5]=before;records[5].index=9;
    can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);assert(!can_irq_debug_replay.length);
  } else if(test==9) {
    can_irq_debug_replay.requested=true;can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);
    read_bytes(out,64);memset(&can_irq_debug_replay,0,sizeof(can_irq_debug_replay));memset(records,0,sizeof(records));
    read_bytes(out,64);can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,100);assert(!can_irq_debug_replay.length);
    return 0;
  } else if(test==10) {
    // Export the exact firmware text for the host paired parser test.
    can_irq_debug_replay.requested=true;can_irq_debug_prepare(&can_irq_debug_replay,records,NULL,30);
    drain(out,sizeof(out),17);fputs(out,stdout);
  } else if(test>=11 && test<=14) {
    can_irq_context_t contexts[9]={0};
    contexts[5]=(can_irq_context_t){.uptime_s=1,.timer_us=before.timer_us,.btr=0x81080004,.mcr=0x40,
      .safety_mode=0,.safety_param=7,.init_phase=CAN_IRQ_CONFIG_CAN_INIT,.config_flags=11,
      .pb_moder=0x2800,.pb_afr0=0x9900000,.pb_afr1=0x990000,.pb_odr=0x400,.pc_odr=0x2000};
    can_irq_debug_replay.requested=true;
    if(test==12) contexts[5].timer_us++;
    can_irq_debug_prepare(&can_irq_debug_replay,records,contexts,30);
    unsigned length=can_irq_debug_replay.length;
    assert(length<sizeof(can_irq_debug_replay.text));
    if(test==12) {
      drain(out,sizeof(out),64);assert(!strstr(out,CAN_IRQ_CONTEXT_PREFIX));
    } else {
      char expected[1024];memcpy(expected,can_irq_debug_replay.text,length);
      unsigned n=read_bytes(out,3);assert(can_irq_debug_replay.attempts[5]==0);
      if(test==14) contexts[5].btr=0; // Already prepared bytes stay immutable.
      n+=drain(out+n,sizeof(out)-n,17);
      assert(n==length && memcmp(out,expected,n)==0 && can_irq_debug_replay.attempts[5]==1);
      assert(strstr(out,CAN_IRQ_DEBUG_PREFIX) && strstr(out,CAN_IRQ_CONTEXT_PREFIX));
      assert(strstr(out,"btr=0x81080004") && strstr(out,"init_phase=0x00000003"));
      if(test==11) fputs(out,stdout);
      if(test==13) {
        for(unsigned i=0;i<9;i++){records[i]=capture(i);contexts[i]=contexts[5];}
        for(unsigned i=0;i<17;i++){
          uptime_cnt=33+i*3;can_irq_debug_prepare(&can_irq_debug_replay,records,contexts,uptime_cnt);
          assert(can_irq_debug_replay.length);drain(out,sizeof(out),64);
        }
        for(unsigned i=0;i<9;i++)assert(can_irq_debug_replay.attempts[i]==2);
        can_irq_debug_prepare(&can_irq_debug_replay,records,contexts,1000);assert(!can_irq_debug_replay.length);
      }
    }
  } else assert(false);
  assert(memcmp(&records[5],&before,sizeof(before))==0 || test==8);
  return 0;
#endif
}
