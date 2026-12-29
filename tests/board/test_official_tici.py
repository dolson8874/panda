"""Official C3 ADC/fan behavior with synthetic MMIO, without device access."""
import hashlib
import os
from pathlib import Path
import subprocess

import pytest
from panda import Panda, PandaProtocolMismatch

ROOT = Path(__file__).resolve().parents[2]


def function(source, signature):
  start = source.index(signature)
  opening = source.index('{', start)
  depth = 0
  for end in range(opening, len(source)):
    depth += (source[end] == '{') - (source[end] == '}')
    if depth == 0:
      return source[start:end + 1]
  raise AssertionError(signature)


@pytest.fixture(scope='module')
def native(tmp_path_factory):
  folder = tmp_path_factory.mktemp('official-tici-mmio')
  fan = function((ROOT / 'board/boards/dos.h').read_text(), 'static void dos_set_fan_enabled(')
  source = folder / 'native.c'
  source.write_text('''#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#define MIN(a,b) ((a)<(b)?(a):(b))
typedef struct {volatile uint32_t SMPR1,SMPR2,JSQR,SR,CR2,JDR1,CCR;} ADC_TypeDef;
static ADC_TypeDef test_adc;
#define ADC (&test_adc)
#define ADC1 (&test_adc)
#define ADC_CCR_TSVREFE (1U<<23)
#define ADC_CCR_VBATE (1U<<22)
#define ADC_CR2_ADON 1U
#define ADC_CR2_JSWSTART (1U<<30)
static unsigned reads, complete_after;
static uint32_t ready_mask(void) { reads++; if (complete_after && reads>=complete_after) test_adc.SR|=1U; return 1U; }
#define ADC_SR_JEOC ready_mask()
static uint16_t calibration=1500;
#include "board/stm32f4/lladc_declarations.h"
#undef VREFINT_CAL_ADDR
#define VREFINT_CAL_ADDR (&calibration)
static unsigned critical, faults;
static uint32_t last_fault;
#define ENTER_CRITICAL() (critical++)
#define EXIT_CRITICAL() (critical--)
#define FAULT_ADC 1U
static void fault_occurred_value(unsigned fault,uint32_t value) {assert(fault==FAULT_ADC);faults++;last_fault=value;}
static void register_set(volatile uint32_t *where,uint32_t value,uint32_t mask) {*where=(*where&~mask)|value;}
static const struct {unsigned avdd_mV;} board={3300};
#define current_board (&board)
#include "board/stm32f4/lladc.h"
static struct {unsigned power,rpm;} fan_state;
static bool gpio;
#define GPIOA 0U
static void set_gpio_output(unsigned port,unsigned pin,bool value) {assert(port==GPIOA&&pin==1);gpio=value;}
''' + fan + '''
int main(int argc,char **argv) {
 assert(argc==2); int mode=atoi(argv[1]);
 if (mode==0) {test_adc.CCR=ADC_CCR_VBATE;adc_init(&test_adc);assert((test_adc.CCR&(ADC_CCR_VBATE|ADC_CCR_TSVREFE))==ADC_CCR_TSVREFE);}
 else if (mode==1) {test_adc.JDR1=1234;complete_after=4;assert(adc_get_mV(&(adc_signal_t){&test_adc,12,SAMPLETIME_480_CYCLES})==(1234U*3300U)/4095U);assert(reads>=4);}
 else if (mode==2) {test_adc.JDR1=4095;assert(adc_get_raw(&(adc_signal_t){&test_adc,4,SAMPLETIME_480_CYCLES})==0);assert(reads>=10000&&reads<=10003);}
 else if (mode==3) {test_adc.JDR1=1500;complete_after=2;adc_check(3300);assert(faults==0&&critical==0);}
 else if (mode==4) {test_adc.JDR1=0;adc_check(3300);assert(faults==1&&last_fault==0&&critical==0);}
 else if (mode==5) {test_adc.JDR1=1000;complete_after=2;adc_check(3300);assert(faults==1&&last_fault==4950&&critical==0);}
 else if (mode==6) {fan_state.power=50;fan_state.rpm=2000;for(int i=0;i<1000;i++){dos_set_fan_enabled(true);assert(gpio);}}
 else if (mode==7) {fan_state.power=50;for(int i=0;i<24;i++){dos_set_fan_enabled(true);assert(gpio);}dos_set_fan_enabled(true);assert(!gpio);dos_set_fan_enabled(true);assert(gpio);}
 else if (mode==8) {for(int i=0;i<1000;i++){dos_set_fan_enabled(false);assert(!gpio);}}
 else return 2;
 return 0;
}
''')
  executable = folder / 'native'
  subprocess.run([os.getenv('CC', 'gcc'), '-std=c11', '-Wall', '-Wextra', '-Werror', '-fsanitize=undefined',
                  '-fno-sanitize-recover=undefined', '-I', str(ROOT), '-I', str(ROOT / 'board/stm32f4'),
                  str(source), '-o', str(executable)], check=True, capture_output=True, text=True)
  return executable


@pytest.mark.parametrize('scenario', range(9))
def test_adc_and_fan_production_functions(native, scenario):
  subprocess.run([str(native), str(scenario)], check=True, timeout=2)


def test_unknown_app_is_not_misidentified_as_an_h7():
  p = Panda.__new__(Panda)
  p._handle_open = False
  p.bootstub = False
  p.get_type = lambda: b'\x00'
  with pytest.raises(PandaProtocolMismatch):
    p.get_mcu_type()


def test_current_health_layout_matches_official_c3_release():
  # Official C3 release f1b32efc; changing the wire layout requires paired review.
  assert hashlib.sha256((ROOT / 'board/health.h').read_bytes()).hexdigest() == 'faa039d8c522e3f5fd6e296c62626b96c61ff1cc25e05c99b73020b6f65bba07'
