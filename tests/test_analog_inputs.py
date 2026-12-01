"""Execute the production STM32 analog drivers against channel-selecting HAL mocks."""
import json
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
_snapshot_header=(ROOT/'Core/Inc/daq_board.h').read_text()
SNAPSHOT_TYPE=_snapshot_header[_snapshot_header.index('typedef struct'):_snapshot_header.index('daq_snapshot_t;')+len('daq_snapshot_t;')]

HAL = r'''
#ifndef MOCK_HAL_H
#define MOCK_HAL_H
#include <stdint.h>
#include <stddef.h>
typedef enum {HAL_OK, HAL_ERROR, HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct {uint32_t CHSELR, CR, ISR, OR;} ADC_Instance;
typedef struct {ADC_Instance *Instance; uint32_t State;} ADC_HandleTypeDef;
typedef struct {uint32_t Channel, Rank, SamplingTime, SingleDiff, OffsetNumber, Offset,
 OffsetRightShift, OffsetSignedSaturation, OffsetSaturation, OffsetSign;} ADC_ChannelConfTypeDef;
#define ADC_CHANNEL_TEMPSENSOR 19
#define ADC_CHANNEL_VREFINT 0
#define ADC_SINGLE_ENDED 0
#define ADC_DIFFERENTIAL_ENDED 1
#define ADC_REGULAR_RANK_1 1
#define ADC4_RANK_CHANNEL_NUMBER 2
#define ADC_SAMPLETIME_391CYCLES 391
#define ADC4_SAMPLINGTIME_COMMON_1 0
#define ADC_OFFSET_NONE 0
#define ADC_OFFSET_SIGN_NEGATIVE 0
#define ADC_CALIB_OFFSET 0
#define DISABLE 0
#define WRITE_REG(r,v) ((r)=(v))
#define SET_BIT(r,b) ((r)|=(b))
#define CLEAR_BIT(r,b) ((r)&=~(b))
/* ADC4 internal DAC channels as the real HAL encodes them: both are channel
 * 21; DAC1CH2 adds a flag bit, and ADC4_OR bit 0 picks the output. */
#define ADC_CHANNEL_DAC1CH1_ADC4 21U
#define ADC_CHANNEL_DAC1CH2_ADC4 (21U | 0x100U)
#define ADC_OR_CHN0SEL 1U
#define REV_ID_A 0x1000U
#define REV_ID_B 0x2000U
uint32_t HAL_GetREVID(void);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *, ADC_ChannelConfTypeDef *);
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *);
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *,uint32_t);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *,uint32_t,uint32_t);
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *);
#endif
'''
HARNESS = r'''
#include <assert.h>
#include <math.h>
#include "daq_adc1.h"
#include "daq_adc4.h"
void board_temperature_poll(void) {}
static ADC_Instance adc1,adc4;
ADC_HandleTypeDef hadc1={.Instance=&adc1},hadc4={.Instance=&adc4};
static unsigned selected, calls, fail_channel=99;
static uint32_t samples[18];
uint32_t HAL_GetREVID(void) {return REV_ID_B;}
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *a,ADC_ChannelConfTypeDef *c) {
 assert(c->SingleDiff==ADC_SINGLE_ENDED);
 selected=c->Channel;
 if(a==&hadc4) {
   a->Instance->CHSELR |= 1U<<c->Channel;
   /* Actual ADC4 selects the lowest enabled channel first. */
   selected=__builtin_ctz(a->Instance->CHSELR);
 }
 calls++;
 return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *a) {(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *a) {(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *a,uint32_t t) {
 (void)a;(void)t;return selected==fail_channel ? HAL_TIMEOUT : HAL_OK;
}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *a,uint32_t o,uint32_t d) {
 (void)a;(void)o;assert(d==ADC_SINGLE_ENDED);return HAL_OK;
}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *a) {(void)a;return samples[selected];}
int main(void) {
 for(unsigned i=0;i<18;i++)samples[i]=i*100;
 samples[12]=8192; samples[11]=9000; samples[16]=1000; samples[17]=5500;
 assert(daq_adc1_init()==TX_SUCCESS && daq_adc4_init()==TX_SUCCESS);
 daq_adc1_sample_t a;
 /* VREFINT reads 0: no VDDA, so the nominal 3.3 V reference applies. */
 assert(daq_adc1_sample(&a)==TX_SUCCESS && calls==9 && isnan(a.vdda_v) && a.vrefint_code==0);
 for(unsigned i=0;i<4;i++)assert(fabsf(a.sar_inputs_v[i]-(i+5)*100*3.3f/16383)<1e-6f);
 assert(fabsf(a.current_sense_v[0]-8192*3.3f/16383)<1e-6f);
 assert(fabsf(a.current_sense_v[1]-9000*3.3f/16383)<1e-6f);
 assert(fabsf(a.current_sense_a[0])<0.003f);
 assert(fabsf(a.input_voltage_v-5500*3.3f/16383*11)<1e-5f);
 assert(fabsf(a.input_current_a-1000*3.3f/16383/(0.00007828f*6200))<1e-5f);
 assert(a.power_monitor_code[0]==5500 && a.power_monitor_code[1]==1000);
 /* The launch-window supply read converts only VREFINT, VMON (17) and IMON (16). */
 calls=0;a.sar_inputs_v[0]=-1;samples[17]=4000;
 assert(daq_adc1_sample_supply(&a)==TX_SUCCESS && calls==3 && a.sar_inputs_v[0]==-1);
 assert(a.power_monitor_code[0]==4000 && fabsf(a.input_voltage_v-4000*3.3f/16383*11)<1e-5f);
 fail_channel=17;assert(daq_adc1_sample_supply(&a)==TX_NOT_DONE && isnan(a.input_voltage_v) && a.power_monitor_code[0]==-1);
 samples[17]=5500;
 fail_channel=6;
 assert(daq_adc1_sample(&a)==TX_NOT_DONE && isnan(a.sar_inputs_v[1]));
 assert(isfinite(a.sar_inputs_v[2]) && isfinite(a.input_voltage_v));
 fail_channel=99;
 daq_adc4_sample_t b;
 adc4.CHSELR=0x1e; /* CubeMX initially selects all four channels. */
 assert(daq_adc4_sample(&b)==TX_SUCCESS);
 for(unsigned i=0;i<4;i++)assert(fabsf(b.analog_inputs_v[i]-(i+1)*100*3.3f/4095)<1e-6f);
 fail_channel=2;
 assert(daq_adc4_sample(&b)==TX_NOT_DONE && isnan(b.analog_inputs_v[1]));
 assert(isfinite(b.analog_inputs_v[2]));
 assert(daq_adc1_sample(NULL)==TX_PTR_ERROR && daq_adc4_sample(NULL)==TX_PTR_ERROR);
 /* VREFINT_CAL = 1650 at 3.0 V. +3V3A lifted to 4.19 V (the 2026-11-16 fire:
  * VMAIN read 11.1 V against the gateway's 14.1 V): VREFINT reads 1181 and
  * VMON reads the code a true 14.1 V gives at 4.19 V. */
 fail_channel=99; samples[0]=1181;
 const uint32_t vmon=(uint32_t)(14.1f/11.0f/(3.0f*1650/1181)*16383+0.5f); samples[17]=vmon;
 assert(daq_adc1_sample_supply(&a)==TX_SUCCESS && a.vrefint_code==1181);
 assert(fabsf(a.vdda_v-3.0f*1650/1181)<1e-5f && fabsf(a.vdda_v-4.19f)<0.005f);
 assert(fabsf(a.input_voltage_v-14.1f)<0.01f);
 /* The uncorrected conversion is the old 11.1 V reading. */
 assert(fabsf(vmon*3.3f/16383*11-11.1f)<0.01f);
 assert(fabsf(daq_adc1_vref_v()-a.vdda_v)<1e-6f);
 /* ADC4 shares VREF+ and converts with the measured VDDA too. */
 assert(daq_adc4_sample(&b)==TX_SUCCESS && fabsf(b.analog_inputs_v[0]-100*a.vdda_v/4095)<1e-6f);
 /* Full sample: everything on ADC1 uses the same VDDA. */
 samples[0]=1500;
 assert(daq_adc1_sample(&a)==TX_SUCCESS && fabsf(a.vdda_v-3.3f)<1e-6f);
 assert(fabsf(a.sar_inputs_v[0]-500*3.3f/16383)<1e-6f);
 /* A failed or implausible VREFINT keeps the last valid VDDA as the reference. */
 samples[0]=16383;
 assert(daq_adc1_sample_supply(&a)==TX_SUCCESS && isnan(a.vdda_v) && a.vrefint_code==16383);
 assert(fabsf(daq_adc1_vref_v()-3.3f)<1e-6f);
}
'''


DAC_READBACK_HARNESS = r'''
#include <assert.h>
#include <math.h>
#include "daq_adc1.h"
#include "daq_adc4.h"
void board_temperature_poll(void) {}
static ADC_Instance adc1,adc4;
ADC_HandleTypeDef hadc1={.Instance=&adc1},hadc4={.Instance=&adc4};
static uint32_t revid=REV_ID_B, selected, vrefint_path;
/* DAC1 OUT1 (PA4) at 0.5 V and OUT2 (PA5) at 1.5 V, ADC4 codes at 3.3 V. */
#define CODE_OUT1 620U
#define CODE_OUT2 1861U
uint32_t HAL_GetREVID(void) {return revid;}
/* The vendored HAL's ADC4 OR handling (stm32u5xx_hal_adc.c): sets CHN0SEL
 * for DAC1CH2 only on rev B exactly and only with the VREFINT path off;
 * never clears it. Rev A keeps the outputs on channels 20/21. */
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *a,ADC_ChannelConfTypeDef *c) {
 if(a!=&hadc4){selected=c->Channel;return HAL_OK;}
 if(revid==REV_ID_A&&c->Channel==ADC_CHANNEL_DAC1CH1_ADC4)selected=20;
 else selected=c->Channel&0xFFU;
 a->Instance->CHSELR|=1U<<selected;
 if(revid==REV_ID_B&&c->Channel==ADC_CHANNEL_DAC1CH2_ADC4&&!vrefint_path)SET_BIT(a->Instance->OR,ADC_OR_CHN0SEL);
 return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *a) {(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *a) {(void)a;return HAL_OK;}
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *a,uint32_t t) {(void)a;(void)t;return HAL_OK;}
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *a,uint32_t o,uint32_t d) {(void)a;(void)o;(void)d;return HAL_OK;}
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *a) {
 if(a!=&hadc4)return 0U;
 if(revid==REV_ID_A)return selected==20?CODE_OUT1:selected==21?CODE_OUT2:100U*selected;
 if(selected==21)return (a->Instance->OR&ADC_OR_CHN0SEL)?CODE_OUT2:CODE_OUT1;
 return 100U*selected;
}
static float rb(uint32_t ch){float v=NAN;assert(daq_adc4_read_internal(ch,&v)==TX_SUCCESS);return v;}
static void both_outputs_distinct(void){
 adc4.OR=0;
 /* OUT2 first: the HAL's set bit used to stick and OUT1 then read OUT2. */
 for(int i=0;i<3;i++){
   assert(fabsf(rb(ADC_CHANNEL_DAC1CH2_ADC4)-1.5f)<0.01f);
   assert(fabsf(rb(ADC_CHANNEL_DAC1CH1_ADC4)-0.5f)<0.01f);
   assert((adc4.OR&ADC_OR_CHN0SEL)==0);
 }
 /* An external channel conversion leaves the selection alone. */
 daq_adc4_sample_t b; assert(daq_adc4_sample(&b)==TX_SUCCESS);
 assert(fabsf(rb(ADC_CHANNEL_DAC1CH2_ADC4)-1.5f)<0.01f && (adc4.OR&ADC_OR_CHN0SEL));
 assert(daq_adc4_sample(&b)==TX_SUCCESS && (adc4.OR&ADC_OR_CHN0SEL));
 assert(fabsf(rb(ADC_CHANNEL_DAC1CH1_ADC4)-0.5f)<0.01f);
}
int main(void) {
 assert(daq_adc4_init()==TX_SUCCESS);
 /* Rev B, with and without the ADC4 VREFINT path (the HAL skips OR then). */
 both_outputs_distinct();
 vrefint_path=1; both_outputs_distinct(); vrefint_path=0;
 /* Later revisions (rev X, 0x2001; rev C, 0x3000): the HAL never sets it. */
 revid=0x2001U; both_outputs_distinct();
 revid=0x3000U; both_outputs_distinct();
 /* Rev A: channels 20/21, and OR bit 0 is VCORE's; it is never touched. */
 revid=REV_ID_A;
 for(uint32_t keep=0;keep<2;keep++){
   adc4.OR=keep;
   assert(fabsf(rb(ADC_CHANNEL_DAC1CH1_ADC4)-0.5f)<0.01f && adc4.OR==keep);
   assert(fabsf(rb(ADC_CHANNEL_DAC1CH2_ADC4)-1.5f)<0.01f && adc4.OR==keep);
 }
 return 0;
}
'''


class AnalogInputTests(unittest.TestCase):
    def _build(self, p, harness):
        (p/'stm32u5xx_hal.h').write_text(HAL + '\n'.join(f'#define ADC_CHANNEL_{i} {i}' for i in range(18)))
        (p/'main.h').write_text('#include "stm32u5xx_hal.h"\n')
        (p/'stm32u5xx_ll_adc.h').write_text(
            '#include <stdint.h>\nstatic const uint16_t mock_vrefint_cal = 1650;\n'
            '#define VREFINT_CAL_ADDR (&mock_vrefint_cal)\n#define ADC12_COMMON 0\n'
            '#define LL_ADC_PATH_INTERNAL_VREFINT 1\n#define LL_ADC_SetCommonPathInternalChAdd(c, p) ((void)(c), (void)(p))\n')
        (p/'tx_api.h').write_text('typedef unsigned UINT;\n#define TX_SUCCESS 0\n#define TX_PTR_ERROR 1\n#define TX_NOT_DONE 2\n')
        (p/'test.c').write_text(harness)
        run = subprocess.run(['cc','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-I',str(p),'-I',str(ROOT/'Core/Inc'),str(ROOT/'Core/Src/daq_adc1.c'),str(ROOT/'Core/Src/daq_adc4.c'),str(p/'test.c'),'-o',str(p/'test')],capture_output=True,text=True)
        self.assertEqual(run.returncode,0,run.stderr)
        subprocess.run([str(p/'test')],check=True)

    def test_dac_readback_selects_each_output(self):
        """ADC4 channel 21 carries both DAC1 outputs; OR.CHN0SEL must follow
        the requested one on every revision after A (bench 2026-12-01: both
        readbacks showed the same output)."""
        with tempfile.TemporaryDirectory() as tmp:
            self._build(pathlib.Path(tmp), DAC_READBACK_HARNESS)

    def test_channel_selection_scaling_and_partial_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = pathlib.Path(tmp)
            (p/'stm32u5xx_hal.h').write_text(HAL + '\n'.join(f'#define ADC_CHANNEL_{i} {i}' for i in range(18)))
            (p/'main.h').write_text('#include "stm32u5xx_hal.h"\n')
            (p/'stm32u5xx_ll_adc.h').write_text(
                '#include <stdint.h>\nstatic const uint16_t mock_vrefint_cal = 1650;\n'
                '#define VREFINT_CAL_ADDR (&mock_vrefint_cal)\n#define ADC12_COMMON 0\n'
                '#define LL_ADC_PATH_INTERNAL_VREFINT 1\n#define LL_ADC_SetCommonPathInternalChAdd(c, p) ((void)(c), (void)(p))\n')
            (p/'tx_api.h').write_text('typedef unsigned UINT;\n#define TX_SUCCESS 0\n#define TX_PTR_ERROR 1\n#define TX_NOT_DONE 2\n')
            (p/'test.c').write_text(HARNESS)
            run = subprocess.run(['cc','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-I',str(p),'-I',str(ROOT/'Core/Inc'),str(ROOT/'Core/Src/daq_adc1.c'),str(ROOT/'Core/Src/daq_adc4.c'),str(p/'test.c'),'-o',str(p/'test')],capture_output=True,text=True)
            self.assertEqual(run.returncode,0,run.stderr)
            subprocess.run([str(p/'test')],check=True)

    def test_schema_appends_fixed_channel_contracts(self):
        schema=json.loads((ROOT/'config/sedsnet.json').read_text())
        names=['DAQ_SAR_VOLTAGES','DAQ_SDADC_VOLTAGES','DAQ_CURRENT_SENSE','DAQ_POWER_MONITOR']
        for i,(name,count) in enumerate(zip(names,[8,6,4,4]),43):
            t=schema['types'][i]
            self.assertEqual(t['name'],name)
            self.assertEqual(t['element'],dict(kind='Static',data_type='Float32',count=count))
            self.assertEqual(t['reliable'], 'Off')
            self.assertEqual(t['endpoints'],['ActuatorGroundStation'])

    def test_publication_preserves_units_and_expires_missing_auxiliary_inputs(self):
        source = (ROOT/'Core/Src/daq_thread.c').read_text()
        publish = source[source.index('\nvolatile uint32_t g_daq_analog_publish_ok_count;') + 1:
                         source.index('/* One acquisition cycle\'s live values.')]
        harness = r'''
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "daq_rates.h"
#include "daq_network_schedule.h"
#include "mcp3564r_board_config.h"
typedef unsigned SedsDataType;
typedef int SedsResult;
#define SEDS_OK 0
#define SEDS_IO (-14)
#define TX_TIMER_TICKS_PER_SECOND 1000U
#define SEDS_DT_DAQ_SAR_VOLTAGES 143
#define SEDS_DT_DAQ_SDADC_VOLTAGES 144
#define SEDS_DT_DAQ_CURRENT_SENSE 145
#define SEDS_DT_DAQ_POWER_MONITOR 146
typedef struct {
 uint64_t monotonic_ms;
 float analog_inputs_v[8], current_sense_v[2], current_sense_a[2], power_monitor_v[2];
 float input_voltage_v, input_current_a;
 unsigned analog_sample_fresh;
} daq_snapshot_t;
typedef struct
{
  int64_t code_sum[10];
  float sum[10];
  float voltage_sum[10];
  uint16_t count[10];
} daq_loadcell_window_t;
static float packets[4][8];
static unsigned counts[4], calls;
static int log_telemetry_asynchronous(SedsDataType type,const float *data,size_t count,size_t size) {
 assert(type>=143 && type<=146 && size==sizeof(float));
 counts[type-143]=count;memcpy(packets[type-143],data,count*size);calls++;return 0;
}
static void daq_network_offer(unsigned stream,uint32_t type,const float *data,size_t count,uint64_t time){
 (void)stream;(void)time;(void)log_telemetry_asynchronous(type,data,count,sizeof(float));
}
/* Latest median-filtered auxiliary values, written by acquisition. */
static float g_daq_aux_value[8];
static uint32_t g_daq_aux_ms[8];
static uint8_t g_daq_aux_valid;
static uint32_t primask;
static uint32_t __get_PRIMASK(void){return primask;}
static void __disable_irq(void){primask=1;}
static void __set_PRIMASK(uint32_t v){primask=v;}
/* The auxiliary samples are aged on the HAL tick (the real daq_acq_clock.h helper). */
#include "daq_acq_clock.h"
static uint32_t hal_ms;
static uint32_t HAL_GetTick(void){return hal_ms;}
''' + publish + r'''
int main(void) {
 daq_snapshot_t snapshot={.monotonic_ms=100,.analog_sample_fresh=1,
   .current_sense_v={1,2},.current_sense_a={3,4},.power_monitor_v={5,6},
   .input_voltage_v=12,.input_current_a=0.4f};
 for(unsigned i=0;i<8;i++)snapshot.analog_inputs_v[i]=i*0.1f;
 daq_loadcell_window_t window={0};
 /* CH6 (chamber) connector volts from its 20 ms bin; CH2 never sampled. */
 g_daq_aux_value[6]=6.6f;g_daq_aux_ms[6]=100;g_daq_aux_valid=1U<<6;hal_ms=100;
 daq_publish_analog(&snapshot,&window);
 assert(calls==4 && counts[0]==8 && counts[1]==6 && counts[2]==4 && counts[3]==4);
 assert(isnan(packets[1][0]) && fabsf(packets[1][4]-6.6f)<1e-6f);
 assert(packets[0][7]==0.7f && packets[2][2]==3 && packets[3][2]==12);
 snapshot.monotonic_ms=150;snapshot.analog_sample_fresh=0;
 window=(daq_loadcell_window_t){0};daq_publish_analog(&snapshot,&window);assert(calls==4);
 snapshot.monotonic_ms=200;hal_ms=200;daq_publish_analog(&snapshot,&window);
 assert(calls==5 && isfinite(packets[1][4]));
 /* the telemetry clock trails the HAL tick (or leads it): the age follows the HAL tick alone */
 g_daq_aux_ms[6]=310;snapshot.monotonic_ms=400;hal_ms=350;daq_publish_analog(&snapshot,&window);
 assert(calls==6 && fabsf(packets[1][4]-6.6f)<1e-6f);
 g_daq_aux_ms[6]=100;snapshot.monotonic_ms=600;hal_ms=401;daq_publish_analog(&snapshot,&window);
 assert(calls==7 && isnan(packets[1][4])); /* older than DAQ_AUX_STALE_MS on the HAL tick */
 assert(!primask);
 assert(g_daq_analog_publish_fail_count==0 && g_daq_analog_publish_ok_count==0); /* offers are not completed sends */
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            binary=pathlib.Path(tmp)/'publish-test'
            result=subprocess.run(['cc','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(binary)],input=harness,text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stderr)
            subprocess.run([str(binary)],check=True)

    def test_snapshot_logging_hands_off_once_without_retaining_network_work(self):
        source = (ROOT/'Core/Src/daq_thread.c').read_text()
        code = source[source.index('volatile uint32_t g_daq_sd_snapshot_row_drop_count;'):
                      source.index('extern volatile uint32_t g_daq_analog_publish_ok_count;')]
        harness = r'''
#include <assert.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#define DISABLE_SD_CARD 0
#define SD_OPTIONAL_SNAPSHOT_ROWS 21U
#define SD_CARD_STATUS_OK 0
''' + SNAPSHOT_TYPE + r'''
typedef uint32_t sd_capture_t;
typedef struct
{
  float kg1000_slope;
  float kg1000_intercept;
  float iadc_slope;
  float iadc_intercept;
  /* KG50: ascending polynomial coefficients, input shift, tare offset. */
  float kg50[7];
  /* [KG1000 reference C, raw/C, KG50 reference C, raw/C]. */
  float thermal[4];
  float filter_tau_ms[2]; /* KG1000, KG50; 0 disables smoothing. */
} daq_calibration_t;
typedef struct
{
  int64_t code_sum[10];
  float sum[10];
  float voltage_sum[10];
  uint16_t count[10];
} daq_loadcell_window_t;
static unsigned calls, refuse;
static void sd_card_capture_fault(sd_capture_t c){assert(c==0);}
static int sd_card_enqueue_optional_snapshot_captured(const float *values,uint64_t ms,const daq_calibration_t *cal,sd_capture_t capture) {
 assert(capture==0);
 assert(ms==123 && cal->kg1000_slope==42 && values[8]==8 && values[20]==3);
 calls++;return refuse?2:0;
}
''' + code + r'''
int main(void) {
 daq_snapshot_t s={.monotonic_ms=123,.analog_sample_fresh=1};s.analog_inputs_v[7]=8;
 daq_calibration_t c={.kg1000_slope=42};daq_loadcell_window_t w={0};w.count[1]=2;w.voltage_sum[1]=6;
 daq_store_snapshot_csv(&s,&c,&w,0);assert(calls==1 && !g_daq_sd_snapshot_row_drop_count);
 s.analog_sample_fresh=0;daq_store_snapshot_csv(&s,&c,&w,0);assert(calls==1);
 s.analog_sample_fresh=1;refuse=1;daq_store_snapshot_csv(&s,&c,&w,0);
 assert(calls==2 && g_daq_sd_snapshot_row_drop_count==21);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            binary=pathlib.Path(tmp)/'snapshot-test'
            compiled=subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(binary)],input=harness,text=True,capture_output=True)
            self.assertEqual(compiled.returncode,0,compiled.stderr)
            subprocess.run([str(binary)],check=True)

    def test_worker_queue_copies_capture_and_counts_backpressure(self):
        source=(ROOT/'Core/Src/daq_thread.c').read_text()
        code=source[source.index('/* Bound slow telemetry work'):source.index('static void daq_analog_thread_entry(')]
        harness=r'''
#include <assert.h>
#include <stdint.h>
#include <string.h>
''' + SNAPSHOT_TYPE + r'''
typedef uint32_t sd_capture_t;
typedef struct
{
  float kg1000_slope;
  float kg1000_intercept;
  float iadc_slope;
  float iadc_intercept;
  /* KG50: ascending polynomial coefficients, input shift, tare offset. */
  float kg50[7];
  /* [KG1000 reference C, raw/C, KG50 reference C, raw/C]. */
  float thermal[4];
  float filter_tau_ms[2]; /* KG1000, KG50; 0 disables smoothing. */
} daq_calibration_t;
typedef struct
{
  int64_t code_sum[10];
  float sum[10];
  float voltage_sum[10];
  uint16_t count[10];
} daq_loadcell_window_t;
typedef uintptr_t ULONG;
typedef void VOID;
typedef int TX_THREAD;
typedef int TX_QUEUE;
typedef int TX_BLOCK_POOL;
#define TX_SUCCESS 0
#define TX_NO_WAIT 0
static void sd_card_capture_retain(sd_capture_t c){assert(c==0);}
static void sd_card_capture_release(sd_capture_t c){assert(c==0);}
static void sd_card_capture_fault(sd_capture_t c){assert(c==0);}
static int tx_block_allocate(TX_BLOCK_POOL *,VOID **,unsigned);
static int tx_queue_send(TX_QUEUE *,VOID *,unsigned);
static int tx_block_release(VOID *);
'''+code+r'''
static daq_analog_work_t captured;
static int allocation_failure,queue_failure,released,sent;
static int tx_block_allocate(TX_BLOCK_POOL *pool,VOID **ptr,unsigned wait) {
 (void)pool;assert(wait==TX_NO_WAIT);*ptr=&captured;return allocation_failure;
}
static int tx_queue_send(TX_QUEUE *q,VOID *msg,unsigned wait) {
 (void)q;assert(wait==TX_NO_WAIT && *(ULONG *)msg==(uintptr_t)&captured);sent++;return queue_failure;
}
static int tx_block_release(VOID *ptr){assert(ptr==&captured);released++;return 0;}
int main(void) {
 (void)g_analog_thread;(void)g_analog_stack;(void)g_analog_queue_storage;(void)g_analog_pool_storage;
 daq_snapshot_t s={.monotonic_ms=50};daq_calibration_t c={.kg1000_slope=42};daq_loadcell_window_t w={0};
 w.count[6]=1;w.voltage_sum[6]=0.2f;daq_enqueue_analog(&s,&c,&w,0);assert(sent==0);
 s.monotonic_ms=100;s.analog_sample_fresh=1;daq_enqueue_analog(&s,&c,&w,0);
 assert(sent==1 && captured.snapshot.monotonic_ms==100 && captured.calibration.kg1000_slope==42);
 assert(captured.window.count[6]==2 && captured.window.voltage_sum[6]==0.4f);
 s.monotonic_ms=200;c.kg1000_slope=99;assert(captured.snapshot.monotonic_ms==100 && captured.calibration.kg1000_slope==42);
 queue_failure=1;daq_enqueue_analog(&s,&c,&w,0);assert(released==1 && g_daq_analog_work_drop_count==1);
 allocation_failure=1;daq_enqueue_analog(&s,&c,&w,0);assert(sent==2 && g_daq_analog_work_drop_count==2);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            p=pathlib.Path(tmp);(p/'tx_api.h').write_text('typedef unsigned UINT;');(p/'stm32u5xx_hal.h').write_text(HAL)
            binary=p/'queue-test'
            result=subprocess.run(['cc','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-I',str(p),'-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(binary)],input=harness,text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stderr)
            subprocess.run([str(binary)],check=True)

    def test_sd_is_below_acquisition_and_live_workers_with_bounded_slice(self):
        daq=(ROOT/'Core/Src/daq_thread.c').read_text().split('UINT create_daq_thread(void)',1)[1]
        sd=(ROOT/'Core/Src/sd_writer_thread.c').read_text().split('UINT create_sd_writer_thread(void)',1)[1]
        harness=r'''
#include <assert.h>
#include <stddef.h>
#include "daq_rates.h"
typedef unsigned UINT;
typedef unsigned long ULONG;
typedef int TX_THREAD;
#define TX_SUCCESS 0U
#define TX_1_ULONG 1U
#define TX_AUTO_START 1U
#define TX_NO_TIME_SLICE 0U
#define TX_TIMER_TICKS_PER_SECOND 1000U
static TX_THREAD g_analog_thread,daq_thread,sd_writer_thread,g_network_thread;
static ULONG g_network_stack[2048];
static void daq_network_thread_entry(ULONG x){(void)x;}
static int g_analog_pool,g_analog_queue;
static ULONG g_analog_pool_storage[64],g_analog_queue_storage[3],g_analog_stack[1024],g_daq_thread_stack[1024],g_sd_writer_thread_stack[1024];
typedef struct {unsigned x;} daq_analog_work_t;
#define DAQ_THREAD_STACK_SIZE sizeof(g_daq_thread_stack)
static void daq_analog_thread_entry(ULONG x){(void)x;}
static void daq_thread_entry(ULONG x){(void)x;}
static void sd_writer_thread_entry(ULONG x){(void)x;}
static UINT priorities[4],thresholds[4];static ULONG slices[4];
static UINT tx_block_pool_create(int *p,char *n,unsigned block,void *buf,unsigned size){(void)p;(void)n;(void)block;(void)buf;(void)size;return 0;}
static UINT tx_queue_create(int *p,char *n,unsigned words,void *buf,unsigned size){(void)p;(void)n;(void)words;(void)buf;(void)size;return 0;}
static UINT tx_thread_create(TX_THREAD *p,char *n,void (*entry)(ULONG),ULONG arg,void *stack,ULONG size,UINT priority,UINT threshold,ULONG slice,UINT start){
 (void)n;(void)entry;(void)arg;(void)stack;(void)size;(void)start;
 unsigned i=p==&g_analog_thread?0:p==&daq_thread?1:p==&g_network_thread?3:2;
 priorities[i]=priority;thresholds[i]=threshold;slices[i]=slice;return 0;
}
UINT create_daq_thread(void)
'''+daq+'\nUINT create_sd_writer_thread(void)\n'+sd+r'''
int main(void){
 assert(create_daq_thread()==TX_SUCCESS && create_sd_writer_thread()==TX_SUCCESS);
 /* Acquisition must preempt backlogged I/O; SD cannot starve analog/network
  * peers. ThreadX uses smaller numbers for higher priorities. */
 assert(priorities[1]<priorities[0]);
 assert(priorities[0]<priorities[2] && priorities[0]==priorities[3]);
 for(unsigned i=0;i<4;i++){
  assert(thresholds[i]==priorities[i]);
  assert(slices[i]>0 && slices[i]<=TX_TIMER_TICKS_PER_SECOND/1000U);
 }
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            binary=pathlib.Path(tmp)/'scheduling-test'
            result=subprocess.run(['cc','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(binary)],input=harness,text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stderr)
            subprocess.run([str(binary)],check=True)
