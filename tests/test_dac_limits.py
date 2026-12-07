"""DAC output limit (0.10-2.00 V at the P10 connector, and at the pin too
with the default output gain 1; 0.05-1.00 V at the pin in a gain-2 build
for a x2 U19 rework): volts<->code conversion, request
refusal, the measured-VDDA write guard, and the ST-Link bench ownership rules
(network priority, lease, no takeover), on the pure logic and on the
production glue with register mocks."""
import pathlib
import subprocess
import tempfile
import unittest

from test_dac_validation import CC, CONTROL, GLUE, ROOT, STUBS, run_c

SOURCES = [ROOT / 'Core/Src/daq_dac_control.c', ROOT / 'Core/Src/daq_dac_wave.c']


class ConversionAndRangeTests(unittest.TestCase):
    def test_limits_codes_and_conversion(self):
        run_c(self, CONTROL + r'''
int main(void){
  /* The connector limit, the default gain 1 (unreworked hardware), and the
   * pin and code windows derived from them on the real 12-bit / 3.3 V scale. */
  assert(DAQ_DAC_OUTPUT_GAIN==1&&DAQ_DAC_CONNECTOR_MIN_V==0.10&&DAQ_DAC_CONNECTOR_MAX_V==2.00);
  assert(DAQ_DAC_MIN_V==0.10&&DAQ_DAC_MAX_V==2.00&&DAQ_DAC_CODE_LO==125&&DAQ_DAC_CODE_HI==2481);
  assert(daq_dac_wave_code_to_volts(DAQ_DAC_CODE_LO)>=DAQ_DAC_MIN_V&&daq_dac_wave_code_to_volts(DAQ_DAC_CODE_LO-1)<DAQ_DAC_MIN_V);
  assert(daq_dac_wave_code_to_volts(DAQ_DAC_CODE_HI)<=DAQ_DAC_MAX_V&&daq_dac_wave_code_to_volts(DAQ_DAC_CODE_HI+1)>DAQ_DAC_MAX_V);
  /* Saturation: nothing converts outside the window, NaN/inf/negative included. */
  const double probe[]={-1e9,-1,0,0.0499,0.05,0.0508,0.1,0.5,0.9993,1.0,1.0001,1.65,2.0,2.5,3.3,1e9,NAN,INFINITY,-INFINITY};
  for(unsigned i=0;i<sizeof probe/sizeof probe[0];i++){uint16_t c=daq_dac_wave_volts_to_code(probe[i]);
    assert(c>=DAQ_DAC_CODE_LO&&c<=DAQ_DAC_CODE_HI);}
  assert(daq_dac_wave_volts_to_code(0.10)==DAQ_DAC_CODE_LO&&daq_dac_wave_volts_to_code(2.0)==DAQ_DAC_CODE_HI);
  assert(daq_dac_wave_volts_to_code(0.05)==DAQ_DAC_CODE_LO);
  assert(daq_dac_wave_volts_to_code(0.5)==620&&fabs(daq_dac_wave_code_to_volts(620)-0.5)<0.001);
  assert(daq_dac_wave_volts_to_code(1.0)==1241);
  /* Round trip inside the window is within half a code. */
  for(double vv=0.11;vv<1.99;vv+=0.0142){uint16_t c=daq_dac_wave_volts_to_code(vv);
    assert(fabs(daq_dac_wave_code_to_volts(c)-vv)<=0.5*3.3/4095+1e-12);}
  /* Connector <-> pin conversion is the identity at gain 1. */
  assert(daq_dac_connector_to_pin(2.0f)==2.0f&&daq_dac_connector_to_pin(0.1f)==0.1f&&daq_dac_pin_to_connector(0.5f)==0.5f);
  puts("ok");return 0;}''', [ROOT / 'Core/Inc'], SOURCES)

    def test_gain_is_a_build_option(self):
        # Gain 2 (only for a board with the x2 U19 rework): the pin window
        # becomes half the connector window and the codes 63..1240.
        # Every unit gets the define, as the CMake option does.
        run_c(self, CONTROL + r'''
int main(void){
  assert(DAQ_DAC_MIN_V==0.05&&DAQ_DAC_MAX_V==1.00&&DAQ_DAC_CODE_LO==63&&DAQ_DAC_CODE_HI==1240);
  daq_dac_command_t k=cmd(0,1,DAQ_DAC_WAVE_DC,0,1.0f,0); assert(daq_dac_check_range(&k)==0);
  k.offset_v=1.0001f; assert(daq_dac_check_range(&k)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  k.offset_v=0.05f; assert(daq_dac_check_range(&k)==0);
  /* Connector <-> pin conversion is exact at gain 2. */
  assert(daq_dac_connector_to_pin(2.0f)==1.0f&&daq_dac_connector_to_pin(0.1f)*2.0f==0.1f&&daq_dac_pin_to_connector(0.5f)==1.0f);
  puts("ok");return 0;}''', [ROOT / 'Core/Inc'], SOURCES, defines=['DAQ_DAC_OUTPUT_GAIN=2'])
        # The build option defaults to 1 (the unreworked hardware), warns
        # otherwise, and gain 2 for a reworked board is documented.
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        self.assertIn('set(DAQ_DAC_OUTPUT_GAIN 1 CACHE STRING', cmake)
        self.assertIn('target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DAQ_DAC_OUTPUT_GAIN=${DAQ_DAC_OUTPUT_GAIN})', cmake)
        self.assertIn('if(NOT DAQ_DAC_OUTPUT_GAIN EQUAL 1)', cmake)
        self.assertIn('#define DAQ_DAC_OUTPUT_GAIN 1\n', (ROOT / 'Core/Inc/daq_dac_wave.h').read_text())
        self.assertIn('If a board is ever reworked to a x2 U19, build it with gain 2', (ROOT / 'README.md').read_text())
        # Gains outside 1..4 do not compile.
        for bad in ('0', '5'):
            with tempfile.TemporaryDirectory() as d:
                main = pathlib.Path(d) / 'g.c'
                main.write_text(f'#define DAQ_DAC_OUTPUT_GAIN {bad}\n#include "daq_dac_wave.h"\nint main(void){{return 0;}}\n')
                built = subprocess.run(CC + [f'-I{ROOT / "Core/Inc"}', str(main), '-o', str(pathlib.Path(d) / 'g')],
                                       text=True, capture_output=True)
                self.assertNotEqual(built.returncode, 0)
                self.assertIn('DAQ_DAC_OUTPUT_GAIN must be', built.stderr)

    def test_requests_outside_the_limit_are_refused(self):
        run_c(self, CONTROL + r'''
/* a and o in CONNECTOR volts; the command carries pin volts (/ gain, exact). */
static daq_dac_result_t r(uint8_t w,float a,float o){daq_dac_command_t k=cmd(0,1,w,a/DAQ_DAC_OUTPUT_GAIN,o/DAQ_DAC_OUTPUT_GAIN,1.0f);return daq_dac_check_range(&k);}
int main(void){
  /* DC: offset only; connector boundaries 0.10 and 2.00 accepted exactly. */
  assert(r(DAQ_DAC_WAVE_DC,0,0.10f)==0&&r(DAQ_DAC_WAVE_DC,0,2.00f)==0&&r(DAQ_DAC_WAVE_DC,99,1.0f)==0);
  assert(r(DAQ_DAC_WAVE_DC,0,0.0999f)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(DAQ_DAC_WAVE_DC,0,2.0001f)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  assert(r(DAQ_DAC_WAVE_DC,0,0)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(DAQ_DAC_WAVE_DC,0,-1)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(DAQ_DAC_WAVE_DC,0,3.3f)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  assert(r(DAQ_DAC_WAVE_DC,0,NAN)==DAQ_DAC_RESULT_BAD_REQUEST&&r(DAQ_DAC_WAVE_DC,0,INFINITY)==DAQ_DAC_RESULT_BAD_REQUEST);
  /* Every other wave: offset -/+ amplitude, amplitude >= 0. */
  for(uint8_t w=1;w<DAQ_DAC_WAVE_COUNT;w++){
    assert(r(w,0.95f,1.05f)==0&&r(w,0.0f,1.0f)==0&&r(w,0.9f,1.0f)==0&&r(w,0.5f,1.5f)==0);
    assert(r(w,0.1f,1.9f)==0&&r(w,0.95f,1.06f)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(w,0.95f,1.04f)==DAQ_DAC_RESULT_OUT_OF_RANGE);
    assert(r(w,-0.1f,1.0f)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(w,0.5f,1.6f)==DAQ_DAC_RESULT_OUT_OF_RANGE);
    assert(r(w,1.0f,1.6f)==DAQ_DAC_RESULT_OUT_OF_RANGE&&r(w,NAN,1.0f)==DAQ_DAC_RESULT_BAD_REQUEST);}
  /* float sums that land a hair past a limit are within the 1e-6 V tolerance. */
  assert(r(DAQ_DAC_WAVE_SINE,0.1f,1.9f)==0&&r(DAQ_DAC_WAVE_SINE,0.45f,0.55f)==0);
  /* Raw pin-volt commands: at gain 1 the pin window is the connector window. */
  daq_dac_command_t pin=cmd(0,1,DAQ_DAC_WAVE_DC,0,2.0f,0); assert(daq_dac_check_range(&pin)==0);
  pin.offset_v=0.10f; assert(daq_dac_check_range(&pin)==0);
  pin.offset_v=2.0001f; assert(daq_dac_check_range(&pin)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  pin.offset_v=0.0999f; assert(daq_dac_check_range(&pin)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  pin.offset_v=0.05f; assert(daq_dac_check_range(&pin)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  pin.offset_v=4.0f; assert(daq_dac_check_range(&pin)==DAQ_DAC_RESULT_OUT_OF_RANGE);
  /* The state machine refuses with result 7 and leaves a running output alone. */
  daq_dac_ctrl_t s; uint8_t a[2]; daq_dac_ctrl_init(&s);
  daq_dac_command_t k=cmd(0,1,DAQ_DAC_WAVE_SINE,0.25f,0.5f,10.0f);
  assert(daq_dac_ctrl_command(&s,&k,NULL,true,1,0,a)==0&&a[0]==DAQ_DAC_ACTION_START);
  daq_dac_config_t before=s.ch[0].config;
  k.amplitude_v=0.75f; k.sequence=8;
  assert(daq_dac_ctrl_command(&s,&k,NULL,true,1,10,a)==DAQ_DAC_RESULT_OUT_OF_RANGE&&a[0]==DAQ_DAC_ACTION_NONE&&a[1]==DAQ_DAC_ACTION_NONE);
  assert(s.ch[0].active&&s.ch[0].last_result==DAQ_DAC_RESULT_OUT_OF_RANGE&&s.ch[0].sequence==8);
  assert(!memcmp(&before,&s.ch[0].config,sizeof before));
  /* Refused even outside Startup/Idle checks: range comes first, nothing turns off. */
  k=cmd(1,1,DAQ_DAC_WAVE_DC,0,2.5f,0); assert(daq_dac_ctrl_command(&s,&k,NULL,true,1,0,a)==DAQ_DAC_RESULT_OUT_OF_RANGE&&!s.ch[1].active);
  /* Every accepted request plays only in-window codes. */
  uint16_t t[DAQ_DAC_ARB_LEN_MAX]; daq_dac_plan_t p; daq_dac_config_t c;
  for(uint8_t w=0;w<DAQ_DAC_WAVE_ARBITRARY;w++){daq_dac_command_t q=cmd(0,1,w,0.95f,1.05f,50.0f);q.frequency_stop_hz=500;q.sweep_ms=1000;
    assert(daq_dac_check_range(&q)==0);daq_dac_clamp(&q,&c);assert(!daq_dac_plan(&c,160000000U,&p,t,NULL));
    for(unsigned i=0;i<p.samples;i++)assert(t[i]>=DAQ_DAC_CODE_LO&&t[i]<=DAQ_DAC_CODE_HI);}
  puts("ok");return 0;}''', [ROOT / 'Core/Inc'], SOURCES)

    def test_write_guard_uses_the_measured_reference(self):
        run_c(self, CONTROL + r'''
int main(void){
  uint16_t lo,hi;
  /* Nominal 3.3 V (and any implausible reading) gives the spec window. */
  assert(!daq_dac_guard_window(3.3f,&lo,&hi)&&lo==DAQ_DAC_CODE_LO&&hi==DAQ_DAC_CODE_HI);
  const float bad[]={NAN,INFINITY,0.0f,1.0f,5.5f,-3.3f};
  for(unsigned i=0;i<6;i++){assert(!daq_dac_guard_window(bad[i],&lo,&hi)&&lo==DAQ_DAC_CODE_LO&&hi==DAQ_DAC_CODE_HI);}
  /* A lifted +3V3A lowers the top code so the pin (= the connector at
   * gain 1) still stays <= 2.00 V. */
  assert(!daq_dac_guard_window(3.45f,&lo,&hi)&&hi==2373&&hi*3.45/4095<=2.0&&(hi+1)*3.45/4095>2.0&&lo==DAQ_DAC_CODE_LO);
  /* A sagging rail raises the bottom code so the pin stays >= 0.10 V. */
  assert(!daq_dac_guard_window(3.0f,&lo,&hi)&&lo==137&&lo*3.0/4095>=0.1&&(lo-1)*3.0/4095<0.1&&hi==DAQ_DAC_CODE_HI);
  uint16_t codes[6]={0,124,125,1500,2481,4095};
  assert(daq_dac_guard_codes(codes,6,130,2400)==5);
  assert(codes[0]==130&&codes[1]==130&&codes[2]==130&&codes[3]==1500&&codes[4]==2400&&codes[5]==2400);
  assert(daq_dac_guard_codes(codes,6,130,2400)==0&&daq_dac_guard_codes(NULL,6,0,1)==0);
  puts("ok");return 0;}''', [ROOT / 'Core/Inc'], SOURCES)


class BenchOwnershipTests(unittest.TestCase):
    def test_network_priority_and_bench_rules(self):
        run_c(self, CONTROL + r'''
static daq_dac_ctrl_t s; static uint8_t a[2];
static daq_dac_command_t dc(uint8_t ch,uint8_t en,float v,uint32_t seq){
  daq_dac_command_t k={.channel=ch,.enable=en,.waveform=DAQ_DAC_WAVE_DC,.offset_v=v,.lease_ms=2000,.sequence=seq};return k;}
int main(void){
  daq_dac_ctrl_init(&s);
  /* Gate: network up refuses; no state (bench) allowed; cached state must be Startup/Idle. */
  assert(daq_dac_bench_gate(true,false,0)==DAQ_DAC_RESULT_REFUSED_NETWORK);
  assert(daq_dac_bench_gate(false,false,0)==0&&daq_dac_bench_gate(false,true,DAQ_DAC_STATE_UNKNOWN)==0);
  assert(daq_dac_bench_gate(false,true,1)==0&&daq_dac_bench_gate(false,true,7)==DAQ_DAC_RESULT_REFUSED_STATE);
  /* Network up: refused without touching what the station sees. */
  s.network_up=1; s.ch[0].sequence=55; s.ch[0].last_result=0;
  daq_dac_command_t k=dc(0,1,0.5f,1000);
  assert(daq_dac_ctrl_bench(&s,&k,false,0,0,a)==DAQ_DAC_RESULT_REFUSED_NETWORK&&!s.ch[0].active&&s.ch[0].sequence==55&&s.ch[0].last_result==0);
  /* Network down: DC accepted, owned by the bench. Out of range refused. */
  s.network_up=0;
  assert(daq_dac_ctrl_bench(&s,&k,false,0,0,a)==0&&a[0]==DAQ_DAC_ACTION_START&&s.ch[0].owner==DAQ_DAC_OWNER_BENCH);
  daq_dac_command_t big=dc(0,1,2.005f,1001); assert(daq_dac_ctrl_bench(&s,&big,false,0,10,a)==DAQ_DAC_RESULT_OUT_OF_RANGE&&a[0]==0&&s.ch[0].active&&s.ch[0].config.offset_v==0.5f);
  /* Built-in waves: accepted with the same whole-waveform range check; an
   * arbitrary table (station upload only) is refused. */
  daq_dac_command_t wave=dc(1,1,0.5f,1002); wave.waveform=DAQ_DAC_WAVE_SINE; wave.amplitude_v=0.46f; wave.frequency_hz=10.0f;
  assert(daq_dac_ctrl_bench(&s,&wave,false,0,10,a)==DAQ_DAC_RESULT_OUT_OF_RANGE&&!s.ch[1].active);
  wave.waveform=DAQ_DAC_WAVE_ARBITRARY; wave.amplitude_v=0.1f; wave.table_len=16;
  assert(daq_dac_ctrl_bench(&s,&wave,false,0,10,a)==DAQ_DAC_RESULT_BAD_REQUEST&&!s.ch[1].active);
  wave.waveform=DAQ_DAC_WAVE_SINE; wave.table_len=0;
  assert(daq_dac_ctrl_bench(&s,&wave,false,0,10,a)==0&&a[1]==DAQ_DAC_ACTION_START&&s.ch[1].active&&
         s.ch[1].owner==DAQ_DAC_OWNER_BENCH&&s.ch[1].config.waveform==DAQ_DAC_WAVE_SINE);
  /* The identical wave refreshes the lease without a restart; off stops it. */
  wave.sequence=1012; assert(daq_dac_ctrl_bench(&s,&wave,false,0,20,a)==0&&a[1]==0&&s.ch[1].active);
  daq_dac_command_t wave_off=dc(1,0,0,1013); assert(daq_dac_ctrl_bench(&s,&wave_off,false,0,30,a)==0&&!s.ch[1].active);
  /* Identical request = lease refresh, no restart; lease expiry stops it. */
  k.sequence=1003; assert(daq_dac_ctrl_bench(&s,&k,false,0,1000,a)==0&&a[0]==0);
  daq_dac_ctrl_tick(&s,false,0,2999,a); assert(s.ch[0].active);
  daq_dac_ctrl_tick(&s,false,0,3000,a); assert(!s.ch[0].active&&s.ch[0].off_reason==DAQ_DAC_OFF_LEASE&&a[0]==DAQ_DAC_ACTION_STOP);
  /* The network coming up stops bench outputs with reason NETWORK. */
  k.sequence=1004; assert(daq_dac_ctrl_bench(&s,&k,false,0,4000,a)==0&&s.ch[0].active);
  s.network_up=1; daq_dac_ctrl_tick(&s,false,0,4050,a);
  assert(!s.ch[0].active&&s.ch[0].off_reason==DAQ_DAC_OFF_NETWORK&&a[0]==DAQ_DAC_ACTION_STOP);
  /* A cached flight state outside Startup/Idle stops a bench output too. */
  s.network_up=0; k.sequence=1005; assert(daq_dac_ctrl_bench(&s,&k,true,1,5000,a)==0);
  daq_dac_ctrl_tick(&s,true,7,5050,a); assert(!s.ch[0].active&&s.ch[0].off_reason==DAQ_DAC_OFF_FLIGHT_STATE);
  /* A station command replaces a bench output (network priority)... */
  k.sequence=1006; assert(daq_dac_ctrl_bench(&s,&k,false,0,6000,a)==0&&s.ch[0].owner==DAQ_DAC_OWNER_BENCH);
  daq_dac_command_t gs=dc(0,1,0.5f,77);
  assert(daq_dac_ctrl_command(&s,&gs,NULL,true,1,6010,a)==0&&a[0]==DAQ_DAC_ACTION_START&&s.ch[0].owner==DAQ_DAC_OWNER_NETWORK);
  /* ...and the bench can neither change nor stop the station's output. */
  k=dc(0,1,0.75f,1007); assert(daq_dac_ctrl_bench(&s,&k,false,0,6020,a)==DAQ_DAC_RESULT_REFUSED_NETWORK&&s.ch[0].config.offset_v==0.5f);
  k=dc(0,0,0,1008); assert(daq_dac_ctrl_bench(&s,&k,false,0,6030,a)==0&&s.ch[0].active&&a[0]==0);
  k=dc(DAQ_DAC_CHANNEL_ALL,0,0,1009); assert(daq_dac_ctrl_bench(&s,&k,false,0,6030,a)==0&&s.ch[0].active);
  /* With the network down a station-owned channel follows its own lease and state gate. */
  daq_dac_ctrl_tick(&s,true,1,6050,a); assert(s.ch[0].active);
  /* Station all-off stops bench outputs too. */
  k=dc(1,1,0.25f,1010); assert(daq_dac_ctrl_bench(&s,&k,false,0,6100,a)==0&&s.ch[1].active);
  daq_dac_command_t off={.channel=DAQ_DAC_CHANNEL_ALL,.sequence=78};
  assert(daq_dac_ctrl_command(&s,&off,NULL,true,1,6200,a)==0&&!s.ch[0].active&&!s.ch[1].active);
  /* Bench "off" for its own output. */
  k=dc(1,1,0.25f,1011); daq_dac_ctrl_bench(&s,&k,false,0,6300,a); k=dc(1,0,0,1012);
  assert(daq_dac_ctrl_bench(&s,&k,false,0,6310,a)==0&&!s.ch[1].active&&s.ch[1].off_reason==DAQ_DAC_OFF_COMMANDED);
  puts("ok");return 0;}''', [ROOT / 'Core/Inc'], SOURCES)

    def test_glue_bench_network_detection_and_guard(self):
        prelude = GLUE[:GLUE.index('int main(void){')]
        main = r'''
volatile uint32_t g_fdcan_rx_count;
extern volatile uint32_t g_daq_dac_guard_clamps;
int main(void){
  assert(daq_dac_init()==TX_SUCCESS); all_off();
  daq_dac_bench_info_t info;
  /* No CAN traffic yet: network down after the first service pass. */
  tick(); daq_dac_bench_info(&info); assert(!info.network_up);
  has_state=false;
  /* Bench levels are connector volts: at gain 1, 0.50 V at P10 is 0.50 V at the pin.
   * Channel 0 is board OUT1 = PA5 = DAC1 OUT2 (DHR12R2); 1 is OUT2 = PA4. */
  daq_dac_submit_bench(0,1,0.5f,3000,1); tick(); daq_dac_bench_info(&info);
  assert(on(0)&&info.ch[0].active&&info.ch[0].owner==DAQ_DAC_OWNER_BENCH&&info.ch[0].bench_sequence==1&&info.ch[0].bench_result==0);
  assert(mock_dac.DHR12R2==620&&info.ch[0].code==620&&info.ch[0].setpoint_v==0.5f&&(last_status[3]&4));
  /* Highest level: the top code, never above 2.00 V at the connector. */
  daq_dac_submit_bench(0,1,2.0f,3000,2); tick(); assert(mock_dac.DHR12R2==DAQ_DAC_CODE_HI);
  /* The board's own range check (the bench link pre-checks too). */
  daq_dac_submit_bench(0,1,2.2f,3000,3); tick(); daq_dac_bench_info(&info);
  assert(info.ch[0].bench_result==DAQ_DAC_RESULT_OUT_OF_RANGE&&mock_dac.DHR12R2==DAQ_DAC_CODE_HI&&on(0));
  /* VDDA lifts to 3.45 V: the running output is pulled back under 2.00 V
   * at the pin (and the connector, gain 1). */
  mock_vref=3.45f; tick(); assert(mock_dac.DHR12R2==2373&&g_daq_dac_guard_clamps==1);
  tick(); assert(g_daq_dac_guard_clamps==1); /* Applied once per window change. */
  for(int i=0;i<4;i++){tick();} assert(last_status[3]&8);
  /* A new start is guarded with the measured reference too. */
  daq_dac_submit_bench(1,1,2.0f,3000,4); tick(); assert(mock_dac.DHR12R1==2373&&g_daq_dac_guard_clamps==2);
  mock_vref=3.3f;
  /* CAN traffic: every bench output stops within one service tick. */
  g_fdcan_rx_count++; tick(); daq_dac_bench_info(&info);
  assert(info.network_up&&!on(0)&&!on(1)&&info.ch[0].off_reason==DAQ_DAC_OFF_NETWORK);
  daq_dac_submit_bench(0,1,1.0f,3000,5); tick(); daq_dac_bench_info(&info);
  assert(!on(0)&&info.ch[0].bench_result==DAQ_DAC_RESULT_REFUSED_NETWORK);
  /* Quiet for 3 s: the bench may drive again; a station command then wins. */
  for(int i=0;i<61;i++)tick();
  daq_dac_submit_bench(0,1,1.0f,3000,6); tick(); daq_dac_bench_info(&info); assert(!info.network_up&&on(0));
  has_state=true; state=1;
  /* Station commands carry pin volts: 0.75 V pin = 0.75 V at the connector (gain 1). */
  send(0,1,DAQ_DAC_WAVE_DC,0,0.75f,0,90); tick(); daq_dac_bench_info(&info);
  assert(on(0)&&info.ch[0].owner==DAQ_DAC_OWNER_NETWORK&&info.network_up&&mock_dac.DHR12R2==daq_dac_wave_volts_to_code((double)0.75f));
  /* Station out-of-range request (2.50 V pin = 2.50 V connector): refused,
   * output unchanged, result 7 in status. */
  send(0,1,DAQ_DAC_WAVE_DC,0,2.5f,0,91); tick(); assert(on(0)&&mock_dac.DHR12R2==daq_dac_wave_volts_to_code((double)0.75f));
  for(int i=0;i<4;i++){tick();} assert(last_status[8+2]==DAQ_DAC_RESULT_OUT_OF_RANGE);
  /* Abort clears a queued bench request. */
  daq_dac_submit_bench(1,1,1.0f,3000,7); daq_dac_emergency_off(DAQ_DAC_OFF_ABORT); tick(); all_off();
  assert(!mock_primask);
  puts("ok");return 0;}
'''
        with tempfile.TemporaryDirectory() as d:
            stub = pathlib.Path(d)
            for name, text in STUBS.items():
                (stub / name).write_text(text)
            src = stub / 'daq_dac_glue.c'
            src.write_text('#define TELEMETRY_ENABLED 1\n#define TELEMETRY_CAN_BUS 1\n'
                           + (ROOT / 'Core/Src/daq_dac.c').read_text())
            run_c(self, '#define TELEMETRY_ENABLED 1\n' + prelude + main, [stub, ROOT / 'Core/Inc'],
                  [src, *SOURCES])


if __name__ == '__main__':
    unittest.main()
