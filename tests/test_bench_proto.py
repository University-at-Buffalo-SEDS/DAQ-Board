"""ST-Link bench link protocol (docs/stlink-bench.md): framing, CRC, resync,
payload layouts, request handling, version mismatch and DAC limits on the
firmware's own C, plus interoperability with the host tool's Python codec."""
import importlib.util
import pathlib
import subprocess
import sys
import tempfile
import unittest
import zlib

from test_dac_validation import ROOT, run_c

SOURCES = [ROOT / 'Core/Src/daq_bench_proto.c', ROOT / 'Core/Src/daq_dac_control.c',
           ROOT / 'Core/Src/daq_dac_wave.c']

HARNESS = r'''
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "daq_bench_proto.h"
#include "daq_dac_control.h"
static float rdf(const uint8_t *p){uint32_t w=(uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);float f;memcpy(&f,&w,4);return f;}
static uint32_t rd32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static uint16_t rd16(const uint8_t *p){return (uint16_t)(p[0]|(p[1]<<8));}
/* Mock board: the DAC service applies a queued request after `delay` polls. */
static int dac_control=1, delay=1, pending=-1, ends=0; static daq_bench_set_dac_t last; static uint8_t done_result;
static uint32_t done_id; static float level[2]={NAN,NAN};
static void limits(void *u,daq_bench_limits_t *l){(void)u;*l=(daq_bench_limits_t){.dac_connector_min_v=(float)DAQ_DAC_CONNECTOR_MIN_V,
  .dac_connector_max_v=(float)DAQ_DAC_CONNECTOR_MAX_V,.dac_vref_nominal_v=3.3f,.dac_gain=(float)DAQ_DAC_OUTPUT_GAIN,
  .dac_pin_min_v=(float)DAQ_DAC_MIN_V,.dac_pin_max_v=(float)DAQ_DAC_MAX_V,.dac_code_lo=DAQ_DAC_CODE_LO,.dac_code_hi=DAQ_DAC_CODE_HI,
  .lease_min_ms=1000,.lease_max_ms=10000,.lease_default_ms=3000,.dac_control=(uint8_t)dac_control};}
static void status(void *u,daq_bench_status_t *s){(void)u;s->uptime_ms=42;s->network_up=0;s->vdda_v=3.3f;
  s->guard_lo=DAQ_DAC_CODE_LO;s->guard_hi=DAQ_DAC_CODE_HI;s->dac[0].setpoint_v=level[0];s->dac[1].setpoint_v=level[1];}
static void sample(void *u,daq_bench_sample_t *s){(void)u;s->uptime_ms=7;s->mcp_temp_c=25.5f;s->vdda_v=3.3f;
  for(unsigned i=0;i<DAQ_BENCH_MCP_CHANNELS;i++){s->mcp[i].channel=i<8?(uint8_t)i:9;s->mcp[i].flags=1;s->mcp[i].unit=i<2?1:0;
    s->mcp[i].age_ms=(uint16_t)(10+i);s->mcp[i].code=-1000*(int32_t)i;s->mcp[i].pin_v=0.1f*i;s->mcp[i].value=0.2f*i;s->mcp[i].calibrated=1.5f*i;}
  for(unsigned i=0;i<DAQ_BENCH_ANALOG_VALUES;i++){s->analog[i]=0.25f*i;}
  s->dac_output_v[0]=level[0];s->dac_readback_v[0]=level[0];s->dac_output_v[1]=NAN;s->dac_readback_v[1]=NAN;}
static void set_dac(void *u,const daq_bench_set_dac_t *r){(void)u;last=*r;pending=delay;}
static bool dac_done(void *u,uint8_t ch,uint32_t id,uint8_t *res,float *applied,uint16_t *code){(void)u;
  if(pending<0){return false;}
  if(pending>0){--pending;return false;}
  pending=-1; done_id=last.request_id; done_result=0; level[ch]=last.enable?last.volts:NAN;
  /* Like the glue: the request is connector volts, the code is for the pin. */
  const uint16_t c=daq_dac_volts_to_code(daq_dac_connector_to_pin(last.volts));
  assert(id==done_id); *res=done_result; *applied=last.enable?daq_dac_pin_to_connector(daq_dac_code_to_volts(c)):NAN;
  *code=last.enable?c:0; return true;}
static void session_end(void *u){(void)u;++ends;level[0]=level[1]=NAN;}
static const daq_bench_ops_t OPS={limits,status,sample,set_dac,dac_done,session_end,NULL};
static daq_bench_server_t srv; static uint8_t out[DAQ_BENCH_FRAME_MAX];
'''

UNIT = HARNESS + r'''
static size_t req(uint8_t type,uint8_t seq,const uint8_t *p,uint16_t n,uint32_t now){
  uint8_t f[DAQ_BENCH_FRAME_MAX];size_t len=daq_bench_frame(type,seq,p,n,f,sizeof f);assert(len);
  daq_bench_server_rx(&srv,f,len,now);return len;}
static size_t poll(uint32_t now){return daq_bench_server_poll(&srv,now,out,sizeof out);}
static daq_bench_frame_t parse(size_t n){daq_bench_decoder_t d;daq_bench_decoder_init(&d);daq_bench_frame_t f;bool got=false;
  for(size_t i=0;i<n;i++){got=daq_bench_decoder_push(&d,out[i],&f);}
  assert(got&&f.version==DAQ_BENCH_VERSION);
  static uint8_t keep[DAQ_BENCH_PAYLOAD_MAX];memcpy(keep,f.payload,f.len);f.payload=keep;return f;}
static void set(uint8_t ch,uint8_t en,float v,uint32_t id,uint8_t *p){p[0]=ch;p[1]=en;p[2]=0;p[3]=0;memcpy(p+4,&v,4);
  p[8]=(uint8_t)id;p[9]=(uint8_t)(id>>8);p[10]=(uint8_t)(id>>16);p[11]=(uint8_t)(id>>24);}
int main(void){
  /* Golden frame: HELLO seq 7. CRC-32/IEEE over version..payload, as zlib.crc32. */
  uint8_t f[64]; size_t n=daq_bench_frame(DAQ_BENCH_HELLO,7,NULL,0,f,sizeof f);
  const uint8_t hello[]={0xA5,0x5A,2,1,7,0,0,0x9D,0xD5,0x11,0x01};
  if(n!=11||memcmp(f,hello,11)){for(size_t i=0;i<n;i++)printf("%02X ",f[i]);puts("");return 1;}
  assert(daq_bench_crc32((const uint8_t*)"123456789",9)==0xCBF43926u);
  assert(!daq_bench_frame(1,0,f,DAQ_BENCH_PAYLOAD_MAX+1,f,sizeof f)&&!daq_bench_frame(1,0,NULL,0,f,10));
  assert(DAQ_BENCH_SAMPLE_BYTES==301&&DAQ_BENCH_STATUS_BYTES==80&&DAQ_BENCH_FRAME_MAX==331);

  /* Decoder: garbage, a false sync, a corrupted frame and a split frame. */
  {daq_bench_decoder_t d;daq_bench_decoder_init(&d);daq_bench_frame_t fr;uint8_t s[200];size_t k=0;
   const uint8_t junk[]={0x00,0xA5,0x00,0xA5,0xA5,0x5A,0xFF,0xFF};memcpy(s,junk,sizeof junk);k+=sizeof junk; /* len 0xFFFF... */
   uint8_t p[3]={1,2,3}; size_t m=daq_bench_frame(0x02,9,p,3,s+k,sizeof s-k); s[k+8]^=1; k+=m;   /* bad CRC */
   m=daq_bench_frame(0x03,10,p,3,s+k,sizeof s-k); k+=m;                                          /* good */
   m=daq_bench_frame(0x04,11,NULL,0,s+k,sizeof s-k); k+=m;                                       /* good, back to back */
   int got=0; uint8_t seqs[4];
   for(size_t i=0;i<k;i++){bool ok=daq_bench_decoder_push(&d,s[i],&fr);while(ok){seqs[got++]=fr.seq;ok=daq_bench_decoder_poll(&d,&fr);}}
   assert(got==2&&seqs[0]==10&&seqs[1]==11&&d.frames_ok==2&&d.frames_bad>=2);
   /* A sync pair hidden inside a corrupted frame's payload is still found. */
   daq_bench_decoder_init(&d); uint8_t inner[11]; daq_bench_frame(0x01,5,NULL,0,inner,sizeof inner);
   uint8_t outer[40]; m=daq_bench_frame(0x02,6,inner,11,outer,sizeof outer); outer[m-1]^=0xFF; got=0;
   for(size_t i=0;i<m;i++){bool ok=daq_bench_decoder_push(&d,outer[i],&fr);while(ok){seqs[got++]=fr.seq;ok=daq_bench_decoder_poll(&d,&fr);}}
   assert(got==1&&seqs[0]==5);}

  daq_bench_server_init(&srv,&OPS);
  /* Silent until a valid request; noise never wakes it. */
  {uint8_t noise[64];for(int i=0;i<64;i++)noise[i]=(uint8_t)(i*37+1);daq_bench_server_rx(&srv,noise,64,0);}
  assert(!daq_bench_server_active(&srv)&&poll(0)==0);
  /* HELLO -> INFO with the board's limits. */
  /* The noise may leave a plausible partial header: it is discarded once the
   * line has been quiet for DAQ_BENCH_STALE_MS, and the request behind it survives. */
  req(DAQ_BENCH_HELLO,1,NULL,0,10); n=poll(10); if(!n){n=poll(10+DAQ_BENCH_STALE_MS);} daq_bench_frame_t r=parse(n);
  assert(r.type==DAQ_BENCH_INFO&&r.seq==1&&r.len==DAQ_BENCH_INFO_BYTES&&DAQ_BENCH_INFO_BYTES==44&&r.payload[0]==2&&r.payload[1]==1&&r.payload[3]==9);
  /* Connector window, gain 2, derived pin window and codes. */
  assert(rdf(r.payload+4)==0.10f&&rdf(r.payload+8)==2.00f&&rd16(r.payload+16)==63&&rd16(r.payload+18)==1240);
  assert(rdf(r.payload+32)==2.0f&&rdf(r.payload+36)==0.05f&&rdf(r.payload+40)==1.0f);
  assert(rd16(r.payload+26)==20&&r.payload[28]==1&&r.payload[29]==17&&rd16(r.payload+30)==320&&poll(10)==0);
  /* Version mismatch (a version-1 host, whose levels were pin volts): ERROR 1
   * carrying the board's version, in version-2 framing. */
  {uint8_t v1[16];size_t m=daq_bench_frame(DAQ_BENCH_HELLO,2,NULL,0,v1,sizeof v1);v1[2]=1;
   uint32_t c=daq_bench_crc32(v1+2,5);memcpy(v1+7,&c,4);daq_bench_server_rx(&srv,v1,m,20);
   r=parse(poll(20));assert(r.type==DAQ_BENCH_ERROR&&r.seq==2&&r.payload[0]==DAQ_BENCH_ERR_VERSION&&r.payload[1]==1&&r.payload[2]==2);}
  /* Unknown type, bad lengths, bad stream rate. */
  req(0x33,3,NULL,0,30); r=parse(poll(30)); assert(r.type==0xFF&&r.payload[0]==DAQ_BENCH_ERR_UNKNOWN_TYPE&&r.payload[1]==0x33);
  {uint8_t p[2]={0,0};req(DAQ_BENCH_SET_DAC,4,p,2,30);r=parse(poll(30));assert(r.payload[0]==DAQ_BENCH_ERR_BAD_LENGTH);
   uint8_t big[20]={0};req(DAQ_BENCH_READ,4,big,20,30);r=parse(poll(30));assert(r.payload[0]==DAQ_BENCH_ERR_BAD_LENGTH);
   uint8_t rate[2]={21,0};req(DAQ_BENCH_STREAM,5,rate,2,30);r=parse(poll(30));assert(r.payload[0]==DAQ_BENCH_ERR_BAD_VALUE);}
  /* STATUS and SAMPLE layouts. */
  req(DAQ_BENCH_GET_STATUS,6,NULL,0,40); r=parse(poll(40));
  assert(r.type==DAQ_BENCH_STATUS&&r.len==80&&rd32(r.payload)==42&&rdf(r.payload+8)==3.3f&&rd16(r.payload+12)==63&&rd32(r.payload+20)>=5);
  req(DAQ_BENCH_READ,7,NULL,0,40); r=parse(poll(40));
  assert(r.type==DAQ_BENCH_SAMPLE&&r.len==301&&rd32(r.payload+4)==1&&rdf(r.payload+8)==25.5f&&r.payload[16]==9);
  {const uint8_t *e=r.payload+17+22*8; assert(e[0]==9&&e[1]==1&&e[2]==0&&rd16(e+4)==18&&(int32_t)rd32(e+6)==-8000&&rdf(e+18)==12.0f);
   assert(r.payload[215]==17&&rdf(r.payload+216+4*16)==4.0f&&r.payload[284]==2&&isnan(rdf(r.payload+285+8)));}
  /* SET_DAC: connector limits enforced before anything is queued. */
  uint8_t p[12];
  const float refused[]={0.0999f,2.0001f,0.0f,-1.0f,3.3f};
  for(int i=0;i<5;i++){set(0,1,refused[i],100+i,p);req(DAQ_BENCH_SET_DAC,8,p,12,50);r=parse(poll(50));
    assert(r.type==DAQ_BENCH_DAC_RESULT&&r.payload[1]==DAQ_DAC_RESULT_OUT_OF_RANGE&&isnan(rdf(r.payload+8))&&rd32(r.payload+12)==100u+i&&pending<0);}
  set(0,1,NAN,200,p);req(DAQ_BENCH_SET_DAC,8,p,12,50);r=parse(poll(50));assert(r.type==0xFF&&r.payload[0]==DAQ_BENCH_ERR_BAD_VALUE);
  set(2,1,1.0f,201,p);req(DAQ_BENCH_SET_DAC,8,p,12,50);r=parse(poll(50));assert(r.type==0xFF&&r.payload[0]==DAQ_BENCH_ERR_BAD_VALUE);
  /* Accepted: the reply waits for the DAC service; a second request meanwhile is BUSY. */
  set(1,1,2.0f,300,p);req(DAQ_BENCH_SET_DAC,9,p,12,60);assert(poll(60)==0&&pending==1&&last.volts==2.0f);
  req(DAQ_BENCH_SET_DAC,10,p,12,61);r=parse(poll(61));assert(r.type==0xFF&&r.payload[0]==DAQ_BENCH_ERR_BUSY);
  r=parse(poll(62));assert(r.type==DAQ_BENCH_DAC_RESULT&&r.seq==9&&r.payload[0]==1&&r.payload[1]==0&&rd16(r.payload+16)==1240&&rdf(r.payload+8)<=2.0f&&rdf(r.payload+8)>1.99f);
  set(0,1,0.10f,301,p);req(DAQ_BENCH_SET_DAC,11,p,12,70);assert(poll(70)==0&&poll(71)==0);r=parse(poll(72));
  assert(r.payload[1]==0&&rd16(r.payload+16)==63&&rdf(r.payload+8)>=0.10f&&rdf(r.payload+8)<0.11f);
  /* A service that never answers: timeout result. */
  delay=1000;set(0,1,1.0f,302,p);req(DAQ_BENCH_SET_DAC,12,p,12,100);assert(poll(100)==0&&poll(599)==0);
  r=parse(poll(600));assert(r.payload[1]==DAQ_BENCH_DAC_TIMEOUT);pending=-1;delay=1;
  /* Build without DAC control. */
  dac_control=0;set(0,1,1.0f,303,p);req(DAQ_BENCH_SET_DAC,13,p,12,700);r=parse(poll(700));assert(r.payload[1]==DAQ_BENCH_DAC_UNAVAILABLE);dac_control=1;
  /* STREAM 10 Hz: ack, then one SAMPLE per 100 ms carrying the STREAM's sequence, never a backlog. */
  {uint8_t rate[2]={10,0};req(DAQ_BENCH_STREAM,14,rate,2,1000);r=parse(poll(1000));assert(r.type==DAQ_BENCH_STREAM_ACK&&rd16(r.payload)==10);
   r=parse(poll(1000));assert(r.type==DAQ_BENCH_SAMPLE&&r.seq==14);assert(poll(1050)==0);r=parse(poll(1100));assert(r.type==DAQ_BENCH_SAMPLE);
   assert(parse(poll(1900)).type==DAQ_BENCH_SAMPLE&&poll(1901)==0);
   req(DAQ_BENCH_HELLO,15,NULL,0,2000);assert(parse(poll(2000)).type==DAQ_BENCH_INFO); /* Replies go first. */
   rate[0]=0;req(DAQ_BENCH_STREAM,16,rate,2,2000);parse(poll(2000));assert(poll(2500)==0);}
  /* Session timeout: 5 s without a request -> quiet, and bench outputs turned off. */
  assert(daq_bench_server_active(&srv)&&ends==0);
  assert(poll(6999)==0&&daq_bench_server_active(&srv));
  assert(poll(7000)==0&&!daq_bench_server_active(&srv)&&ends==1&&isnan(level[0]));
  assert(poll(9000)==0);
  /* Echoed reply frames (a loopback) never start a session. */
  {uint8_t e[16];size_t m=daq_bench_frame(DAQ_BENCH_INFO,1,NULL,0,e,sizeof e);daq_bench_server_rx(&srv,e,m,9000);assert(!daq_bench_server_active(&srv));}
  /* Request queue overflow drops, never overruns. */
  for(int i=0;i<10;i++)req(DAQ_BENCH_HELLO,(uint8_t)i,NULL,0,9100);
  assert(srv.requests_dropped==6);int k=0;while(poll(9100))++k;assert(k==4);
  puts("ok");return 0;}
'''

INTEROP = HARNESS + r'''
/* stdin: lines "<now_ms> <hex request bytes or ->"; stdout: one hex line per frame sent. */
static int hexval(char c){return c<='9'?c-'0':(c|32)-'a'+10;}
int main(void){
  daq_bench_server_init(&srv,&OPS);
  delay=0; /* The DAC service answers on the next poll. */
  char line[4096];
  while(fgets(line,sizeof line,stdin)){
    unsigned long now=strtoul(line,NULL,10); char *h=strchr(line,' '); uint8_t b[2048]; size_t n=0;
    if(h&&h[1]!='-')for(h++;h[0]&&h[1]&&h[0]!='\n';h+=2)b[n++]=(uint8_t)(hexval(h[0])<<4|hexval(h[1]));
    daq_bench_server_rx(&srv,b,n,(uint32_t)now);
    size_t m; while((m=daq_bench_server_poll(&srv,(uint32_t)now,out,sizeof out))){for(size_t i=0;i<m;i++)printf("%02x",out[i]);puts("");}
    puts("--");
  }
  return 0;}
'''


class FirmwareProtocolTests(unittest.TestCase):
    def test_framing_decoder_server_and_limits(self):
        run_c(self, UNIT, [ROOT / 'Core/Inc'], SOURCES)

    def test_golden_frame_matches_zlib(self):
        body = bytes([2, 1, 7, 0, 0])
        self.assertEqual(zlib.crc32(body).to_bytes(4, 'little'), bytes([0x9D, 0xD5, 0x11, 0x01]))


def _load_host_protocol():
    path = ROOT / 'tools/daq_bench/protocol.py'
    if not path.exists():
        return None
    spec = importlib.util.spec_from_file_location('daq_bench_protocol_under_test', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module  # dataclasses resolve their module by name.
    spec.loader.exec_module(module)
    return module


class HostInteropTests(unittest.TestCase):
    """The Python codec in tools/daq_bench talks to the firmware's C server."""

    def setUp(self):
        self.proto = _load_host_protocol()
        if self.proto is None:
            self.skipTest('tools/daq_bench/protocol.py not present')
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        exe = pathlib.Path(self.tmp.name) / 'bench-server'
        main = pathlib.Path(self.tmp.name) / 'main.c'
        main.write_text(INTEROP)
        from test_dac_validation import CC
        built = subprocess.run(CC + [f'-I{ROOT / "Core/Inc"}', str(main), *map(str, SOURCES), '-lm', '-o', str(exe)],
                               text=True, capture_output=True)
        self.assertEqual(built.returncode, 0, built.stderr)
        self.exe = exe

    def exchange(self, steps):
        text = ''.join(f'{now} {data.hex() if data else "-"}\n' for now, data in steps)
        ran = subprocess.run([str(self.exe)], input=text, text=True, capture_output=True)
        self.assertEqual(ran.returncode, 0, ran.stderr)
        replies, current = [], []
        for line in ran.stdout.splitlines():
            if line == '--':
                replies.append(current)
                current = []
            else:
                current.append(bytes.fromhex(line))
        decoded = []
        for frames in replies:
            decoder = self.proto.Decoder()
            out = []
            for raw in frames:
                out.extend(decoder.feed(raw))
            decoded.append(out)
        return decoded

    def test_python_requests_firmware_replies(self):
        p = self.proto
        steps = [
            (0, p.encode_frame(p.HELLO, 1)),
            (1, p.encode_frame(p.GET_STATUS, 2)),
            (2, p.encode_frame(p.READ, 3)),
            (3, p.encode_frame(p.SET_DAC, 4, p.build_set_dac(0, True, 2.5, 3000, 10))),
            (4, p.encode_frame(p.SET_DAC, 5, p.build_set_dac(1, True, 1.25, 3000, 11))),
            (5, None),
            (6, p.encode_frame(p.HELLO, 6, version=1)),
            (7, p.encode_frame(p.STREAM, 7, p.build_stream(20))),
        ]
        r = self.exchange(steps)
        info = p.parse_info(r[0][0].payload)
        self.assertEqual(r[0][0].type, p.INFO)
        limits = info if isinstance(info, dict) else vars(info)
        self.assertAlmostEqual(limits['dac_min_v'], 0.10, places=6)
        self.assertAlmostEqual(limits['dac_max_v'], 2.00, places=6)
        self.assertEqual(limits['dac_gain'], 2.0)
        self.assertAlmostEqual(limits['dac_pin_min_v'], 0.05, places=6)
        self.assertAlmostEqual(limits['dac_pin_max_v'], 1.00, places=6)
        self.assertEqual(limits['dac_code_lo'], 63)
        self.assertEqual(limits['dac_code_hi'], 1240)
        self.assertTrue(limits['dac_control'])
        self.assertEqual(r[1][0].type, p.STATUS)
        p.parse_status(r[1][0].payload)
        self.assertEqual(r[2][0].type, p.SAMPLE)
        p.parse_sample(r[2][0].payload)
        refused = p.parse_dac_result(r[3][0].payload)
        refused = refused if isinstance(refused, dict) else vars(refused)
        self.assertEqual(refused['result'], 7)
        self.assertEqual(r[4], [])  # Accepted: the reply follows the DAC service.
        done = p.parse_dac_result(r[5][0].payload)
        done = done if isinstance(done, dict) else vars(done)
        self.assertEqual(done['result'], 0)
        self.assertEqual(r[5][0].seq, 5)
        self.assertEqual(r[6][0].type, p.ERROR)
        self.assertEqual(r[6][0].payload[0], 1)
        self.assertEqual(r[7][0].type, p.STREAM_ACK)
        self.assertEqual(r[7][1].type, p.SAMPLE)
        self.assertEqual(r[7][1].seq, 7)

    def test_firmware_ignores_noise_until_a_valid_request(self):
        p = self.proto
        noise = bytes((i * 73 + 5) & 0xFF for i in range(300)) + b'\xA5\x5A\x01'
        r = self.exchange([(0, noise), (1, p.encode_frame(p.HELLO, 9)), (100, None)])
        self.assertEqual(r[0], [])
        frames = r[1] + r[2]
        self.assertEqual(frames[0].type, p.INFO)
        self.assertEqual(frames[0].seq, 9)


class WiringTests(unittest.TestCase):
    def test_bench_link_is_wired_and_gated(self):
        cmake = (ROOT / 'CMakeLists.txt').read_text()
        self.assertIn('option(ENABLE_DAQ_BENCH_LINK', cmake)
        self.assertIn('NOT (ENABLE_TELEMETRY AND ENABLE_TELEMETRY_BOARD_LINK_UART)', cmake)
        self.assertIn('Core/Src/daq_bench_proto.c', cmake)
        self.assertIn('Core/Src/daq_bench_link.c', cmake)
        thread = (ROOT / 'Core/Src/daq_thread.c').read_text()
        self.assertIn('daq_bench_link_create()', thread)
        self.assertEqual(thread.count('DAQ_BENCH_CAPTURING()'), 2)
        link = (ROOT / 'Core/Src/daq_bench_link.c').read_text()
        self.assertIn('HAL_UART_Transmit_IT', link)
        self.assertNotIn('HAL_UART_Transmit(', link)  # Never blocks a thread on the UART.
        self.assertIn('GPIO_PULLUP', link)
        uart = (ROOT / 'Core/Src/board_link_uart.c').read_text()
        self.assertIn('#ifndef DAQ_BENCH_LINK\nvoid HAL_UARTEx_RxEventCallback', uart)
        dac = (ROOT / 'Core/Src/daq_dac.c').read_text()
        start = dac[dac.index('static bool hw_start'):dac.index('UINT daq_dac_init')]
        self.assertIn('guard_table(c, src, plan->samples)', start)
        # hw_start is the only writer of the DAC data register / play tables.
        self.assertEqual(dac.count('HAL_DAC_SetValue('), 2)


if __name__ == '__main__':
    unittest.main()
