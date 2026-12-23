"""Execute bounded FileX reserve/trim policy, including failure/retry semantics."""
from pathlib import Path
import subprocess
import tempfile
import unittest
from test_sd_raw_queue import function
from sd_cohort_fixture import WRITE_STATS
ROOT=Path(__file__).resolve().parents[1]
class SdPreallocationTests(unittest.TestCase):
    def test_reserve_preserves_logical_csv_size_and_fragmented_media_fallback(self):
        source=(ROOT/'Core/Src/sd_card.c').read_text()
        helpers=source[source.index('#define SD_FILE_RESERVE_BYTES'):source.index('static UINT sd_media_flush(void)\n{')]
        log_type=source[source.index('typedef struct {\n  FX_FILE file;'):source.index('} sd_log_t;')+len('} sd_log_t;')]
        code=r'''
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
#include "sd_file_limit.h"
#include "sd_storage_config.h"
typedef unsigned UINT;typedef uint32_t ULONG;
#define FX_SUCCESS 0U
#define FX_NO_MORE_SPACE 1U
#define FX_IO_ERROR 2U
#include "daq_calibration.h"
typedef unsigned char UCHAR;
typedef struct {uint64_t fx_file_current_available_size,fx_file_current_file_offset,fx_file_current_file_size;ULONG fx_file_total_clusters;} FX_FILE;
'''+log_type+r'''
/* The regular session log and the launch-window log reserve independently. */
static sd_log_t g_reg={.open=1},g_launch={.open=1};
#define g_sd_file g_reg.file
#define g_sd_telemetry_file g_launch.file
#define g_sd_raw_reserve_disabled g_reg.reserve_disabled
#define g_sd_telemetry_reserve_disabled g_launch.reserve_disabled
static unsigned g_sd_preallocation_attempts,g_sd_preallocation_fallbacks,g_sd_preallocation_errors,g_sd_max_preallocate_ms;
static unsigned g_sd_raw_records_enqueued_count,g_sd_raw_records_written_count,g_sd_raw_records_io_lost_count;
static unsigned tick,allocation_status,release_status,allocate_calls,release_calls;static ULONG allocation_request;
static uint32_t HAL_GetTick(void){return tick;}
/* The FAT goes to the card after every allocation, before data goes into it. */
static unsigned fat_flushes,fat_status;
static UINT sd_media_flush_fat(void){
 fat_flushes++;if(!fat_status){g_reg.links_pending=0;g_launch.links_pending=0;}return fat_status;
}
static UINT fx_file_allocate(FX_FILE *file,ULONG bytes){
 assert(bytes&&bytes<=2U*1024*1024);allocate_calls++;allocation_request=bytes;tick+=11;
 if(allocation_status)return allocation_status;
 file->fx_file_current_available_size+=bytes;return FX_SUCCESS;
}
static UINT fx_file_seek(FX_FILE *file,ULONG offset){file->fx_file_current_file_offset=offset;return FX_SUCCESS;}
static UINT fx_file_truncate_release(FX_FILE *file,ULONG bytes){
 release_calls++;if(release_status)return release_status;
 assert(bytes==file->fx_file_current_file_size);file->fx_file_current_available_size=(bytes+32767)/32768*32768;
 return FX_SUCCESS;
}
'''+helpers+r'''
int main(void){
 unsigned calls;
 assert(sd_prepare_file_space(&g_reg,160)==FX_SUCCESS);
 assert(allocate_calls==1&&allocation_request==2U*1024*1024);
 assert(!fat_flushes); /* A new file: its open syncs the header right after. */
 assert(!g_sd_file.fx_file_current_file_size&&!g_sd_file.fx_file_current_file_offset);
 assert(g_sd_max_preallocate_ms==11&&g_sd_preallocation_attempts==1);
 g_sd_file.fx_file_current_file_offset=1000;g_sd_file.fx_file_current_file_size=1000;
 assert(sd_prepare_file_space(&g_reg,4000)==FX_SUCCESS&&allocate_calls==1);
 g_sd_file.fx_file_current_file_offset=2U*1024*1024-128U*1024;g_sd_file.fx_file_current_file_size=g_sd_file.fx_file_current_file_offset;
 g_sd_raw_records_enqueued_count=300; /* Do not add FAT writes while raw backlog is pressured. */
 assert(sd_prepare_file_space(&g_reg,4000)==FX_SUCCESS&&allocate_calls==1);
 g_sd_raw_records_written_count=100;
 uint64_t before=g_sd_file.fx_file_current_file_size,offset=g_sd_file.fx_file_current_file_offset;
 assert(sd_prepare_file_space(&g_reg,4000)==FX_SUCCESS&&allocate_calls==2&&fat_flushes==1);
 assert(g_sd_file.fx_file_current_file_size==before&&g_sd_file.fx_file_current_file_offset==offset);
 fat_status=FX_IO_ERROR;g_sd_file.fx_file_current_file_offset+=2U*1024*1024;
 assert(sd_prepare_file_space(&g_reg,4000)==FX_IO_ERROR&&allocate_calls==3&&fat_flushes==2);
 fat_status=0;g_sd_file.fx_file_current_file_offset=offset;
 /* Each sync keeps a whole reserve ahead, even under backlog; the sync's own
  * flush writes the FAT, so no extra flush here. */
 g_sd_file.fx_file_current_available_size=offset+SD_FILE_RESERVE_BYTES-1U;
 assert(sd_reserve_at_sync(&g_reg)==FX_SUCCESS&&allocate_calls==4&&fat_flushes==2);
 assert(sd_reserve_at_sync(&g_reg)==FX_SUCCESS&&allocate_calls==4);
 g_reg.open=0;g_sd_file.fx_file_current_available_size=offset;
 assert(sd_reserve_at_sync(&g_reg)==FX_SUCCESS&&allocate_calls==4);
 g_reg.open=1;g_sd_file.fx_file_current_available_size=offset+4U*1024*1024;
 allocation_status=FX_NO_MORE_SPACE;
 assert(sd_prepare_file_space(&g_launch,4000)==FX_SUCCESS);
 assert(g_sd_telemetry_reserve_disabled&&!g_sd_raw_reserve_disabled&&g_sd_preallocation_fallbacks==1);
 calls=allocate_calls;assert(sd_reserve_at_sync(&g_launch)==FX_SUCCESS&&allocate_calls==calls);
 calls=allocate_calls;
 for(unsigned i=0;i<1000;i++)assert(sd_prepare_file_space(&g_launch,4000)==FX_SUCCESS);
 assert(allocate_calls==calls); /* Fragmentation fallback is once/file, never once/row. */
 g_sd_telemetry_reserve_disabled=0;allocation_status=FX_IO_ERROR;
 assert(sd_prepare_file_space(&g_launch,4000)==FX_IO_ERROR&&g_sd_preallocation_errors==1);
 assert(!g_sd_telemetry_reserve_disabled&&!g_sd_telemetry_file.fx_file_current_available_size);
 allocation_status=0;assert(sd_prepare_file_space(&g_launch,4000)==FX_SUCCESS);
 g_sd_telemetry_file.fx_file_current_file_size=1000;g_sd_telemetry_file.fx_file_current_file_offset=1000;
 release_status=FX_IO_ERROR;assert(sd_release_file_space(&g_sd_telemetry_file)==FX_IO_ERROR);
 assert(g_sd_telemetry_file.fx_file_current_available_size==2U*1024*1024);
 release_status=0;assert(sd_release_file_space(&g_sd_telemetry_file)==FX_SUCCESS);
 assert(g_sd_telemetry_file.fx_file_current_available_size==32768&&g_sd_telemetry_file.fx_file_current_file_size==1000);
 assert(g_sd_telemetry_file.fx_file_current_file_offset==1000&&release_calls==2);
 g_sd_file.fx_file_current_available_size=SD_LOG_PART_LIMIT_BYTES-65536;
 g_sd_file.fx_file_current_file_offset=SD_LOG_PART_LIMIT_BYTES-1024;
 g_sd_file.fx_file_current_file_size=g_sd_file.fx_file_current_file_offset;
 assert(sd_prepare_file_space(&g_reg,512)==FX_SUCCESS&&allocation_request==65536);
 calls=allocate_calls;assert(sd_prepare_file_space(&g_reg,512)==FX_SUCCESS&&allocate_calls==calls);
}
'''
        with tempfile.TemporaryDirectory() as tmp:
            binary=Path(tmp)/'reserve'
            subprocess.run(['cc','-DDAQ_SD_PREALLOCATE_ENABLE=1','-std=c11','-O1','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',
                '-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(binary)],input=code,text=True,check=True)
            subprocess.run([str(binary)],check=True)
            off = code.split('int main(void){', 1)[0] + r"""
#include <string.h>
typedef void VOID;
static unsigned g_sd_write_error_count;
static unsigned char saved[32];
static UINT fx_file_write(FX_FILE *file,VOID *bytes,ULONG length){
 assert(length<=sizeof(saved));memcpy(saved,bytes,length);
 file->fx_file_current_file_offset+=length;file->fx_file_current_file_size=file->fx_file_current_file_offset;
 file->fx_file_total_clusters=(ULONG)((file->fx_file_current_file_offset+32767U)/32768U);return FX_SUCCESS;
}
""" + WRITE_STATS + function(source, 'sd_log_flush') + r"""
int main(void){
 assert(DAQ_SD_PREALLOCATE_ENABLE==0);
 /* Read by the enabled build only (clang -Wunused-but-set-global). */
 (void)g_sd_preallocation_fallbacks;(void)g_sd_preallocation_errors;(void)allocation_request;
 assert(sd_prepare_file_space(&g_launch,123)==FX_SUCCESS);
 assert(sd_reserve_at_sync(&g_reg)==FX_SUCCESS&&!allocate_calls);
 memcpy(g_reg.buffer,"ordinary CSV\r\n",14);g_reg.len=14;
 assert(sd_log_flush(&g_reg)==FX_SUCCESS);
 assert(!memcmp(saved,"ordinary CSV\r\n",14)&&g_sd_file.fx_file_current_file_size==14);
 assert(!g_reg.len&&!allocate_calls&&!g_sd_preallocation_attempts&&!g_sd_write_error_count);
 /* The write linked the file's first cluster: the FAT follows it to the card. */
 assert(fat_flushes==1);
 memcpy(g_reg.buffer,"more CSV\r\n",10);g_reg.len=10;
 assert(sd_log_flush(&g_reg)==FX_SUCCESS&&fat_flushes==1); /* same cluster: no flush */
 g_sd_file.fx_file_current_file_offset=32766U;memcpy(g_reg.buffer,"crosses\r\n",9);g_reg.len=9;
 assert(sd_log_flush(&g_reg)==FX_SUCCESS&&fat_flushes==2&&g_sd_file.fx_file_total_clusters==2);
 g_sd_file.fx_file_current_file_offset=65530U;fat_status=FX_IO_ERROR;memcpy(g_reg.buffer,"crosses\r\n",9);g_reg.len=9;
 assert(sd_log_flush(&g_reg)==FX_IO_ERROR&&g_reg.len==9&&g_reg.retry_active&&g_sd_write_error_count==1);
 fat_status=0;assert(sd_log_flush(&g_reg)==FX_SUCCESS&&fat_flushes==4&&!g_reg.links_pending);
 /* A backed-up raw queue defers the FAT; the next write takes it along. */
 g_sd_raw_records_enqueued_count=1000;g_sd_raw_records_written_count=0;
 g_sd_file.fx_file_current_file_offset=98300U;memcpy(g_reg.buffer,"crosses\r\n",9);g_reg.len=9;
 assert(sd_log_flush(&g_reg)==FX_SUCCESS&&fat_flushes==4&&g_reg.links_pending);
 g_sd_raw_records_written_count=1000;memcpy(g_reg.buffer,"next\r\n",6);g_reg.len=6;
 assert(sd_log_flush(&g_reg)==FX_SUCCESS&&fat_flushes==5&&!g_reg.links_pending);
 assert(sd_release_file_space(&g_sd_file)==FX_SUCCESS&&!release_calls);
}
"""
            off_binary=Path(tmp)/'ordinary'
            subprocess.run(['cc','-std=c11','-O1','-Wall','-Wextra','-Werror','-fsanitize=address,undefined',
                '-I',str(ROOT/'Core/Inc'),'-x','c','-','-o',str(off_binary)],input=off,text=True,check=True)
            subprocess.run([str(off_binary)],check=True)

