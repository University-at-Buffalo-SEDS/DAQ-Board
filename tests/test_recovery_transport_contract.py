"""Actual receiver/strict journal/cache owner; output flags remain metadata-only."""
from pathlib import Path
import os,subprocess,tempfile,unittest
from native_sdk import configured_dependency_source
from corelib_src import corelib_include
ROOT=Path(__file__).resolve().parents[1]
class RecoveryTransportTests(unittest.TestCase):
 def test_actual_shared_transport_floor_and_result_mapping(self):
  with tempfile.TemporaryDirectory(prefix='strict-recovery-contract-')as temp:
   p=Path(temp);fixture=ROOT/'tests/fixtures/recovery_wire';sdk=Path(os.environ['SEDSNET_TEST_SOURCE']);lc=configured_dependency_source(ROOT,'sedslaunchcore','SDK_FREE_LAUNCHCORE_SOURCE');exe=p/'proof'
   assert 'launchcore_persist_get_strict' in (lc/'bootloader/include/launchcore/persist.h').read_text()
   names=['board_recovery_wire.c','board_recovery_boot.c','board_recovery_transport.c','flight_state_cache.c','persistent_store.c','board_recovery_query.c','board_recovery_floor.c','board_commissioning.c','ota_stream.c']
   subprocess.run(['cc','-DEXPECTED_CAP=32','-DTELEMETRY_ENABLED=1','-std=c11','-Wall','-Wextra','-Werror','-Wno-attributes','-fsanitize=address,undefined','-I'+str(fixture),'-I'+str(ROOT/'Core/Inc'),'-I'+str(corelib_include()),'-I'+str(ROOT/'Bootloader'),'-I'+str(sdk/'C-Headers'),'-I'+str(lc/'bootloader/include'),'-I'+str(lc/'update_lib/include'),*[str(ROOT/'Core/Src'/name)for name in names],str(lc / 'bootloader/src/storage.c'),str(lc/'bootloader/src/persist.c'),str(lc/'bootloader/src/crc32.c'),str(fixture/'harness.c'),'-o',str(exe)],check=True)
   for case in ['corrupt_boot','deleted_identity','deleted_floor','io','pending','stale','query_fault','authority','duplicate','unsupported_idle','virgin','floor','ota_normal']:
    with self.subTest(case=case):subprocess.run([str(exe),case],check=True)
