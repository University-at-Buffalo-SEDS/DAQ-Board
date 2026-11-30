/* Lock hooks for LaunchCore's STM32 HASH-peripheral SHA-256 backend
 * (bootloader/src/sha256_stm32_hal.c). The chip has one HASH peripheral and
 * the backend one static HAL handle: launchcore_sha256_init() takes
 * launchcore_sha256_lock() and launchcore_sha256_final() releases it, so a
 * digest owns the peripheral from init to final. Today only the telemetry
 * thread hashes (SEDSnet crypto); the mutex keeps a second user from
 * corrupting a digest in progress. Outside thread context (before the
 * scheduler starts, or in an ISR, neither of which starts a digest) and before
 * the mutex exists the hooks do nothing, as the backend's defaults would. */
#include "launchcore_sha256_lock.h"
#include "launchcore/sha256_stm32_hal.h"
#include "main.h"
#include <stdbool.h>

static TX_MUTEX sha256_mutex;
static volatile bool sha256_mutex_ready;

UINT launchcore_sha256_lock_runtime_start(void)
{
  if (sha256_mutex_ready) return TX_SUCCESS;
  if (__get_IPSR() != 0U) return TX_CALLER_ERROR;
  UINT status = tx_mutex_create(&sha256_mutex, "sha256", TX_INHERIT);
  if (status == TX_SUCCESS) sha256_mutex_ready = true;
  return status;
}

static bool in_thread(void)
{
  return sha256_mutex_ready && __get_IPSR() == 0U && tx_thread_identify() != TX_NULL;
}

void launchcore_sha256_lock(void)
{
  if (in_thread()) (void)tx_mutex_get(&sha256_mutex, TX_WAIT_FOREVER);
}

void launchcore_sha256_unlock(void)
{
  if (in_thread()) (void)tx_mutex_put(&sha256_mutex);
}
