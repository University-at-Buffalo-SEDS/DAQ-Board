#ifndef LAUNCHCORE_SHA256_LOCK_H
#define LAUNCHCORE_SHA256_LOCK_H
#include "tx_api.h"

/* Creates the mutex behind launchcore_sha256_lock()/unlock(), the lock hooks
 * of LaunchCore's STM32 HASH-peripheral SHA-256 backend. Call once from
 * App_ThreadX_Init, before any application thread starts a digest. */
UINT launchcore_sha256_lock_runtime_start(void);
#endif
