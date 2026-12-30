/* SEDS CoreLib LOG bound to this board at build time (SEDS_CORE_PORT_HEADER,
 * set in cmake/seds_corelib_fetch.cmake). CoreLib's log.c includes this
 * header; no seds_core_init() or run-time port is linked. The bindings are
 * exactly what telemetry.c's own error log used before it moved to CoreLib:
 *   router  g_router.r, made on first use by init_telemetry_router()
 *           (the board's lazy init; the router mutex is re-entrant)
 *   lock    telemetry_router_enter() / telemetry_router_leave()
 *   sink    printf to the board's stdout (print_telemetry_error)
 *   type    SEDS_DT_TELEMETRY_ERROR (SEDSnet's built-in type 0) */
#ifndef BOARD_CORELIB_PORT_H
#define BOARD_CORELIB_PORT_H

#ifndef TELEMETRY_ENABLED
#error "board_corelib_port.h binds CoreLib LOG to the telemetry router: TELEMETRY_ENABLED must be defined"
#endif

#include <stdio.h>

#include "sedsnet_config.h"
#include "telemetry.h"

extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);

#define SEDS_CORE_PORT_ROUTER() \
    (g_router.r != NULL ? g_router.r : (init_telemetry_router() == SEDS_OK ? g_router.r : NULL))
#define SEDS_CORE_PORT_ROUTER_IF_MADE() (g_router.r)
#define SEDS_CORE_PORT_LOCK() (telemetry_router_enter() != 0)
#define SEDS_CORE_PORT_UNLOCK() (telemetry_router_leave() != 0)
#define SEDS_CORE_PORT_SINK(text_, len_) ((void)printf("%.*s", (int)(len_), (text_)))
#define SEDS_CORE_LOG_ERROR_TYPE SEDS_DT_TELEMETRY_ERROR

#endif /* BOARD_CORELIB_PORT_H */
