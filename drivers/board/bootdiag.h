/*
 * Live framebuffer boot diagnostics overlay for HakiOS (r8q / SM8250, iOS 27).
 * Controlled by boot-arg:
 *   bootdiag=0 (default): disabled (clean Apple logo boot)
 *   bootdiag=1: live color-coded diagnostics until SpringBoard/backboardd presents
 *   bootdiag=2: live diagnostics pinned on screen continuously (debug mode)
 */
#ifndef _HAKIOS_BOOTDIAG_H
#define _HAKIOS_BOOTDIAG_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
	BOOTDIAG_UNKNOWN = 0,
	BOOTDIAG_INIT    = 1,
	BOOTDIAG_OK      = 2,
	BOOTDIAG_WARN    = 3,
	BOOTDIAG_FAIL    = 4,
} bootdiag_state_t;

void hakios_bootdiag_init(void);
void hakios_bootdiag_report(const char *subsys, bootdiag_state_t state, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
void hakios_bootdiag_log(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));
void hakios_bootdiag_notify_present(void);
bool hakios_bootdiag_active(void);

#endif /* _HAKIOS_BOOTDIAG_H */
