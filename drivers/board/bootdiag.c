/*
 * HakiOS live framebuffer boot diagnostics (r8q / SM8250)
 *
 * Renders a UniXNU-style color-coded diagnostics dashboard directly onto the
 * UEFI GOP linear framebuffer (PE_state.video.v_baseAddr) before SpringBoard
 * takes over, so you can immediately see which hardware drivers and iOS daemons
 * are up, waiting, or failing.
 *
 * Boot-args:
 *   bootdiag=1  show live diagnostics until first backboardd/SpringBoard present
 *   bootdiag=2  keep diagnostics pinned on screen continuously
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <sys/proc.h>
#include <sys/systm.h>

#include "bootdiag.h"

extern void IOSleep(unsigned int milliseconds);
extern void thread_set_thread_name(thread_t thread, const char *name);
extern kern_return_t thread_terminate(thread_t thread);
extern uint64_t max_mem;

/* BGRA8888 colors (little-endian 0xAARRGGBB) */
#define COL_BG       0xFF0A0D12u
#define COL_HEADER   0xFFF0F6FCu
#define COL_WHITE    0xFFE6EDF3u
#define COL_DIM      0xFF8B949Eu
#define COL_GREEN    0xFF30D158u
#define COL_YELLOW   0xFFFFD60Au
#define COL_AMBER    0xFFFF9F0Au
#define COL_RED      0xFFFF453Au
#define COL_CYAN     0xFF56D4DDu
#define COL_MAGENTA  0xFFD264FFu
#define COL_BLUE     0xFF0A84FFu
#define COL_RULE     0xFF30363Du

/* Compact 5x7 uppercase+lowercase+digits+punct bitmap font (ASCII 32..126), rendered at 2x scale (12x16 cell) */
static const uint8_t font5x7[95][5] = {
	{0x00,0x00,0x00,0x00,0x00}, /* ' ' */
	{0x00,0x00,0x5F,0x00,0x00}, /* '!' */
	{0x00,0x07,0x00,0x07,0x00}, /* '"' */
	{0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
	{0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
	{0x23,0x13,0x08,0x64,0x62}, /* '%' */
	{0x36,0x49,0x55,0x22,0x50}, /* '&' */
	{0x00,0x05,0x03,0x00,0x00}, /* ''' */
	{0x00,0x1C,0x22,0x41,0x00}, /* '(' */
	{0x00,0x41,0x22,0x1C,0x00}, /* ')' */
	{0x14,0x08,0x3E,0x08,0x14}, /* '*' */
	{0x08,0x08,0x3E,0x08,0x08}, /* '+' */
	{0x00,0x50,0x30,0x00,0x00}, /* ',' */
	{0x08,0x08,0x08,0x08,0x08}, /* '-' */
	{0x00,0x60,0x60,0x00,0x00}, /* '.' */
	{0x20,0x10,0x08,0x04,0x02}, /* '/' */
	{0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
	{0x00,0x42,0x7F,0x40,0x00}, /* '1' */
	{0x42,0x61,0x51,0x49,0x46}, /* '2' */
	{0x21,0x41,0x45,0x4B,0x31}, /* '3' */
	{0x18,0x14,0x12,0x7F,0x10}, /* '4' */
	{0x27,0x45,0x45,0x45,0x39}, /* '5' */
	{0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
	{0x01,0x71,0x09,0x05,0x03}, /* '7' */
	{0x36,0x49,0x49,0x49,0x36}, /* '8' */
	{0x06,0x49,0x49,0x29,0x1E}, /* '9' */
	{0x00,0x36,0x36,0x00,0x00}, /* ':' */
	{0x00,0x56,0x36,0x00,0x00}, /* ';' */
	{0x08,0x14,0x22,0x41,0x00}, /* '<' */
	{0x14,0x14,0x14,0x14,0x14}, /* '=' */
	{0x00,0x41,0x22,0x14,0x08}, /* '>' */
	{0x02,0x01,0x51,0x09,0x06}, /* '?' */
	{0x32,0x49,0x79,0x41,0x3E}, /* '@' */
	{0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
	{0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
	{0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
	{0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
	{0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
	{0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
	{0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
	{0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
	{0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
	{0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
	{0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
	{0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
	{0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
	{0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
	{0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
	{0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
	{0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
	{0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
	{0x46,0x49,0x49,0x49,0x31}, /* 'S' */
	{0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
	{0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
	{0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
	{0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
	{0x63,0x14,0x08,0x14,0x63}, /* 'X' */
	{0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
	{0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
	{0x00,0x7F,0x41,0x41,0x00}, /* '[' */
	{0x02,0x04,0x08,0x10,0x20}, /* '\' */
	{0x00,0x41,0x41,0x7F,0x00}, /* ']' */
	{0x04,0x02,0x01,0x02,0x04}, /* '^' */
	{0x40,0x40,0x40,0x40,0x40}, /* '_' */
	{0x00,0x01,0x02,0x04,0x00}, /* '`' */
	{0x20,0x54,0x54,0x54,0x78}, /* 'a' */
	{0x7F,0x48,0x44,0x44,0x38}, /* 'b' */
	{0x38,0x44,0x44,0x44,0x20}, /* 'c' */
	{0x38,0x44,0x44,0x48,0x7F}, /* 'd' */
	{0x38,0x54,0x54,0x54,0x18}, /* 'e' */
	{0x08,0x7E,0x09,0x01,0x02}, /* 'f' */
	{0x0C,0x52,0x52,0x52,0x3E}, /* 'g' */
	{0x7F,0x08,0x04,0x04,0x78}, /* 'h' */
	{0x00,0x44,0x7D,0x40,0x00}, /* 'i' */
	{0x20,0x40,0x44,0x3D,0x00}, /* 'j' */
	{0x7F,0x10,0x28,0x44,0x00}, /* 'k' */
	{0x00,0x41,0x7F,0x40,0x00}, /* 'l' */
	{0x7C,0x04,0x18,0x04,0x78}, /* 'm' */
	{0x7C,0x08,0x04,0x04,0x78}, /* 'n' */
	{0x38,0x44,0x44,0x44,0x38}, /* 'o' */
	{0x7C,0x14,0x14,0x14,0x08}, /* 'p' */
	{0x08,0x14,0x14,0x18,0x7C}, /* 'q' */
	{0x7C,0x08,0x04,0x04,0x08}, /* 'r' */
	{0x48,0x54,0x54,0x54,0x20}, /* 's' */
	{0x04,0x3F,0x44,0x40,0x20}, /* 't' */
	{0x3C,0x40,0x40,0x20,0x7C}, /* 'u' */
	{0x1C,0x20,0x40,0x20,0x1C}, /* 'v' */
	{0x3C,0x40,0x30,0x40,0x3C}, /* 'w' */
	{0x44,0x28,0x10,0x28,0x44}, /* 'x' */
	{0x0C,0x50,0x50,0x50,0x3C}, /* 'y' */
	{0x44,0x64,0x54,0x4C,0x44}, /* 'z' */
	{0x00,0x08,0x36,0x41,0x00}, /* '{' */
	{0x00,0x00,0x7F,0x00,0x00}, /* '|' */
	{0x00,0x41,0x36,0x08,0x00}, /* '}' */
	{0x10,0x08,0x08,0x10,0x08}, /* '~' */
};

#define MAX_SUBSYS  16
#define MAX_EVENTS  14
#define LINE_MAX    96

struct diag_slot {
	char name[16];
	bootdiag_state_t state;
	char detail[LINE_MAX];
	uint64_t updated_sec;
};

static struct diag_slot g_slots[MAX_SUBSYS];
static unsigned g_slot_count = 0;

static char g_events[MAX_EVENTS][LINE_MAX];
static unsigned g_event_head = 0;
static unsigned g_event_count = 0;

static int g_bootdiag_mode = 0;
static volatile bool g_presented = false;
static volatile bool g_running = false;
static uint64_t g_boot_ns = 0;

static uint64_t
uptime_sec(void)
{
	uint64_t now_abs = mach_absolute_time();
	uint64_t now_ns = 0;
	absolutetime_to_nanoseconds(now_abs, &now_ns);
	if (g_boot_ns == 0) g_boot_ns = now_ns;
	return (now_ns - g_boot_ns) / 1000000000ULL;
}

static struct diag_slot *
find_or_add_slot(const char *subsys)
{
	for (unsigned i = 0; i < g_slot_count; i++) {
		if (strncmp(g_slots[i].name, subsys, sizeof(g_slots[i].name)) == 0) {
			return &g_slots[i];
		}
	}
	if (g_slot_count >= MAX_SUBSYS) {
		return NULL;
	}
	struct diag_slot *s = &g_slots[g_slot_count++];
	strlcpy(s->name, subsys, sizeof(s->name));
	s->state = BOOTDIAG_UNKNOWN;
	s->detail[0] = '\0';
	return s;
}

void
hakios_bootdiag_report(const char *subsys, bootdiag_state_t state, const char *fmt, ...)
{
	if (subsys == NULL) return;
	struct diag_slot *s = find_or_add_slot(subsys);
	if (s == NULL) return;
	s->state = state;
	s->updated_sec = uptime_sec();
	if (fmt != NULL) {
		va_list ap;
		va_start(ap, fmt);
		vsnprintf(s->detail, sizeof(s->detail), fmt, ap);
		va_end(ap);
	}
}

void
hakios_bootdiag_log(const char *fmt, ...)
{
	if (fmt == NULL) return;
	char buf[LINE_MAX];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);

	snprintf(g_events[g_event_head], LINE_MAX, "[%3llus] %s",
	    (unsigned long long)uptime_sec(), buf);
	g_event_head = (g_event_head + 1) % MAX_EVENTS;
	if (g_event_count < MAX_EVENTS) g_event_count++;
}

void
hakios_bootdiag_notify_present(void)
{
	g_presented = true;
}

bool
hakios_bootdiag_active(void)
{
	return g_running && (g_bootdiag_mode == 2 || !g_presented);
}

/* --- Direct BGRA8888 framebuffer drawing (2x scale: 12x18 pixel cells) --- */
static void
fb_fill_rect(uint8_t *base, uint32_t stride, uint32_t fb_w, uint32_t fb_h,
    uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t color)
{
	if (x >= fb_w || y >= fb_h) return;
	if (x + w > fb_w) w = fb_w - x;
	if (y + h > fb_h) h = fb_h - y;
	for (uint32_t row = 0; row < h; row++) {
		uint32_t *dst = (uint32_t *)(base + (size_t)(y + row) * stride) + x;
		for (uint32_t col = 0; col < w; col++) {
			dst[col] = color;
		}
	}
}

static void
fb_draw_char(uint8_t *base, uint32_t stride, uint32_t fb_w, uint32_t fb_h,
    uint32_t x, uint32_t y, char ch, uint32_t fg, uint32_t bg)
{
	unsigned idx = (ch >= 32 && ch <= 126) ? (unsigned)(ch - 32) : 0;
	const uint8_t *glyph = font5x7[idx];
	if (x + 12 > fb_w || y + 16 > fb_h) return;

	for (uint32_t gy = 0; gy < 7; gy++) {
		uint32_t *r0 = (uint32_t *)(base + (size_t)(y + gy * 2) * stride) + x;
		uint32_t *r1 = (uint32_t *)(base + (size_t)(y + gy * 2 + 1) * stride) + x;
		for (uint32_t gx = 0; gx < 5; gx++) {
			uint32_t c = (glyph[gx] & (1u << gy)) ? fg : bg;
			r0[gx * 2]     = c;
			r0[gx * 2 + 1] = c;
			r1[gx * 2]     = c;
			r1[gx * 2 + 1] = c;
		}
		r0[10] = bg; r0[11] = bg;
		r1[10] = bg; r1[11] = bg;
	}
	uint32_t *b0 = (uint32_t *)(base + (size_t)(y + 14) * stride) + x;
	uint32_t *b1 = (uint32_t *)(base + (size_t)(y + 15) * stride) + x;
	for (uint32_t k = 0; k < 12; k++) { b0[k] = bg; b1[k] = bg; }
}

static void
fb_draw_line(uint8_t *base, uint32_t stride, uint32_t fb_w, uint32_t fb_h,
    uint32_t row_idx, uint32_t fg, const char *text)
{
	uint32_t x = 24;
	uint32_t y = 64 + row_idx * 20;
	if (y + 18 >= fb_h) return;
	uint32_t max_chars = (fb_w - 48) / 12;
	uint32_t i = 0;
	while (text[i] != '\0' && i < max_chars) {
		fb_draw_char(base, stride, fb_w, fb_h, x + i * 12, y, text[i], fg, COL_BG);
		i++;
	}
	while (i < max_chars) {
		fb_draw_char(base, stride, fb_w, fb_h, x + i * 12, y, ' ', fg, COL_BG);
		i++;
	}
}

/* Probe key iOS daemons by name using proc_find / proc_list */
static pid_t
find_daemon_pid(const char *name)
{
	for (int pid = 1; pid <= 300; pid++) {
		proc_t p = proc_find(pid);
		if (p != PROC_NULL) {
			char comm[32];
			proc_name(pid, comm, sizeof(comm));
			proc_rele(p);
			if (strncmp(comm, name, sizeof(comm)) == 0) {
				return (pid_t)pid;
			}
		}
	}
	return -1;
}

static void
seed_bootarg_defaults(void)
{
	int v = 0;
	char root_arg[32] = "default";
	(void)PE_parse_boot_argn("root_apfs", root_arg, sizeof(root_arg));
	hakios_bootdiag_report("UFS", PE_parse_boot_argn("ufs", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "ufs=%d root_apfs=%s", v, root_arg);

	v = 0;
	hakios_bootdiag_report("GPU", PE_parse_boot_argn("gpu", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "Adreno 650 (0x06050002) gpu=%d", v);

	v = 0;
	hakios_bootdiag_report("TOUCH", PE_parse_boot_argn("touchscreen", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "stm_fts (I2C 0x49) touchscreen=%d", v);

	v = 0;
	hakios_bootdiag_report("BUTTONS", PE_parse_boot_argn("buttons", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "PM8150/PM8150L buttons=%d", v);

	v = 0;
	hakios_bootdiag_report("BATTERY", PE_parse_boot_argn("battery", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "MAX77705 (0x36/0x69) battery=%d", v);

	v = 0;
	hakios_bootdiag_report("WIFI", PE_parse_boot_argn("wifi", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_WARN,
	    "QCA6390 PCIe0 ath11k wifi=%d", v);

	v = 0;
	hakios_bootdiag_report("AUDIO", PE_parse_boot_argn("sound", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_UNKNOWN,
	    "ADSP + CS35L41 (0x40/0x41) sound=%d", v);

	v = 0;
	hakios_bootdiag_report("HAPTICS", PE_parse_boot_argn("haptic", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_UNKNOWN,
	    "MAX77705 LRA + GCC_GP2 haptic=%d", v);

	v = 0;
	hakios_bootdiag_report("BT", PE_parse_boot_argn("bt", &v, sizeof(v)) && v > 0 ? BOOTDIAG_INIT : BOOTDIAG_UNKNOWN,
	    "QCA6390 UART6 bt=%d", v);

	v = 0;
	hakios_bootdiag_report("THERMAL", PE_parse_boot_argn("thermal", &v, sizeof(v)) && v > 0 ? BOOTDIAG_OK : BOOTDIAG_UNKNOWN,
	    "SM8250 TSENS thermal=%d", v);
}

static uint32_t
color_for_state(bootdiag_state_t st)
{
	switch (st) {
	case BOOTDIAG_OK:   return COL_GREEN;
	case BOOTDIAG_INIT: return COL_YELLOW;
	case BOOTDIAG_WARN: return COL_AMBER;
	case BOOTDIAG_FAIL: return COL_RED;
	default:            return COL_DIM;
	}
}

static const char *
tag_for_state(bootdiag_state_t st)
{
	switch (st) {
	case BOOTDIAG_OK:   return " OK ";
	case BOOTDIAG_INIT: return "INIT";
	case BOOTDIAG_WARN: return "WARN";
	case BOOTDIAG_FAIL: return "FAIL";
	default:            return " -- ";
	}
}

static void
render_frame(uint8_t *base, uint32_t stride, uint32_t w, uint32_t h)
{
	char line[128];
	uint32_t row = 0;
	uint64_t up = uptime_sec();

	uint64_t ttbr0 = 0, ttbr1 = 0, sctlr = 0;
	__asm__ volatile ("mrs %0, ttbr0_el1" : "=r"(ttbr0));
	__asm__ volatile ("mrs %0, ttbr1_el1" : "=r"(ttbr1));
	__asm__ volatile ("mrs %0, sctlr_el1" : "=r"(sctlr));

	snprintf(line, sizeof(line), "HakiOS Boot Diagnostics (Galaxy S20 FE / r8q / SM8250)  bootdiag=%d", g_bootdiag_mode);
	fb_draw_line(base, stride, w, h, row++, COL_HEADER, line);

	snprintf(line, sizeof(line), "uptime=%llus  fb=%ux%ux32  mem=%lluMiB  present=%d",
	    (unsigned long long)up, w, h, (unsigned long long)(max_mem >> 20), g_presented ? 1 : 0);
	fb_draw_line(base, stride, w, h, row++, COL_WHITE, line);

	snprintf(line, sizeof(line), "TTBR0=%016llx  TTBR1=%016llx  SCTLR=%08llx",
	    (unsigned long long)ttbr0, (unsigned long long)ttbr1, (unsigned long long)(sctlr & 0xFFFFFFFFULL));
	fb_draw_line(base, stride, w, h, row++, COL_DIM, line);

	fb_draw_line(base, stride, w, h, row++, COL_RULE,
	    "--------------------------------------------------------------------------------");
	fb_draw_line(base, stride, w, h, row++, COL_BLUE, "HARDWARE SUBSYSTEMS");

	for (unsigned i = 0; i < g_slot_count; i++) {
		struct diag_slot *s = &g_slots[i];
		uint32_t col = (strncmp(s->name, "GPU", 3) == 0 && s->state == BOOTDIAG_OK)
		    ? COL_MAGENTA : color_for_state(s->state);
		snprintf(line, sizeof(line), "[%s] %-9s %s", tag_for_state(s->state), s->name, s->detail);
		fb_draw_line(base, stride, w, h, row++, col, line);
	}

	fb_draw_line(base, stride, w, h, row++, COL_RULE,
	    "--------------------------------------------------------------------------------");
	fb_draw_line(base, stride, w, h, row++, COL_CYAN, "IOS USERSPACE DAEMONS");

	static const char *const daemons[] = {
		"launchd", "backboardd", "SpringBoard", "runningboardd",
		"lsd", "containermanagerd", "wifid", "mediaserverd", "bluetoothd"
	};
	for (unsigned i = 0; i < sizeof(daemons) / sizeof(daemons[0]); i++) {
		pid_t pid = find_daemon_pid(daemons[i]);
		if (pid > 0) {
			snprintf(line, sizeof(line), "[ UP ] %-18s pid=%d", daemons[i], (int)pid);
			fb_draw_line(base, stride, w, h, row++, COL_CYAN, line);
		} else {
			snprintf(line, sizeof(line), "[ .. ] %-18s waiting", daemons[i]);
			fb_draw_line(base, stride, w, h, row++, COL_DIM, line);
		}
	}

	fb_draw_line(base, stride, w, h, row++, COL_RULE,
	    "--------------------------------------------------------------------------------");
	fb_draw_line(base, stride, w, h, row++, COL_YELLOW, "RECENT BOOT EVENTS");

	unsigned start = (g_event_count < MAX_EVENTS) ? 0 : g_event_head;
	for (unsigned i = 0; i < g_event_count; i++) {
		unsigned idx = (start + i) % MAX_EVENTS;
		fb_draw_line(base, stride, w, h, row++, COL_WHITE, g_events[idx]);
	}
}

static void
bootdiag_thread(__unused void *param, __unused wait_result_t result)
{
	thread_set_thread_name(current_thread(), "hakios.bootdiag");
	uint8_t *base = (uint8_t *)PE_state.video.v_baseAddr;
	uint32_t stride = (uint32_t)PE_state.video.v_rowBytes;
	uint32_t w = (uint32_t)PE_state.video.v_width;
	uint32_t h = (uint32_t)PE_state.video.v_height;

	if (base == NULL || w < 320 || h < 480 || PE_state.video.v_depth != 32) {
		g_running = false;
		thread_terminate(current_thread());
		return;
	}

	fb_fill_rect(base, stride, w, h, 0, 0, w, h, COL_BG);
	hakios_bootdiag_log("bootdiag started (%ux%u, mode=%d)", w, h, g_bootdiag_mode);

	while (hakios_bootdiag_active()) {
		render_frame(base, stride, w, h);
		IOSleep(250);
	}

	g_running = false;
	thread_terminate(current_thread());
}

void
hakios_bootdiag_init(void)
{
	int mode = 0;
	if (!PE_parse_boot_argn("bootdiag", &mode, sizeof(mode)) || mode <= 0) {
		return;
	}
	g_bootdiag_mode = mode;
	g_running = true;
	seed_bootarg_defaults();

	thread_t th = THREAD_NULL;
	if (kernel_thread_start(bootdiag_thread, NULL, &th) == KERN_SUCCESS) {
		thread_deallocate(th);
	}
}
