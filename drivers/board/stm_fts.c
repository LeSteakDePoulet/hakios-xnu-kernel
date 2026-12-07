/*
 * STMicroelectronics FingerTip S (FTS5CU56A / stm,fts_touch) touch screen on I2C, driven by hand on two of the
 * SoC's pins (board/i2c_gpio.h), posting touches to /dev/hakios-touch (sys/board/input.h). Wired by touch-i2c { }
 * on a board that lists "touch-stm-fts".
 *
 * Boot arguments:
 *   touchscreen=1    power on (if analog-enable or RPMh supplies are named), identify, enable scan, poll touches
 *   touchscreen=-1   look only: inspect pins and read chip ID (0x22) and FW version (0x24) without writing
 *   touch_flip=N     bit 0 mirrors X, bit 1 mirrors Y
 *   stm_fts_trace=1  log the first 40 touch events
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/board/input.h>
#include <sys/systm.h>

#include "kernel.h"
#include "board.h"
#include "log.h"
#include "stm_fts_report.h"

static vm_offset_t tlmm, rsc, cmd_db;
static bool leaving, busy, on_bus, started;

HAKIOS_DEFINE_SAY(!__atomic_load_n(&leaving, __ATOMIC_SEQ_CST) && ml_get_interrupts_enabled())

#include "mmio.h"
#include "time.h"

#define wait_ms(ms)             hakios_wait_ms((ms), __atomic_load_n(&leaving, __ATOMIC_SEQ_CST))

static void __attribute__((unused))
stm_fts_wait_us(uint32_t us)
{
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		spin_us(us);
	} else {
		sleep_us(us);
	}
}

#define POLL_MS                 8
#define IDLE_LOOKS              15
#define LIFT_US                 250000
#define SUPPLY_SETTLE_MS        30
#define RESET_LOW_MS            10
#define RESET_WAIT_MS           100
#define IDENTITY_TRIES          8
#define IDENTITY_GAP_MS         50
#define IO_MILLIVOLTS           1800

/* ---- pins (TLMM) ------------------------------------------------------------------------------------- */

#define TLMM_PHYS               (hakios_board()->pins.tlmm)
#define HAKIOS_TLMM             tlmm
#include "tlmm.h"

#define WIRED                   (&hakios_board()->touch_i2c)
#define PIN_SDA                 ((unsigned)WIRED->sda)
#define PIN_SCL                 ((unsigned)WIRED->scl)
#define PIN_INT                 ((unsigned)WIRED->interrupt)
#define HAS_RESET               (WIRED->reset >= 0 && WIRED->reset != WIRED->analog_enable)
#define PIN_RESET               ((unsigned)WIRED->reset)
#define HAS_AVDD                (WIRED->analog_enable >= 0)
#define PIN_AVDD                ((unsigned)WIRED->analog_enable)
#define ADDRESS                 (WIRED->address)

static void
show_pin(unsigned pin, const char *what)
{
	uint32_t cfg = rd(GPIO_CFG(pin)), io = rd(GPIO_IO(pin));

	say("stm_fts: gpio%u (%s): function %u, pull %u, %u mA, %s, reads %u\n", pin, what, (cfg >> 2) & 15, cfg & 3,
	    (((cfg >> 6) & 7) + 1) * 2, (cfg & CFG_OUTPUT) ? (io & 2 ? "drives high" : "drives low") : "input", io & 1);
}

static void
show_pins(void)
{
	say("stm_fts: step 1: the pins as they were found\n");
	show_pin(PIN_SDA, "I2C data");
	show_pin(PIN_SCL, "I2C clock");
	show_pin(PIN_INT, "interrupt");
	if (HAS_RESET) {
		show_pin(PIN_RESET, "reset");
	}
	if (HAS_AVDD) {
		show_pin(PIN_AVDD, "analog supply's switch");
	}
}

/* ---- RPMh supplies ----------------------------------------------------------------------------------- */

#define CMD_DB_PHYS             (hakios_board()->rpmh.cmd_db)
#define CMD_DB_SIZE             (hakios_board()->rpmh.cmd_db_size)
#define RSC_PHYS                (hakios_board()->rpmh.rsc)
#define RSC_SIZE                0x10000UL
#define sleep_us stm_fts_wait_us
#include "rpmh.h"
#undef sleep_us

#define VRM_VOLTAGE             0
#define VRM_ENABLE              4
#define VRM_MODE                8
#define VRM_MODE_LDO_HPM        7

#include "cmd_db.h"

static uint32_t io_supply_at, analog_supply_at;

static uint32_t
rpmh_address(const char *name)
{
	const struct cmd_db_header *db = (const struct cmd_db_header *)cmd_db;

	if (db == NULL || rsc == 0 || !hakios_cmd_db_valid(db)) {
		return 0;
	}
	return hakios_cmd_db_address(db, CMD_DB_SIZE, name);
}

static bool
rpmh_write(const uint32_t *address, const uint32_t *data, unsigned count)
{
	bool locking = !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST);
	const char *problem;

	if (locking) {
		hakios_rpmh_lock();
	}
	problem = hakios_rpmh_send_rsc(rsc, hakios_board()->rpmh.tcs_offset, address, data, count);
	if (locking) {
		hakios_rpmh_unlock();
	}
	if (problem != NULL) {
		say("stm_fts: RPMh: %s\n", problem);
	}
	return problem == NULL;
}

static bool
supply_on(const char *name, uint32_t millivolts, uint32_t *asked)
{
	uint32_t base = rpmh_address(name);
	uint32_t address[3] = { base + VRM_VOLTAGE, base + VRM_ENABLE, base + VRM_MODE };
	uint32_t data[3] = { millivolts, 1, VRM_MODE_LDO_HPM };

	if (base == 0 || (base >> 16 & 0xf) != 4) {
		say("stm_fts: no RPMh regulator %s (address 0x%x)\n", name, base);
		return false;
	}
	*asked = base;
	return rpmh_write(address, data, 3);
}

static void
supply_off(uint32_t *asked)
{
	uint32_t address = *asked + VRM_ENABLE, off = 0;

	if (*asked == 0) {
		return;
	}
	*asked = 0;
	(void)rpmh_write(&address, &off, 1);
}

/* ---- I2C by hand ------------------------------------------------------------------------------------- */

#include "i2c_gpio.h"

static struct i2c_gpio i2c_bus;
static uint32_t bus_found_cfg[2], bus_found_io[2];
static bool bus_found;
static unsigned refusals_said;

static void
bus_record(void)
{
	if (__atomic_load_n(&bus_found, __ATOMIC_SEQ_CST)) {
		return;
	}
	bus_found_cfg[0] = rd(GPIO_CFG(i2c_bus.sda));
	bus_found_cfg[1] = rd(GPIO_CFG(i2c_bus.scl));
	bus_found_io[0] = rd(GPIO_IO(i2c_bus.sda));
	bus_found_io[1] = rd(GPIO_IO(i2c_bus.scl));
	__atomic_store_n(&bus_found, true, __ATOMIC_SEQ_CST);
}

static void
bus_give_back(void)
{
	for (unsigned i = 0; i < 2; i++) {
		i2c_bus.found_cfg[i] = bus_found_cfg[i];
		i2c_bus.found_io[i] = bus_found_io[i];
	}
	i2c_gpio_give_back(&i2c_bus);
	__atomic_store_n(&on_bus, false, __ATOMIC_SEQ_CST);
}

static bool
bus_take(void)
{
	bus_record();
	__atomic_store_n(&on_bus, true, __ATOMIC_SEQ_CST);
	if (i2c_gpio_take(&i2c_bus)) {
		return true;
	}
	bus_give_back();
	if (refusals_said++ < 4) {
		say("stm_fts: the I2C bus is not at rest (gpio%u reads %u, gpio%u reads %u)\n", PIN_SDA,
		    i2c_gpio_level(PIN_SDA), PIN_SCL, i2c_gpio_level(PIN_SCL));
	}
	return false;
}

static bool
i2c_write_bytes(const uint8_t *buf, unsigned len)
{
	bool ok = true;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	if (!i2c_gpio_write(&i2c_bus, (uint8_t)(ADDRESS << 1))) {
		ok = false;
	}
	for (unsigned i = 0; ok && i < len; i++) {
		if (!i2c_gpio_write(&i2c_bus, buf[i])) {
			ok = false;
		}
	}
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return ok;
}

static bool
i2c_read_reg(uint8_t reg, uint8_t *buf, unsigned len)
{
	bool ok = false;

	if (!bus_take()) {
		return false;
	}
	i2c_gpio_start(&i2c_bus);
	if (i2c_gpio_write(&i2c_bus, (uint8_t)(ADDRESS << 1)) && i2c_gpio_write(&i2c_bus, reg)) {
		i2c_gpio_start(&i2c_bus);
		if (i2c_gpio_write(&i2c_bus, (uint8_t)(ADDRESS << 1 | 1))) {
			ok = true;
			for (unsigned i = 0; i < len; i++) {
				buf[i] = i2c_gpio_read(&i2c_bus, i + 1 < len);
			}
		}
	}
	i2c_gpio_stop(&i2c_bus);
	bus_give_back();
	return ok;
}

/* ---- touches ----------------------------------------------------------------------------------------- */

static struct { bool down; uint32_t x, y; } contact[STM_FTS_CONTACTS];
static unsigned contacts = STM_FTS_CONTACTS;
static uint32_t panel_x, panel_y, flip, trace;
static struct { uint32_t looks, events, positions, failures; } seen;

static void
release_all(void)
{
	for (uint32_t id = 0; id < STM_FTS_CONTACTS; id++) {
		if (contact[id].down) {
			hakios_touch_post(HAKIOS_TOUCH_UP, id, contact[id].x, contact[id].y);
			contact[id].down = false;
		}
	}
}

static void
handle_event(const uint8_t ev[STM_FTS_EVENT_SIZE])
{
	struct stm_fts_coord c;
	uint32_t x, y;

	if (stm_fts_event_empty(ev)) {
		return;
	}
	if (!stm_fts_decode_coord(ev, contacts, panel_x, panel_y, &c)) {
		return;
	}
	seen.events++;
	if (c.action == STM_FTS_ACTION_RELEASE) {
		if (contact[c.tid].down) {
			hakios_touch_post(HAKIOS_TOUCH_UP, c.tid, contact[c.tid].x, contact[c.tid].y);
			contact[c.tid].down = false;
		}
		return;
	}
	x = (uint32_t)c.x * 65535 / panel_x;
	y = (uint32_t)c.y * 65535 / panel_y;
	if (flip & 1) {
		x = 65535 - x;
	}
	if (flip & 2) {
		y = 65535 - y;
	}
	if (!contact[c.tid].down) {
		if (trace && seen.positions < 40) {
			say("stm_fts: finger %u down at %u, %u (of %u x %u)\n", c.tid, c.x, c.y, panel_x, panel_y);
		}
		hakios_touch_post(HAKIOS_TOUCH_DOWN, c.tid, x, y);
	} else if (contact[c.tid].x != x || contact[c.tid].y != y) {
		hakios_touch_post(HAKIOS_TOUCH_MOVE, c.tid, x, y);
	}
	contact[c.tid].down = true;
	contact[c.tid].x = x;
	contact[c.tid].y = y;
	seen.positions++;
}

/* ---- power / bring-up -------------------------------------------------------------------------------- */

#define KEPT_PINS               3
static unsigned pin_number[KEPT_PINS];
static uint32_t pin_found_cfg[KEPT_PINS], pin_found_io[KEPT_PINS];
static unsigned pins_kept;
static bool powered, looking_only;

static void
pins_record(void)
{
	pins_kept = 0;
	pin_number[pins_kept++] = PIN_INT;
	if (HAS_RESET) {
		pin_number[pins_kept++] = PIN_RESET;
	}
	if (HAS_AVDD) {
		pin_number[pins_kept++] = PIN_AVDD;
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		pin_found_cfg[i] = rd(GPIO_CFG(pin_number[i]));
		pin_found_io[i] = rd(GPIO_IO(pin_number[i]));
	}
	__atomic_store_n(&powered, true, __ATOMIC_SEQ_CST);
}

static void
power_off(void)
{
	if (!__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		return;
	}
	if (WIRED->analog_supply != NULL) {
		supply_off(&analog_supply_at);
	}
	if (WIRED->io_supply != NULL) {
		supply_off(&io_supply_at);
	}
	for (unsigned i = 0; i < pins_kept; i++) {
		wr(GPIO_IO(pin_number[i]), pin_found_io[i] & 2);
		wr(GPIO_CFG(pin_number[i]), pin_found_cfg[i]);
	}
	__atomic_store_n(&powered, false, __ATOMIC_SEQ_CST);
	say("stm_fts: powered off, pins restored as found\n");
}

static bool
identify(unsigned tries)
{
	uint8_t id[5] = { 0 }, fw[9] = { 0 };
	bool ok = false;

	for (unsigned i = 0; i < tries && !ok && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); i++) {
		if (i != 0) {
			wait_ms(IDENTITY_GAP_MS);
		}
		if (i2c_read_reg(STM_FTS_READ_DEVICE_ID, id, sizeof(id)) && id[2] != 0x00 && id[2] != 0xff) {
			ok = true;
		}
	}
	if (!ok) {
		say("stm_fts: nobody answers at 0x%02x (last ID %02x %02x %02x %02x %02x)\n", ADDRESS,
		    id[0], id[1], id[2], id[3], id[4]);
		return false;
	}
	(void)i2c_read_reg(STM_FTS_READ_FW_VERSION, fw, sizeof(fw));
	say("stm_fts: chip at 0x%02x ID %02x %02x %02x %02x %02x, fw %02x%02x.%02x%02x\n", ADDRESS,
	    id[0], id[1], id[2], id[3], id[4], fw[0], fw[1], fw[2], fw[3]);
	return true;
}

static bool
start_sensing(void)
{
	static const uint8_t clear_cmd[1] = { STM_FTS_CMD_CLEAR_ALL };
	static const uint8_t touchtype_cmd[3] = { STM_FTS_CMD_TOUCHTYPE, 0x01, 0x00 };
	static const uint8_t scanmode_cmd[3] = { STM_FTS_CMD_SCANMODE, 0x00, 0x01 };

	if (!i2c_write_bytes(clear_cmd, sizeof(clear_cmd))) {
		say("stm_fts: clear-all-events command failed\n");
		return false;
	}
	wait_ms(10);
	(void)i2c_write_bytes(touchtype_cmd, sizeof(touchtype_cmd));
	wait_ms(10);
	if (!i2c_write_bytes(scanmode_cmd, sizeof(scanmode_cmd))) {
		say("stm_fts: scan-mode-on command failed\n");
		return false;
	}
	wait_ms(20);
	return true;
}

static bool
begin(void)
{
	__atomic_store_n(&busy, true, __ATOMIC_SEQ_CST);
	if (__atomic_load_n(&leaving, __ATOMIC_SEQ_CST)) {
		__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
		return false;
	}
	return true;
}

static void
done(void)
{
	__atomic_store_n(&busy, false, __ATOMIC_SEQ_CST);
}

static void
poll_once(unsigned tick)
{
	uint8_t ev[STM_FTS_EVENT_SIZE];
	bool pending = !gpio_get(PIN_INT);
	unsigned left;

	if (!pending && tick % IDLE_LOOKS != 0) {
		return;
	}
	seen.looks++;
	if (!i2c_read_reg(STM_FTS_READ_ONE_EVENT, ev, sizeof(ev))) {
		seen.failures++;
		return;
	}
	if (stm_fts_event_empty(ev)) {
		return;
	}
	handle_event(ev);
	left = stm_fts_left_events(ev);
	for (unsigned i = 0; i < left && !__atomic_load_n(&leaving, __ATOMIC_SEQ_CST); i++) {
		if (!i2c_read_reg(STM_FTS_READ_ONE_EVENT, ev, sizeof(ev))) {
			seen.failures++;
			break;
		}
		if (stm_fts_event_empty(ev)) {
			break;
		}
		handle_event(ev);
	}
}

static void
stm_fts_thread(__unused void *parameter, __unused wait_result_t result)
{
	bool supplied = WIRED->io_supply != NULL || WIRED->analog_supply != NULL;

	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (tlmm == 0) {
		say("stm_fts: the pins could not be mapped\n");
		thread_terminate(current_thread());
		return;
	}
	if (looking_only) {
		if (begin()) {
			show_pins();
			(void)identify(1);
			say("stm_fts: touchscreen=-1: nothing powered or written\n");
			done();
		}
		thread_terminate(current_thread());
		return;
	}
	if (supplied) {
		rsc = ml_io_map(RSC_PHYS, RSC_SIZE);
		cmd_db = ml_io_map_wcomb(CMD_DB_PHYS, CMD_DB_SIZE);
	}
	if (!begin()) {
		thread_terminate(current_thread());
		return;
	}
	show_pins();
	pins_record();
	gpio_configure(PIN_INT, 0, PULL_UP, 2, false);
	if (WIRED->io_supply != NULL && !supply_on(WIRED->io_supply, IO_MILLIVOLTS, &io_supply_at)) {
		power_off();
		done();
		thread_terminate(current_thread());
		return;
	}
	if (WIRED->analog_supply != NULL && !supply_on(WIRED->analog_supply, WIRED->analog_mv, &analog_supply_at)) {
		power_off();
		done();
		thread_terminate(current_thread());
		return;
	}
	if (HAS_AVDD) {
		gpio_output(PIN_AVDD, true, PULL_NONE, 2);
	}
	if (HAS_RESET) {
		gpio_output(PIN_RESET, false, PULL_NONE, 2);
		wait_ms(RESET_LOW_MS);
		gpio_set(PIN_RESET, true);
		wait_ms(RESET_WAIT_MS);
	} else {
		wait_ms(SUPPLY_SETTLE_MS);
	}
	if (!identify(IDENTITY_TRIES) || !start_sensing()) {
		say("stm_fts: touch screen unavailable\n");
		power_off();
		done();
		thread_terminate(current_thread());
		return;
	}
	done();
	say("stm_fts: touch screen ready, %u x %u, %u fingers (gpio%u/%u addr 0x%02x, irq gpio%u)\n",
	    panel_x, panel_y, contacts, PIN_SDA, PIN_SCL, ADDRESS, PIN_INT);
	for (unsigned tick = 1; begin(); tick++) {
		poll_once(tick);
		done();
		wait_ms(POLL_MS);
	}
	release_all();
	thread_terminate(current_thread());
}

void
hakios_stm_fts_init(void)
{
	const struct hakios_board *b = hakios_board();
	int32_t enabled = 0;
	thread_t thread;

	/* boot-arg touchscreen=1: STMicro FTS touch on I2C; touchscreen=-1: look only */
	if (!PE_parse_boot_argn("touchscreen", &enabled, sizeof(enabled)) || !enabled) {
		return;
	}
	looking_only = enabled == -1;
	if (b == NULL || b->pins.tlmm == 0) {
		say("stm_fts: disabled: no pins { } in SoC file\n");
		return;
	}
	if (WIRED->sda == WIRED->scl || WIRED->address == 0) {
		say("stm_fts: disabled: incomplete touch-i2c { } in board file\n");
		return;
	}
	contacts = WIRED->contacts;
	panel_x = WIRED->max_x;
	panel_y = WIRED->max_y;
	if (contacts == 0 || contacts > STM_FTS_CONTACTS || panel_x == 0 || panel_y == 0 ||
	    panel_x > STM_FTS_COORDINATE_MAX || panel_y > STM_FTS_COORDINATE_MAX) {
		say("stm_fts: disabled: invalid touch-i2c { } contacts/coordinates\n");
		return;
	}
	i2c_bus.sda = PIN_SDA;
	i2c_bus.scl = PIN_SCL;
	/*
	 * touch_flip=N: bit 0 mirrors X, bit 1 mirrors Y.
	 * stm_fts_trace=1: log the first 40 touches as the controller reports them.
	 */
	PE_parse_boot_argn("touch_flip", &flip, sizeof(flip));
	PE_parse_boot_argn("stm_fts_trace", &trace, sizeof(trace));
	__atomic_store_n(&started, true, __ATOMIC_SEQ_CST);
	if (kernel_thread_start(stm_fts_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	} else {
		__atomic_store_n(&started, false, __ATOMIC_SEQ_CST);
		say("stm_fts: cannot start touch thread\n");
	}
}

void
hakios_stm_fts_quiesce(void)
{
	unsigned clocks = 0;

	if (!__atomic_load_n(&started, __ATOMIC_SEQ_CST)) {
		return;
	}
	__atomic_store_n(&leaving, true, __ATOMIC_SEQ_CST);
	for (unsigned i = 0; i < 100 && __atomic_load_n(&busy, __ATOMIC_SEQ_CST); i++) {
		spin_us(1000);
	}
	if (tlmm == 0) {
		return;
	}
	if (__atomic_load_n(&on_bus, __ATOMIC_SEQ_CST)) {
		i2c_gpio_stop(&i2c_bus);
		bus_give_back();
		if (!i2c_gpio_level(PIN_SDA) || !i2c_gpio_level(PIN_SCL)) {
			(void)i2c_gpio_unwedge(&i2c_bus, &clocks);
			bus_give_back();
		}
	}
	if (__atomic_load_n(&powered, __ATOMIC_SEQ_CST)) {
		say("stm_fts: at the run's end: %u events in %u looks\n", seen.events, seen.looks);
	}
	power_off();
}
