/*
 * STMicroelectronics FingerTip S (FTS5CU56A / stm,fts_touch) I2C protocol definitions and 16-byte event decoder.
 * Used by drivers/board/stm_fts.c and host tests.
 *
 * Commands (1-byte register / opcode written to 7-bit I2C address, typically 0x49):
 *   0x10        FTS_CMD_SENSE_ON
 *   0x11        FTS_CMD_SENSE_OFF
 *   0x12        FTS_CMD_SW_RESET
 *   0x22        FTS_READ_DEVICE_ID   (5 bytes: [0..1] ASCII vendor, [2] ID0=0x48, [3] ID1=0x36, [4] rev)
 *   0x24        FTS_READ_FW_VERSION  (9 bytes)
 *   0x30        FTS_CMD_SET_GET_TOUCHTYPE (write 3 bytes: 0x30, lo, hi; bit 0 = normal touch)
 *   0x60        FTS_READ_ONE_EVENT   (16 bytes)
 *   0x61        FTS_READ_ALL_EVENT   (16 * left_event bytes)
 *   0x62        FTS_CMD_CLEAR_ALL_EVENT
 *   0xA0        FTS_CMD_SET_SCANMODE (write 3 bytes: 0xA0, 0x00, 0x01 for MS+SS normal scan)
 *
 * Coordinate event (16 bytes, little-endian bitfields):
 *   [0]  bits 1:0 = eid (0 = coordinate, 1 = status, 2 = gesture, 3 = vendor)
 *        bits 5:2 = tid (finger id, 0..9)
 *        bits 7:6 = tchsta (0 = none, 1 = press, 2 = move, 3 = release)
 *   [1]  x[11:4]
 *   [2]  y[11:4]
 *   [3]  bits 3:0 = y[3:0], bits 7:4 = x[3:0]
 *   [4]  major, [5] minor
 *   [6]  bits 5:0 = z, bits 7:6 = ttype[3:2]
 *   [7]  bits 4:0 = left_event (0..30), bit 5 = max_energy, bits 7:6 = ttype[1:0]
 */
#ifndef HAKIOS_STM_FTS_REPORT_H
#define HAKIOS_STM_FTS_REPORT_H

#include <stdbool.h>
#include <stdint.h>

#define STM_FTS_CONTACTS            10
#define STM_FTS_FIFO_MAX            31
#define STM_FTS_EVENT_SIZE          16
#define STM_FTS_COORDINATE_MAX      0xfff

#define STM_FTS_ID0_5C              0x48
#define STM_FTS_ID1_5C              0x36

#define STM_FTS_CMD_SENSE_ON        0x10
#define STM_FTS_CMD_SENSE_OFF       0x11
#define STM_FTS_CMD_SW_RESET        0x12
#define STM_FTS_READ_DEVICE_ID      0x22
#define STM_FTS_READ_FW_VERSION     0x24
#define STM_FTS_CMD_TOUCHTYPE       0x30
#define STM_FTS_READ_ONE_EVENT      0x60
#define STM_FTS_READ_ALL_EVENT      0x61
#define STM_FTS_CMD_CLEAR_ALL       0x62
#define STM_FTS_CMD_SCANMODE        0xA0

#define STM_FTS_EID_COORDINATE      0
#define STM_FTS_EID_STATUS          1
#define STM_FTS_EID_GESTURE         2
#define STM_FTS_EID_VENDOR          3

#define STM_FTS_ACTION_NONE         0
#define STM_FTS_ACTION_PRESS        1
#define STM_FTS_ACTION_MOVE         2
#define STM_FTS_ACTION_RELEASE      3

#define STM_FTS_TTYPE_NORMAL        0
#define STM_FTS_TTYPE_GLOVE         3
#define STM_FTS_TTYPE_PALM          5
#define STM_FTS_TTYPE_WET           6

struct stm_fts_coord {
	uint8_t tid;
	uint8_t action;
	uint8_t ttype;
	uint16_t x;
	uint16_t y;
};

static inline bool
stm_fts_event_empty(const uint8_t ev[STM_FTS_EVENT_SIZE])
{
	return (ev[0] == 0 && ev[1] == 0 && ev[2] == 0 && ev[3] == 0 && ev[7] == 0) ||
	       (ev[0] == 0xff && ev[1] == 0xff && ev[2] == 0xff && ev[3] == 0xff);
}

static inline uint8_t
stm_fts_left_events(const uint8_t ev[STM_FTS_EVENT_SIZE])
{
	uint8_t left = ev[7] & 0x1f;

	return left >= STM_FTS_FIFO_MAX ? (STM_FTS_FIFO_MAX - 1) : left;
}

static inline bool
stm_fts_decode_coord(const uint8_t ev[STM_FTS_EVENT_SIZE], unsigned contacts, uint32_t max_x, uint32_t max_y,
    struct stm_fts_coord *out)
{
	uint8_t eid = ev[0] & 0x03;
	uint8_t tid = (ev[0] >> 2) & 0x0f;
	uint8_t action = (ev[0] >> 6) & 0x03;
	uint8_t ttype = (uint8_t)(((ev[6] >> 6) << 2) | (ev[7] >> 6));
	uint16_t x = (uint16_t)(((uint16_t)ev[1] << 4) | (ev[3] >> 4));
	uint16_t y = (uint16_t)(((uint16_t)ev[2] << 4) | (ev[3] & 0x0f));

	if (eid != STM_FTS_EID_COORDINATE) {
		return false;
	}
	if (tid >= contacts || tid >= STM_FTS_CONTACTS) {
		return false;
	}
	if (action == STM_FTS_ACTION_NONE) {
		return false;
	}
	if (action != STM_FTS_ACTION_RELEASE && (x > max_x || y > max_y)) {
		return false;
	}
	if (ttype != STM_FTS_TTYPE_NORMAL && ttype != STM_FTS_TTYPE_GLOVE && ttype != STM_FTS_TTYPE_WET &&
	    ttype != STM_FTS_TTYPE_PALM) {
		return false;
	}
	out->tid = tid;
	out->action = action;
	out->ttype = ttype;
	out->x = x;
	out->y = y;
	return true;
}

#endif /* HAKIOS_STM_FTS_REPORT_H */
