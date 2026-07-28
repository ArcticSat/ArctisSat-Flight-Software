/*
 * mram_layout.h
 *
 * Defines the fixed address map for the MR2xH40 MRAM (MRAM_INSTANCE_0).
 *
 * Chip: MR2xH40 — 4 Mbit = 512 KB, byte-addressable, no erase needed,
 *       unlimited write endurance, non-volatile, radiation-tolerant.
 * Address range: 0x00000 – 0x7FFFF (MAX_MRAM_ADDRESS)
 *
 * Layout
 * ──────
 *  0x00000 – 0x0001F  (  32 B)  Magic / version word + CRC
 *  0x00020 – 0x0002F  (  16 B)  Boot count (uint32_t × 4 for redundancy)
 *  0x00030 – 0x00032  (   3 B)  ScStatus_t (deployment, detumble, reboot reason)
 *  0x00033 – 0x0003F  (  13 B)  Reserved / padding
 *  0x00040 – 0x0023F  ( 512 B)  Error log ring buffer (caughtError_t records)
 *  0x00240 – 0x0024F  (  16 B)  Telemetry file write-pointer table (6 × uint16_t)
 *  0x00250 – 0x0044F  ( 512 B)  ADCS attitude state (gyro bias, mag cal, eclipse)
 *  0x00450 – 0x0084F  (1024 B)  Time-tagged task schedule staging area
 *  0x00850 – 0x0884F  (8192 B)  Downlink read staging buffer (stack offload)
 *  0x08850 – 0x7FFFF  (~490 KB) General purpose / future use
 *
 * Usage rules
 * ───────────
 *  1. All writes go through mram_write() / mram_read() (wrappers below) which
 *     call mr2xh40_write/read on mram_instances[MRAM_INSTANCE_0].
 *  2. Never store data that changes faster than ~1 Hz here — MRAM is fast but
 *     SPI bandwidth is shared with ADCS and Flash.
 *  3. The downlink staging buffer (MRAM_DOWNLINK_BUF) is used by downlinkTelem()
 *     instead of a large stack-allocated buffer.
 *
 * History
 * 2026-07-28 by Brendan – Created.
 */

#ifndef MRAM_LAYOUT_H_
#define MRAM_LAYOUT_H_

#include <stdint.h>
#include <stddef.h>
#include "drivers/device/memory/mram.h"   /* mram_instances, MRAMInstanceIndex_t */

//------------------------------------------------------------------------------
// ADDRESS MAP
//------------------------------------------------------------------------------

/* Magic word written at boot to detect first-time initialisation */
#define MRAM_MAGIC_ADDR             0x00000u
#define MRAM_MAGIC_LEN              4u
#define MRAM_MAGIC_VALUE            0xA5C3A5C3u

/* CRC-16 of the ScStatus region, stored immediately after the magic */
#define MRAM_CRC_ADDR               0x00004u
#define MRAM_CRC_LEN                2u

/* Boot count — stored as a uint32_t */
#define MRAM_BOOT_COUNT_ADDR        0x00020u
#define MRAM_BOOT_COUNT_LEN         4u

/* Spacecraft status (ScStatus_t — 3 bytes) */
#define MRAM_SC_STATUS_ADDR         0x00030u
#define MRAM_SC_STATUS_LEN          3u        /* sizeof(ScStatus_t) */

/* Error log ring buffer — 16 records × 32 bytes each = 512 bytes */
#define MRAM_ERROR_LOG_ADDR         0x00040u
#define MRAM_ERROR_LOG_LEN          512u
#define MRAM_ERROR_LOG_RECORD_SIZE  32u
#define MRAM_ERROR_LOG_NUM_RECORDS  (MRAM_ERROR_LOG_LEN / MRAM_ERROR_LOG_RECORD_SIZE)

/* Error log write index (uint8_t, 0–15) */
#define MRAM_ERROR_LOG_IDX_ADDR     0x00240u
#define MRAM_ERROR_LOG_IDX_LEN      1u

/* Telemetry file write-pointer table — 6 × uint32_t = 24 bytes */
#define MRAM_TELEM_PTRS_ADDR        0x00250u
#define MRAM_TELEM_PTRS_LEN         24u       /* 6 files × 4 bytes */

/* ADCS attitude state — gyro bias (3×float) + mag cal (3×float) + eclipse (uint32_t) */
#define MRAM_ADCS_STATE_ADDR        0x00450u
#define MRAM_ADCS_STATE_LEN         512u

/* Time-tagged task schedule staging area */
#define MRAM_TTT_SCHEDULE_ADDR      0x00850u
#define MRAM_TTT_SCHEDULE_LEN       1024u

/* Downlink read staging buffer — used by downlinkTelem() instead of stack */
#define MRAM_DOWNLINK_BUF_ADDR      0x00C50u
#define MRAM_DOWNLINK_BUF_LEN       8192u     /* 8 KB — enough for one full telem file read */

/* General purpose / future use starts here */
#define MRAM_GENERAL_ADDR           0x02C50u

//------------------------------------------------------------------------------
// CONVENIENCE WRAPPERS
//
//  These inline wrappers call the mr2xh40 driver on MRAM_INSTANCE_0 so callers
//  don't need to pass the instance pointer everywhere.
//------------------------------------------------------------------------------

static inline void mram_write(uint32_t addr, uint8_t *data, size_t len)
{
    mr2xh40_write(&mram_instances[MRAM_INSTANCE_0], addr, data, len);
}

static inline void mram_read(uint32_t addr, uint8_t *buf, size_t len)
{
    mr2xh40_read(&mram_instances[MRAM_INSTANCE_0], addr, buf, len);
}

//------------------------------------------------------------------------------
// TYPED HELPERS
//------------------------------------------------------------------------------

static inline void mram_write_u32(uint32_t addr, uint32_t val)
{
    mram_write(addr, (uint8_t *)&val, sizeof(val));
}

static inline uint32_t mram_read_u32(uint32_t addr)
{
    uint32_t val = 0;
    mram_read(addr, (uint8_t *)&val, sizeof(val));
    return val;
}

static inline void mram_write_u8(uint32_t addr, uint8_t val)
{
    mram_write(addr, &val, sizeof(val));
}

static inline uint8_t mram_read_u8(uint32_t addr)
{
    uint8_t val = 0;
    mram_read(addr, &val, sizeof(val));
    return val;
}

#endif /* MRAM_LAYOUT_H_ */
