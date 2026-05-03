/*
 * sensorSlave.h
 *
 *  Created on: Apr 15, 2026
 *      Author: DELL
 *
 *  Rev 2: ping-pong buffer, on-request mode, timer decoupled from STREAM_EN
 */

#ifndef INC_SENSORSLAVE_H_
#define INC_SENSORSLAVE_H_

#include <stdint.h>
#include <string.h>
#include <stdbool.h>

/* ── Slave I2C address ────────────────────────────────────────────── */
#define SLAVE_ADDR      0x48
#define REG_MAP_SIZE    32
#define WHO_AM_I_VAL    0xAB

/* ── Register addresses ───────────────────────────────────────────── */
/* Identity */
#define REG_WHO_AM_I    0x00   /* R   */

/* Status */
#define REG_STATUS      0x01   /* R   bit0=DATA_READY, bit1=HEADING_VALID, bit2=STREAMING_ACTIVE */
#define REG_CAL_QUALITY 0x02   /* R   */

/* Heading */
#define REG_HEADING_H   0x03   /* R   */
#define REG_HEADING_L   0x04   /* R   */

/* Hard Iron Bias */
#define REG_HI_X_H      0x05   /* R   */
#define REG_HI_X_L      0x06   /* R   */
#define REG_HI_Y_H      0x07   /* R   */
#define REG_HI_Y_L      0x08   /* R   */
#define REG_HI_Z_H      0x09   /* R   */
#define REG_HI_Z_L      0x0A   /* R   */

/* Estimated field B */
#define REG_B_H         0x0B   /* R   */
#define REG_B_L         0x0C   /* R   */

/* Control */
#define REG_RESET       0x0D   /* W   write 0x01 = software reset */
#define REG_CONFIG      0x0E   /* R/W bit[1:0]=RATE, bit[2]=CAL_EN, bit[3]=MODE(0=STREAM,1=ON_REQ) */
#define REG_FETCH       0x0F   /* W   write 0x01 in ON_REQUEST mode to trigger one data update */

#define REG_CTRL        0x10   /* R/W bit0=SENS_EN, bit1=MAG_EN, bit2=ACC_EN, bit3=GYR_EN        */
                               /*     NOTE: SENS_EN enables sensors but does NOT start/stop timer  */

/* Reserved 0x11-0x1E */
#define REG_LED         0x1F   /* W   */

/* ── REG_CONFIG bit masks ─────────────────────────────────────────── */
#define CONFIG_RATE_MASK    0x03
#define CONFIG_CAL_EN_BIT   0x04
#define CONFIG_MODE_BIT     0x08   /* 0 = STREAMING, 1 = ON_REQUEST */

/* RATE divider values (divides 50 Hz algo tick) */
#define CONFIG_RATE_50HZ    0x00
#define CONFIG_RATE_25HZ    0x01
#define CONFIG_RATE_10HZ    0x02
#define CONFIG_RATE_1HZ     0x03

/* ── REG_STATUS bit masks ─────────────────────────────────────────── */
#define STATUS_DATA_READY_BIT       0x01
#define STATUS_HEADING_VALID_BIT    0x02
#define STATUS_SENSORS_ACTIVE_BIT   0x04

/* ── Permissions ──────────────────────────────────────────────────── */
#define REG_PERM_NONE   0x00
#define REG_PERM_R      0x01
#define REG_PERM_W      0x02
#define REG_PERM_RW     (REG_PERM_R | REG_PERM_W)

/* ── Ping-pong buffer ─────────────────────────────────────────────── */
/*
 * Two reg_map banks:
 *   bank[active_bank]  → read by I2C ISR (read-only from ISR perspective)
 *   bank[1-active_bank] → written by MEMS processing path (main loop)
 * Swap is a single volatile byte write (atomic on Cortex-M0+) so no
 * __disable_irq is needed.
 */
typedef struct {
    uint8_t         bank[2][REG_MAP_SIZE]; /* double-buffered register map  */
    volatile uint8_t active_bank;          /* 0 or 1; ISR reads bank[active_bank] */
    const uint8_t  *reg_perm;
    uint8_t         reg_ptr;
    uint8_t         is_first_byte;
} I2C_Slave_t;

/* Helper: returns pointer to the bank currently visible to I2C master */
static inline const uint8_t *slaveGetFrontBank(const I2C_Slave_t *s)
{
    return s->bank[s->active_bank];
}

/* Helper: returns pointer to the back bank (safe to write from main loop) */
static inline uint8_t *slaveGetBackBank(I2C_Slave_t *s)
{
    return s->bank[1U - s->active_bank];
}

/* ── Write-event FIFO (single-slot, main-loop consumed) ─────────────── */
typedef struct {
    uint8_t          reg;
    uint8_t          val;
    volatile uint8_t pending;
} I2C_WriteEvent_t;

/* ── Application state ────────────────────────────────────────────── */
#if 1
typedef struct {
//    MMC_CM0P_Output_t   cal;
    int32_t             heading_valid;
    float               heading_deg;
} Compass_State_t;
#endif
/* ── Public API ───────────────────────────────────────────────────── */
void    slaveInit(I2C_Slave_t *slave);

#if 1
/**
 * @brief  Update back-buffer with new compass data and swap banks.
 *         Call from main loop (not from ISR).
 *         No critical section needed — bank swap is one atomic byte write.
 */
void    slaveUpdateAndSwap(I2C_Slave_t *slave, const Compass_State_t *state);
#endif

void    slaveDispatch(I2C_Slave_t *slave, I2C_WriteEvent_t *ev);
uint8_t slaveGetRateDiv(const I2C_Slave_t *slave);
uint8_t slaveGetMode(const I2C_Slave_t *slave);    /* 0=STREAMING, 1=ON_REQUEST */

void    DRDY_Set(uint8_t ready);

/* Kept for mock testing */
uint16_t readMySensor_mockup(void);

#endif /* INC_SENSORSLAVE_H_ */
