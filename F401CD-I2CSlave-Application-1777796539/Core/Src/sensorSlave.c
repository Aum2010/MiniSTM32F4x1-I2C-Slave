/*
 * sensorSlave.c
 *
 *  Created on: Apr 15, 2026
 *      Author: DELL
 *
 *  Rev 2:
 *    - Ping-pong (double) buffer → no __disable_irq needed
 *    - ON_REQUEST mode via REG_CONFIG bit3 and REG_FETCH
 *    - STREAM_EN in REG_CTRL no longer starts/stops TIM
 *      (e-compass timer runs continuously; slaves just subscribe/unsubscribe)
 */

#include "sensorSlave.h"
#include "main.h"

/* ── Forward declarations ─────────────────────────────────────────── */
//static int16_t float_to_reg(float val);
static void    handleCtrl(I2C_Slave_t *slave, uint8_t val);

/* ── Rate divider table [CONFIG RATE bits] ────────────────────────── */
static const uint8_t rate_div_table[] = { 1, 2, 5, 50 };

/* ── Register permission table ───────────────────────────────────── */
static const uint8_t reg_perm_table[REG_MAP_SIZE] = {
    [REG_WHO_AM_I]    = REG_PERM_R,
    [REG_STATUS]      = REG_PERM_R,
    [REG_CAL_QUALITY] = REG_PERM_R,
    [REG_HEADING_H]   = REG_PERM_R,
    [REG_HEADING_L]   = REG_PERM_R,
    [REG_HI_X_H]      = REG_PERM_R,
    [REG_HI_X_L]      = REG_PERM_R,
    [REG_HI_Y_H]      = REG_PERM_R,
    [REG_HI_Y_L]      = REG_PERM_R,
    [REG_HI_Z_H]      = REG_PERM_R,
    [REG_HI_Z_L]      = REG_PERM_R,
    [REG_B_H]         = REG_PERM_R,
    [REG_B_L]         = REG_PERM_R,
    [REG_RESET]       = REG_PERM_W,
    [REG_CONFIG]      = REG_PERM_RW,
    [REG_FETCH]       = REG_PERM_W,
    [REG_CTRL]        = REG_PERM_RW,
    [REG_LED]         = REG_PERM_W,
};

/* ────────────────────────────────────────────────────────────────────
 * slaveInit
 * ─────────────────────────────────────────────────────────────────── */
void slaveInit(I2C_Slave_t *slave)
{
    DRDY_Set(0);

    memset(slave->bank[0], 0x00, REG_MAP_SIZE);
    memset(slave->bank[1], 0x00, REG_MAP_SIZE);

    slave->active_bank  = 0;
    slave->reg_perm     = reg_perm_table;
    slave->reg_ptr      = 0;
    slave->is_first_byte = 1;

    /* Write default config to BOTH banks so master always reads consistent values */
    /*   CAL_EN=1, RATE=1Hz, MODE=STREAMING                                        */
    slave->bank[0][REG_WHO_AM_I] = WHO_AM_I_VAL;
    slave->bank[1][REG_WHO_AM_I] = WHO_AM_I_VAL;
    slave->bank[0][REG_CONFIG]   = 0x07; /* CAL_EN | RATE_1HZ */
    slave->bank[1][REG_CONFIG]   = 0x07;
}

/* ────────────────────────────────────────────────────────────────────
 * slaveUpdateAndSwap
 *
 * Called from main loop after MEMS data is ready.
 * Writes the NEW data into the BACK bank, mirrors config/ctrl registers,
 * then atomically swaps the banks by flipping active_bank.
 *
 * The I2C ISR always reads bank[active_bank].  Because active_bank is
 * a volatile uint8_t and Cortex-M0+ guarantees single-byte writes are
 * atomic, no critical section is needed.
 * ─────────────────────────────────────────────────────────────────── */
void slaveUpdateAndSwap(I2C_Slave_t *slave, const Compass_State_t *state)
{
    uint8_t back = 1U - slave->active_bank;
    uint8_t *bk  = slave->bank[back];

    /* ── Identity ─────────────────────────────────── */
    bk[REG_WHO_AM_I] = WHO_AM_I_VAL;

    /* ── Status ───────────────────────────────────── */
    uint8_t status = STATUS_DATA_READY_BIT;
    if (state->heading_valid)
    {
        status |= STATUS_HEADING_VALID_BIT;
    }
    /* Preserve STREAMING_ACTIVE bit from the current front bank */
    status |= (slave->bank[slave->active_bank][REG_STATUS] & STATUS_SENSORS_ACTIVE_BIT);
    bk[REG_STATUS] = status;

#if 0
    /* ── Cal Quality ──────────────────────────────── */
    bk[REG_CAL_QUALITY] = (uint8_t)state->cal.CalQuality;
#endif

    /* ── Heading ──────────────────────────────────── */
    uint16_t hdg = (uint16_t)state->heading_deg;
    bk[REG_HEADING_H] = (uint8_t)((hdg >> 8) & 0xFF);
    bk[REG_HEADING_L] = (uint8_t)( hdg       & 0xFF);

    /* ── Hard Iron Bias X Y Z ─────────────────────── */
#if 0
    int16_t hix = float_to_reg(state->cal.HI_Bias[0]);
    int16_t hiy = float_to_reg(state->cal.HI_Bias[1]);
    int16_t hiz = float_to_reg(state->cal.HI_Bias[2]);
#else
    int16_t hix = 0;
    int16_t hiy = 0;
    int16_t hiz = 0;
#endif
    bk[REG_HI_X_H] = (uint8_t)((hix >> 8) & 0xFF);
    bk[REG_HI_X_L] = (uint8_t)( hix       & 0xFF);
    bk[REG_HI_Y_H] = (uint8_t)((hiy >> 8) & 0xFF);
    bk[REG_HI_Y_L] = (uint8_t)( hiy       & 0xFF);
    bk[REG_HI_Z_H] = (uint8_t)((hiz >> 8) & 0xFF);
    bk[REG_HI_Z_L] = (uint8_t)( hiz       & 0xFF);

    /* ── B field ──────────────────────────────────── */
#if 0
    int16_t b = float_to_reg(state->cal.B);
#else
    int16_t b = 0;
#endif
    bk[REG_B_H] = (uint8_t)((b >> 8) & 0xFF);
    bk[REG_B_L] = (uint8_t)( b       & 0xFF);

    /* ── Mirror config/ctrl into back bank ──────────
     * These registers are R/W; master may have written them.
     * We always mirror from front → back so master reads the
     * same value it wrote, regardless of which bank is active.  */
    bk[REG_CONFIG] = slave->bank[slave->active_bank][REG_CONFIG];
    bk[REG_CTRL]   = slave->bank[slave->active_bank][REG_CTRL];

    /* ── Atomic bank swap ─────────────────────────── */
    slave->active_bank = back;

    /* ── Assert DRDY ──────────────────────────────── */
    DRDY_Set(1);
}

/* ────────────────────────────────────────────────────────────────────
 * DRDY GPIO control
 * ─────────────────────────────────────────────────────────────────── */
void DRDY_Set(uint8_t ready)
{
    HAL_GPIO_WritePin(DRDY_O_GPIO_Port, DRDY_O_Pin,
                      ready ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ────────────────────────────────────────────────────────────────────
 * handleCtrl
 *
 * KEY CHANGE: SENS_EN (bit0) now only enables/disables sensor hardware.
 * It does NOT start/stop the TIM — the e-compass timer runs continuously
 * once initialized.  Stopping the timer from here caused the e-compass
 * processing loop to freeze.
 * ─────────────────────────────────────────────────────────────────── */
static void handleCtrl(I2C_Slave_t *slave, uint8_t val)
{
    uint8_t sens_en = (val & 0x01);
    uint8_t mag_en  = (val & 0x02);
    uint8_t acc_en  = (val & 0x04);
    uint8_t gyr_en  = (val & 0x08);

    if (sens_en)
    {
#if 0
        if (mag_en) {
            BSP_SENSOR_MAG_Enable();
            SensorsEnabled |= MAGNETIC_SENSOR;
        } else {
            BSP_SENSOR_MAG_Disable();
            SensorsEnabled &= ~MAGNETIC_SENSOR;
        }

        if (acc_en) {
            BSP_SENSOR_ACC_Enable();
            SensorsEnabled |= ACCELEROMETER_SENSOR;
        } else {
            BSP_SENSOR_ACC_Disable();
            SensorsEnabled &= ~ACCELEROMETER_SENSOR;
        }

        if (gyr_en) {
            BSP_SENSOR_GYR_Enable();
            SensorsEnabled |= GYROSCOPE_SENSOR;
        } else {
            BSP_SENSOR_GYR_Disable();
            SensorsEnabled &= ~GYROSCOPE_SENSOR;
        }

        /* Mark sensors active in both banks */
        slave->bank[0][REG_STATUS] |= STATUS_SENSORS_ACTIVE_BIT;
        slave->bank[1][REG_STATUS] |= STATUS_SENSORS_ACTIVE_BIT;

        /* NOTE: DataLoggerActive is still set so MX_ECompass_Process
         * knows to run the data acquisition path.  Timer is NOT touched
         * here — it was already started in MX_ECompass_Init and must
         * stay running to keep the calibration loop alive.            */
        DataLoggerActive = 1;
#endif
    }
    else
    {

#if 0
        /* Disable all sensors */
        BSP_SENSOR_MAG_Disable();
        BSP_SENSOR_ACC_Disable();
        BSP_SENSOR_GYR_Disable();
        SensorsEnabled = 0;
        DataLoggerActive = 0;

        slave->bank[0][REG_STATUS] &= ~STATUS_SENSORS_ACTIVE_BIT;
        slave->bank[1][REG_STATUS] &= ~STATUS_SENSORS_ACTIVE_BIT;

        DRDY_Set(0);

        /* Timer intentionally NOT stopped here.
         * If you need to enter low-power mode and stop the timer too,
         * do it explicitly in application code after this dispatch.    */
#endif
    }

    /* Write to both banks so back-buffer always has current ctrl value */
    slave->bank[0][REG_CTRL] = val;
    slave->bank[1][REG_CTRL] = val;
}

/* ────────────────────────────────────────────────────────────────────
 * slaveDispatch — called from main loop when write_event.pending
 * ─────────────────────────────────────────────────────────────────── */
void slaveDispatch(I2C_Slave_t *slave, I2C_WriteEvent_t *ev)
{
    switch (ev->reg)
    {
        case REG_RESET:
            if (ev->val == 0x01)
            {
                slaveInit(slave);
            }
            break;

        case REG_CONFIG:
            /* Store in both banks immediately so master always reads
             * what it wrote before the next bank swap.                */
            slave->bank[0][REG_CONFIG] = ev->val;
            slave->bank[1][REG_CONFIG] = ev->val;
            break;

        case REG_FETCH:
            /* REG_FETCH is only meaningful in ON_REQUEST mode.
             * The flag is set here; app_mems.c polls it in the main loop.
             * The actual data update + DRDY pulse happens in
             * slaveUpdateAndSwap() called by MX_ECompass_Process().    */
            if ((ev->val == 0x01) && (slaveGetMode(slave) == 1U))
            {
                /* Set fetch_pending flag in both banks (polled by app) */
                slave->bank[0][REG_FETCH] = 1;
                slave->bank[1][REG_FETCH] = 1;
            }
            break;

        case REG_CTRL:
            handleCtrl(slave, ev->val);
            break;

        case REG_LED:
            /* LED control — left as no-op; re-enable if needed */
            (void)ev->val;
            break;

        default:
            break;
    }
}

/* ────────────────────────────────────────────────────────────────────
 * Accessors
 * ─────────────────────────────────────────────────────────────────── */

/**
 * @brief Returns the output rate divider for streaming mode.
 *        Reads from the active (front) bank.
 */
uint8_t slaveGetRateDiv(const I2C_Slave_t *slave)
{
    return rate_div_table[slave->bank[slave->active_bank][REG_CONFIG] & CONFIG_RATE_MASK];
}

/**
 * @brief Returns 0 for STREAMING mode, 1 for ON_REQUEST mode.
 *        Reads from the active (front) bank.
 */
uint8_t slaveGetMode(const I2C_Slave_t *slave)
{
    return (slave->bank[slave->active_bank][REG_CONFIG] & CONFIG_MODE_BIT) ? 1U : 0U;
}

/* ── Helpers ──────────────────────────────────────────────────────── */

/* float uT → int16 (0.01 uT resolution) */
#if 1
static int16_t float_to_reg(float val)
{
    return (int16_t)(val * 100.0f);
}
#endif

uint16_t readMySensor_mockup(void)
{
    return (uint16_t)(HAL_GetTick() & 0xFFFF);
}
