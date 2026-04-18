/*
 * sensorSlave.c
 *
 *  Created on: Apr 15, 2026
 *      Author: DELL
 */

#include "sensorSlave.h"
#include "main.h"

static const uint8_t reg_perm_table[REG_MAP_SIZE] = {
    [REG_WHO_AM_I]    = REG_PERM_R,
    [REG_STATUS]      = REG_PERM_R,
    [REG_DATA_H]      = REG_PERM_R,
    [REG_DATA_L]      = REG_PERM_R,
    [REG_CONFIG]      = REG_PERM_RW,
    [REG_THRESHOLD_H] = REG_PERM_RW,
    [REG_THRESHOLD_L] = REG_PERM_RW,
    [REG_RESET]       = REG_PERM_W,
    [REG_LED]         = REG_PERM_W,
};

void slaveInit(I2C_Slave_t *slave)
{
	DRDY_Set(0);

    memset(slave->reg_map, 0x00, REG_MAP_SIZE);
    slave->reg_perm             = reg_perm_table;
    slave->reg_map[REG_WHO_AM_I]    = WHO_AM_I_VAL;
    slave->reg_map[REG_CONFIG]      = 0x01;
    slave->reg_map[REG_THRESHOLD_H] = 0x03;
    slave->reg_map[REG_THRESHOLD_L] = 0xE8;
    slave->reg_ptr               = 0;
    slave->is_first_byte         = 1;
}

void slaveUpdateData(I2C_Slave_t *slave, uint16_t value)
{
    slave->reg_map[REG_DATA_H] = (value >> 8) & 0xFF;
    slave->reg_map[REG_DATA_L] =  value       & 0xFF;
}

void DRDY_Set(uint8_t ready)
{
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, ready ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void slaveSetReady(I2C_Slave_t *slave)
{
    slave->reg_map[REG_STATUS] |= 0x01;
    DRDY_Set(1);
    HAL_Delay(1);
    DRDY_Set(0);
}

void slaveClearReady(I2C_Slave_t *slave)
{
    slave->reg_map[REG_STATUS] &= ~0x01;
    DRDY_Set(0);
}

static void handleLED(uint8_t val)
{
    HAL_GPIO_WritePin(LD2_BLUE_LED_GPIO_Port, LD2_BLUE_LED_Pin,
    		(val & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void slaveDispatch(I2C_Slave_t *slave, I2C_WriteEvent_t *ev)
{
    switch (ev->reg)
    {
        case REG_RESET:
            if (ev->val == 0x01) slaveInit(slave);
            break;
        case REG_LED:
            handleLED(ev->val);
            break;
        default:
            break;
    }
}

uint16_t readMySensor_mockup(void)
{
    return (uint16_t)(HAL_GetTick() & 0xFFFF);
}
