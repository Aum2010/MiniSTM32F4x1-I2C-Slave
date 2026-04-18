/*
 * sensorSlave.h
 *
 *  Created on: Apr 15, 2026
 *      Author: DELL
 */

#ifndef INC_SENSORSLAVE_H_
#define INC_SENSORSLAVE_H_

#include <stdint.h>
#include <string.h>

#define SLAVE_ADDR      0x48
#define REG_MAP_SIZE    16
#define WHO_AM_I_VAL    0xAB

#define REG_WHO_AM_I    0x00
#define REG_STATUS      0x01
#define REG_DATA_H      0x02
#define REG_DATA_L      0x03
#define REG_CONFIG      0x04
#define REG_THRESHOLD_H 0x05
#define REG_THRESHOLD_L 0x06
#define REG_RESET       0x07
#define REG_LED         0x08

#define REG_PERM_NONE   0x00
#define REG_PERM_R      0x01
#define REG_PERM_W      0x02
#define REG_PERM_RW     (REG_PERM_R | REG_PERM_W)

typedef struct {
    uint8_t        reg_map[REG_MAP_SIZE];
    const uint8_t *reg_perm;
    uint8_t        reg_ptr;
    uint8_t        is_first_byte;
} I2C_Slave_t;

typedef struct {
    uint8_t reg;
    uint8_t val;
    volatile uint8_t pending;
} I2C_WriteEvent_t;

void    slaveInit(I2C_Slave_t *slave);
void    slaveUpdateData(I2C_Slave_t *slave, uint16_t value);
void    slaveSetReady(I2C_Slave_t *slave);
void    slaveClearReady(I2C_Slave_t *slave);
void    slaveDispatch(I2C_Slave_t *slave, I2C_WriteEvent_t *ev);
void    DRDY_Set(uint8_t ready);
uint16_t readMySensor_mockup(void);
#endif /* INC_SENSORSLAVE_H_ */
