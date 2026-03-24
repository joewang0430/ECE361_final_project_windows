#ifndef __ISM330DHCX_H
#define __ISM330DHCX_H

#include <stdint.h>
#include "main.h"

// 7-bit addresses 0x6A / 0x6B in STM32 HAL 8-bit format
#define ISM330DHCX_ADDR_LOW     0xD4
#define ISM330DHCX_ADDR_HIGH    0xD6

#define ISM330DHCX_WHO_AM_I_REG 0x0F
#define ISM330DHCX_CTRL1_XL_REG 0x10
#define ISM330DHCX_CTRL3_C_REG  0x12
#define ISM330DHCX_STATUS_REG   0x1E
#define ISM330DHCX_OUTX_L_A_REG 0x28
#define ISM330DHCX_WHO_AM_I_VAL 0x6B

uint8_t ISM330DHCX_Init(void);
uint8_t ISM330DHCX_AccelDataReady(uint8_t *ready);
uint8_t ISM330DHCX_ReadAccelRaw(int16_t *ax, int16_t *ay, int16_t *az);
uint8_t ISM330DHCX_StartAccelReadDMA(void);
uint8_t ISM330DHCX_FetchLatestAccelRaw(int16_t *ax, int16_t *ay, int16_t *az);
void ISM330DHCX_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c);
void ISM330DHCX_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);
uint32_t ISM330DHCX_GetDmaErrorCount(void);

#endif
