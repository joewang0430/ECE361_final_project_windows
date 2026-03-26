#include "ism330dhcx.h"
#include "config.h"
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;

static uint16_t g_ism_addr = ISM330DHCX_ADDR_LOW;
static uint8_t g_ism_ready = 0;
static volatile uint8_t g_dma_busy = 0;
static volatile uint8_t g_dma_sample_ready = 0;
static volatile uint32_t g_dma_error_count = 0;
static uint8_t g_dma_rx_buf[6];
static volatile int16_t g_dma_ax = 0;
static volatile int16_t g_dma_ay = 0;
static volatile int16_t g_dma_az = 0;

static uint8_t ism_read_reg(uint8_t reg, uint8_t *val)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Read(&hi2c1, g_ism_addr, reg, I2C_MEMADD_SIZE_8BIT, val, 1, 200);
    return (ret == HAL_OK) ? 1 : 0;
}

static uint8_t ism_write_reg(uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef ret;

    ret = HAL_I2C_Mem_Write(&hi2c1, g_ism_addr, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 200);
    return (ret == HAL_OK) ? 1 : 0;
}

uint8_t ISM330DHCX_Init(void)
{
    uint8_t whoami = 0;
    char msg[96];

    g_ism_ready = 0;

    if (HAL_I2C_IsDeviceReady(&hi2c1, ISM330DHCX_ADDR_LOW, 3, 100) == HAL_OK) {
        g_ism_addr = ISM330DHCX_ADDR_LOW;
        print_msg("ISM330DHCX detected at 0xD4\r\n");
    } else if (HAL_I2C_IsDeviceReady(&hi2c1, ISM330DHCX_ADDR_HIGH, 3, 100) == HAL_OK) {
        g_ism_addr = ISM330DHCX_ADDR_HIGH;
        print_msg("ISM330DHCX detected at 0xD6\r\n");
    } else {
        sprintf(msg, "ISM330DHCX not found, I2C err=0x%08X\r\n", (unsigned int)HAL_I2C_GetError(&hi2c1));
        print_msg(msg);
        return 0;
    }

    print_msg("Reading WHO_AM_I...\r\n");

    if (!ism_read_reg(ISM330DHCX_WHO_AM_I_REG, &whoami)) {
        sprintf(msg, "WHO_AM_I read failed, I2C err=0x%08X\r\n", (unsigned int)HAL_I2C_GetError(&hi2c1));
        print_msg(msg);
        return 0;
    }

    sprintf(msg, "ISM330DHCX WHO_AM_I = 0x%02X\r\n", whoami);
    print_msg(msg);

    if (whoami != ISM330DHCX_WHO_AM_I_VAL) {
        print_msg("WHO_AM_I mismatch\r\n");
        return 0;
    }

    // Enable block data update and register auto-increment
    print_msg("Writing CTRL3_C...\r\n");
    if (!ism_write_reg(ISM330DHCX_CTRL3_C_REG, 0x44)) {
        print_msg("CTRL3_C write failed\r\n");
        return 0;
    }

    // Set accelerometer ODR=104Hz and FS=+/-2g
    print_msg("Writing CTRL1_XL...\r\n");
    if (!ism_write_reg(ISM330DHCX_CTRL1_XL_REG, 0x40)) {
        print_msg("CTRL1_XL write failed\r\n");
        return 0;
    }

    g_ism_ready = 1;
    return 1;
}

uint8_t ISM330DHCX_AccelDataReady(uint8_t *ready)
{
    uint8_t status = 0;

    if (ready == 0 || !g_ism_ready) {
        return 0;
    }

    if (!ism_read_reg(ISM330DHCX_STATUS_REG, &status)) {
        return 0;
    }

    *ready = (status & 0x01U) ? 1U : 0U;
    return 1;
}

uint8_t ISM330DHCX_ReadAccelRaw(int16_t *ax, int16_t *ay, int16_t *az)
{
    uint8_t buf[6];
    HAL_StatusTypeDef ret;

    if (!g_ism_ready || ax == 0 || ay == 0 || az == 0) {
        return 0;
    }

    ret = HAL_I2C_Mem_Read(&hi2c1,
                           g_ism_addr,
                           ISM330DHCX_OUTX_L_A_REG,
                           I2C_MEMADD_SIZE_8BIT,
                           buf,
                           6,
                           200);
    if (ret != HAL_OK) {
        return 0;
    }

    *ax = (int16_t)((buf[1] << 8) | buf[0]);
    *ay = (int16_t)((buf[3] << 8) | buf[2]);
    *az = (int16_t)((buf[5] << 8) | buf[4]);
    return 1;
}

uint8_t ISM330DHCX_StartAccelReadDMA(void)
{
        HAL_StatusTypeDef ret;

        if (!g_ism_ready || g_dma_busy) {
            return 0;
        }

        g_dma_busy = 1;
        ret = HAL_I2C_Mem_Read_DMA(&hi2c1,
                                                             g_ism_addr,
                                                             ISM330DHCX_OUTX_L_A_REG,
                                                             I2C_MEMADD_SIZE_8BIT,
                                                             g_dma_rx_buf,
                                                             6);
        if (ret != HAL_OK) {
            g_dma_busy = 0;
            g_dma_error_count++;
            return 0;
        }

        return 1;
}

uint8_t ISM330DHCX_FetchLatestAccelRaw(int16_t *ax, int16_t *ay, int16_t *az)
{
        if (ax == 0 || ay == 0 || az == 0) {
            return 0;
        }

        if (!g_dma_sample_ready) {
            return 0;
        }

        g_dma_sample_ready = 0;
        *ax = g_dma_ax;
        *ay = g_dma_ay;
        *az = g_dma_az;
        return 1;
}

void ISM330DHCX_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
        if (hi2c != &hi2c1) {
            return;
        }

        g_dma_ax = (int16_t)((g_dma_rx_buf[1] << 8) | g_dma_rx_buf[0]);
        g_dma_ay = (int16_t)((g_dma_rx_buf[3] << 8) | g_dma_rx_buf[2]);
        g_dma_az = (int16_t)((g_dma_rx_buf[5] << 8) | g_dma_rx_buf[4]);
        g_dma_sample_ready = 1;
        g_dma_busy = 0;
}

void ISM330DHCX_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
        if (hi2c != &hi2c1) {
            return;
        }

        g_dma_busy = 0;
        g_dma_error_count++;
}

uint32_t ISM330DHCX_GetDmaErrorCount(void)
{
        return g_dma_error_count;
}
