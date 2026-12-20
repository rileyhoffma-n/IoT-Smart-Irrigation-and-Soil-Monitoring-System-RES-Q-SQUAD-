/* hal_i2c_glue.c - connects the portable ENS210 driver to the STM32 I2C2 peripheral.
 * hi2c2 is the handle CubeMX generates in main.c. Also defines hal_delay_ms for the whole project. */
#include "main.h"
#include "ens210.h"

extern I2C_HandleTypeDef hi2c2;

int hal_i2c_write_reg(uint8_t dev8, uint8_t reg, const uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Write(&hi2c2, dev8, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)buf, n, 50) != HAL_OK;
}

int hal_i2c_read_reg(uint8_t dev8, uint8_t reg, uint8_t *buf, uint16_t n)
{
    return HAL_I2C_Mem_Read(&hi2c2, dev8, reg, I2C_MEMADD_SIZE_8BIT, buf, n, 50) != HAL_OK;
}

void hal_delay_ms(uint32_t ms) { HAL_Delay(ms); }
