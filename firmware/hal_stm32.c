/* hal_stm32.c - board layer for the Wio-E5 (STM32WLE5) using the ST HAL.
 * NOT TESTED ON HARDWARE. hadc / huart1 are the handle names CubeMX generates; if your
 * project names them differently, change the two extern lines. The ADC channel for the
 * SEN0193 must be configured in CubeMX (12-bit, software trigger, single conversion). */
#include "calib.h"
#include "main.h"          /* pulls in the STM32 HAL headers */
#include <string.h>

extern ADC_HandleTypeDef  hadc;
extern UART_HandleTypeDef huart1;

uint32_t hal_adc_read_raw(void)
{
    HAL_ADC_Start(&hadc);
    HAL_ADC_PollForConversion(&hadc, 10);
    uint32_t v = HAL_ADC_GetValue(&hadc);
    HAL_ADC_Stop(&hadc);
    return v;
}
void hal_print(const char *s) { HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 100); }
void hal_delay_ms(uint32_t ms) { HAL_Delay(ms); }
