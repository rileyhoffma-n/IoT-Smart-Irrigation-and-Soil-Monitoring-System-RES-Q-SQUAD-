/* hal_adc_uart.c - ADC read and UART print for the bench test.
 * hal_delay_ms lives in hal_i2c_glue.c, so it is not defined here. */
#include "main.h"
#include "calib.h"
#include <string.h>

extern ADC_HandleTypeDef  hadc;
extern UART_HandleTypeDef huart2;

uint32_t hal_adc_read_raw(void)
{
    HAL_ADC_Start(&hadc);
    HAL_ADC_PollForConversion(&hadc, 10);
    uint32_t v = HAL_ADC_GetValue(&hadc);
    HAL_ADC_Stop(&hadc);
    return v;
}

void hal_print(const char *s)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 100);
}
