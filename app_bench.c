/* app_bench.c - first-lab bench test. Prints one line per second over UART2:
 *   ens=<rc> T_c_x100=<n> H_pct_x100=<n> raw=<adc> ticks=<4095-raw>
 * ens=0 means the ENS210 read was valid and the CRC matched.
 * Handle names (hadc, huart2) are what CubeMX generates; change if yours differ. */
#include "main.h"
#include "app_bench.h"
#include "ens210.h"
#include "calib.h"
#include <stdio.h>

extern ADC_HandleTypeDef hadc;

void bench_init(void)
{
    char line[64];
    HAL_ADCEx_Calibration_Start(&hadc);                 /* ADC self-calibration */
    int rc = ens210_init();
    snprintf(line, sizeof line, "ENS210 init rc=%d\r\n", rc);
    hal_print(line);
}

void bench_step(void)
{
    char line[96];
    int16_t  t = 0;
    uint16_t h = 0;
    int rc = ens210_read(&t, &h);                       /* leaves t, h at 0 on error */
    uint32_t raw = calib_median_raw();
    snprintf(line, sizeof line, "ens=%d T_c_x100=%d H_pct_x100=%u raw=%lu ticks=%lu\r\n",
             rc, (int)t, (unsigned)h, (unsigned long)raw, (unsigned long)calib_ticks_inverted(raw));
    hal_print(line);
    HAL_Delay(1000);
}
