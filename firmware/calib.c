#include "calib.h"
#include "moisture.h"      /* median_u32 */
#include <stdio.h>

uint32_t calib_median_raw(void)
{
    uint32_t s[CALIB_SAMPLES];
    for (int i = 0; i < CALIB_SAMPLES; i++) { s[i] = hal_adc_read_raw(); hal_delay_ms(5); }
    return median_u32(s, CALIB_SAMPLES);
}

void calib_loop(void)
{
    char line[64];
    for (;;) {
        uint32_t raw = calib_median_raw();
        snprintf(line, sizeof line, "raw=%lu ticks=%lu\r\n",
                 (unsigned long)raw, (unsigned long)calib_ticks_inverted(raw));
        hal_print(line);
        hal_delay_ms(1000);
    }
}
