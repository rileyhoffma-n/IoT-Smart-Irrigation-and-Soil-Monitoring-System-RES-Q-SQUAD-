/* calib.h - bench calibration helper. Prints the median raw ADC reading and the
 * "ticks" value node_core expects (wetter = more ticks), once a second. */
#ifndef RESQ_CALIB_H
#define RESQ_CALIB_H
#include <stdint.h>

#define ADC_FULL_SCALE 4095u      /* 12-bit ADC */
#define CALIB_SAMPLES  15         /* median of this many reads (max 15) */

/* Provided by the board layer (hal_stm32.c on the Wio-E5, or a stub for the PC). */
uint32_t hal_adc_read_raw(void);
void     hal_print(const char *s);
void     hal_delay_ms(uint32_t ms);

/* raw -> ticks, for a sensor whose raw value FALLS as soil gets wetter (SEN0193). */
static inline uint32_t calib_ticks_inverted(uint32_t raw) { return ADC_FULL_SCALE - raw; }

uint32_t calib_median_raw(void);  /* one median reading */
void     calib_loop(void);        /* never returns: print raw and ticks every second */
#endif
