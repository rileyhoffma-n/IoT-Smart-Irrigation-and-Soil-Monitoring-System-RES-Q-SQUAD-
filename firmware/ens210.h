/* ens210.h - ENS210 temperature / humidity driver (portable; I2C supplied by the board layer).
 * Outputs match the payload format: temperature in 0.01 degC (int16), humidity in 0.01 %RH (uint16). */
#ifndef RESQ_ENS210_H
#define RESQ_ENS210_H
#include <stdint.h>

typedef enum {
    ENS_OK        =  0,
    ENS_I2C_ERR   = -1,   /* a bus transfer failed                    */
    ENS_BAD_ID    = -2,   /* part ID is not an ENS210                 */
    ENS_NOT_READY = -3,   /* sensor never reported active after boot  */
    ENS_NOT_VALID = -4,   /* valid bit was 0                          */
    ENS_CRC_ERR   = -5    /* CRC-7 did not match                      */
} ens_status_t;

/* Board layer. Returns 0 on success. dev8 is the 8-bit (shifted) address, 0x86. */
int  hal_i2c_write_reg(uint8_t dev8, uint8_t reg, const uint8_t *buf, uint16_t n);
int  hal_i2c_read_reg (uint8_t dev8, uint8_t reg, uint8_t *buf, uint16_t n);
void hal_delay_ms(uint32_t ms);

int ens210_init(void);
/* One T+H measurement. On any error the outputs are left untouched. */
int ens210_read(int16_t *temp_c_x100, uint16_t *hum_pct_x100);

/* exposed for tests */
uint32_t ens210_crc7(uint32_t val17);
#endif
