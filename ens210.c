#include "ens210.h"

#define ENS210_ADDR8        0x86u      /* 7-bit address 0x43, shifted for the ST HAL */
#define ENS210_PART_ID      0x0210u    /* verify against the datasheet */
#define REG_PART_ID         0x00u
#define REG_SYS_CTRL        0x10u
#define REG_SYS_STAT        0x11u
#define REG_SENS_START      0x22u
#define REG_T_VAL           0x30u
#define CONVERSION_MS       130u

#define CRC7WIDTH 7
#define CRC7POLY  0x89u
#define CRC7IVEC  0x7Fu
#define DATA7WIDTH 17
#define DATA7MASK ((1UL << DATA7WIDTH) - 1)
#define DATA7MSB  (1UL << (DATA7WIDTH - 1))

/* CRC-7 of a 17-bit value (same algorithm as the ams reference code). */
uint32_t ens210_crc7(uint32_t val)
{
    uint32_t pol = CRC7POLY;
    pol <<= (DATA7WIDTH - CRC7WIDTH - 1);
    uint32_t bit = DATA7MSB;
    val <<= CRC7WIDTH;
    bit <<= CRC7WIDTH;
    pol <<= CRC7WIDTH;
    val |= CRC7IVEC;
    while (bit & (DATA7MASK << CRC7WIDTH)) {
        if (bit & val) val ^= pol;
        bit >>= 1;
        pol >>= 1;
    }
    return val;
}

int ens210_init(void)
{
    uint8_t b[2];
    uint8_t zero = 0x00;

    if (hal_i2c_write_reg(ENS210_ADDR8, REG_SYS_CTRL, &zero, 1)) return ENS_I2C_ERR; /* leave low-power mode */
    int ready = 0;
    for (int i = 0; i < 20 && !ready; i++) {          /* wait for SYS_STAT "active" (bit 0) */
        hal_delay_ms(1);
        if (hal_i2c_read_reg(ENS210_ADDR8, REG_SYS_STAT, b, 1)) return ENS_I2C_ERR;
        ready = b[0] & 0x01;
    }
    if (!ready) return ENS_NOT_READY;
    if (hal_i2c_read_reg(ENS210_ADDR8, REG_PART_ID, b, 2)) return ENS_I2C_ERR;
    if ((uint16_t)(b[0] | (b[1] << 8)) != ENS210_PART_ID) return ENS_BAD_ID;
    return ENS_OK;
}

/* Check one 24-bit value: bits 0..15 data, bit 16 valid, bits 17..23 CRC. */
static int check_val(const uint8_t *r, uint32_t *data)
{
    uint32_t v = (uint32_t)r[0] | ((uint32_t)r[1] << 8) | ((uint32_t)r[2] << 16);
    if (!((v >> 16) & 1u)) return ENS_NOT_VALID;
    if (ens210_crc7(v & 0x1FFFFu) != ((v >> 17) & 0x7Fu)) return ENS_CRC_ERR;
    *data = v & 0xFFFFu;
    return ENS_OK;
}

int ens210_read(int16_t *temp_c_x100, uint16_t *hum_pct_x100)
{
    uint8_t start = 0x03;                 /* start T and H */
    uint8_t r[6];
    uint32_t t, h;
    int rc;

    if (hal_i2c_write_reg(ENS210_ADDR8, REG_SENS_START, &start, 1)) return ENS_I2C_ERR;
    hal_delay_ms(CONVERSION_MS);
    if (hal_i2c_read_reg(ENS210_ADDR8, REG_T_VAL, r, 6)) return ENS_I2C_ERR;

    if ((rc = check_val(&r[0], &t)) != ENS_OK) return rc;
    if ((rc = check_val(&r[3], &h)) != ENS_OK) return rc;

    /* T: data/64 = kelvin.  0.01 degC = data*100/64 - 27315 (rounded). */
    int32_t tc = (int32_t)((t * 100u + 32u) / 64u) - 27315;
    /* H: data/512 = %RH.  0.01 %RH = data*100/512 (rounded), clamped to 100.00. */
    uint32_t hp = (h * 100u + 256u) / 512u;
    if (hp > 10000u) hp = 10000u;

    *temp_c_x100 = (int16_t)tc;
    *hum_pct_x100 = (uint16_t)hp;
    return ENS_OK;
}
