/* SPDX-License-Identifier: GPL-2.0 */
/*
 * bmp180_comp.h - BMP180 calibration EEPROM and the integer compensation
 * from the Bosch BMP180 datasheet (BST-BMP180-DS000), section 3.5.
 *
 * Header-only so the same code builds into the kernel module and into a
 * host test (gcc -DBMP180_HOST_TEST): the datasheet's worked example must
 * come out as 15.0 C and 69964 Pa.
 */
#ifndef BMP180_COMP_H
#define BMP180_COMP_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
typedef uint8_t u8;
typedef int16_t s16;
typedef uint16_t u16;
typedef int32_t s32;
typedef uint32_t u32;
#endif

/* conversion times, microseconds, with margin over the datasheet's
 * 4.5 / 7.5 / 13.5 / 25.5 ms */
#define BMP180_TEMP_US 5000
static const unsigned int bmp180_press_us[4] = { 5000, 8000, 14000, 26000 };

struct bmp180_cal {
	s16 ac1, ac2, ac3;
	u16 ac4, ac5, ac6;
	s16 b1, b2, mb, mc, md;
};

/* 22 bytes from 0xAA: eleven big-endian words; 0x0000 or 0xFFFF in any of
 * them means the EEPROM read failed (datasheet 3.4) */
static inline int bmp180_cal_valid(const u8 *raw)
{
	int i;

	for (i = 0; i < 22; i += 2) {
		u16 w = (u16)((raw[i] << 8) | raw[i + 1]);

		if (w == 0x0000 || w == 0xFFFF)
			return 0;
	}
	return 1;
}

static inline void bmp180_parse_cal(const u8 *raw, struct bmp180_cal *c)
{
#define BMP180_W(i) ((u16)((raw[2 * (i)] << 8) | raw[2 * (i) + 1]))
	c->ac1 = (s16)BMP180_W(0);
	c->ac2 = (s16)BMP180_W(1);
	c->ac3 = (s16)BMP180_W(2);
	c->ac4 = BMP180_W(3);
	c->ac5 = BMP180_W(4);
	c->ac6 = BMP180_W(5);
	c->b1 = (s16)BMP180_W(6);
	c->b2 = (s16)BMP180_W(7);
	c->mb = (s16)BMP180_W(8);
	c->mc = (s16)BMP180_W(9);
	c->md = (s16)BMP180_W(10);
#undef BMP180_W
}

/*
 * ut: raw temperature (16 bit); up: raw pressure already shifted right by
 * (8 - oss); oss: 0..3.  Out: *t in 0.1 degC, *p in Pa.
 * 32-bit arithmetic only, exactly as the datasheet - no 64-bit division,
 * which the 32-bit ARM kernel would not link without helpers.
 */
static inline void bmp180_compensate(const struct bmp180_cal *c, s32 ut, s32 up,
				     int oss, s32 *t, s32 *p)
{
	s32 x1, x2, x3, b3, b5, b6, pr;
	u32 b4, b7;

	x1 = ((ut - (s32)c->ac6) * (s32)c->ac5) >> 15;
	x2 = ((s32)c->mc * 2048) / (x1 + c->md);
	b5 = x1 + x2;
	*t = (b5 + 8) >> 4;

	b6 = b5 - 4000;
	x1 = ((s32)c->b2 * ((b6 * b6) >> 12)) >> 11;
	x2 = ((s32)c->ac2 * b6) >> 11;
	x3 = x1 + x2;
	b3 = ((((s32)c->ac1 * 4 + x3) << oss) + 2) / 4;
	x1 = ((s32)c->ac3 * b6) >> 13;
	x2 = ((s32)c->b1 * ((b6 * b6) >> 12)) >> 16;
	x3 = ((x1 + x2) + 2) >> 2;
	b4 = ((u32)c->ac4 * (u32)(x3 + 32768)) >> 15;
	b7 = ((u32)up - (u32)b3) * (u32)(50000 >> oss);
	if (b7 < 0x80000000u)
		pr = (s32)((b7 * 2) / b4);
	else
		pr = (s32)((b7 / b4) * 2);
	x1 = (pr >> 8) * (pr >> 8);
	x1 = (x1 * 3038) >> 16;
	x2 = (-7357 * pr) >> 16;
	*p = pr + ((x1 + x2 + 3791) >> 4);
}

#endif /* BMP180_COMP_H */
