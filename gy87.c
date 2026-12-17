// SPDX-License-Identifier: GPL-2.0
/*
 * gy87.c - character driver for the GY-87 (HW-290) sensor module.
 *
 *   MPU6050   accelerometer + gyroscope        0x68
 *   HMC5883L  magnetometer (older boards)      0x1E   \
 *   QMC5883L  magnetometer                     0x0D    > one of these,
 *   QMC5883P  magnetometer (current boards)    0x2C   /  auto-detected
 *   BMP180    barometer + thermometer          0x77
 *
 * The magnetometer sits on the MPU6050's auxiliary bus. It only becomes
 * visible on the main bus once the MPU is told to connect the two
 * (INT_PIN_CFG.I2C_BYPASS_EN) with its own I2C master disabled - so the
 * MPU is always brought up first, and the magnetometer probed after.
 *
 * No device tree entry is needed: the module binds to an I2C adapter
 * given as a parameter and creates its clients itself.
 *
 * Interface, /dev/gy87:
 *   read()   one text line per call, paced at rate_hz, so that
 *            `cat /dev/gy87` is a live stream. Values in physical units
 *            as integers (mg, mdps, mC, mG, Pa, 0.1 C).
 *   ioctl()  GY87_IOC_SAMPLE fills a struct gy87_sample with raw counts
 *            and scale factors. Not paced: the caller chooses the rate.
 *
 * Built for Linux 6.1 (Luckfox Lyra), with guards for the APIs that
 * changed around it.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/device.h>
#include <linux/uaccess.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/spinlock.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/version.h>
#include <linux/err.h>

#include "gy87_uapi.h"
#include "bmp180_comp.h"

#define DRV_NAME "gy87"

/* ---------------------------------------------------------------- params */

static int bus = 2;
module_param(bus, int, 0444);
MODULE_PARM_DESC(bus, "I2C adapter number (Lyra: 2, pins GPIO0/GPIO1)");

static int accel_fs = 4;
module_param(accel_fs, int, 0444);
MODULE_PARM_DESC(accel_fs, "Accelerometer range in g: 2, 4, 8 or 16");

static int gyro_fs = 500;
module_param(gyro_fs, int, 0444);
MODULE_PARM_DESC(gyro_fs, "Gyroscope range in dps: 250, 500, 1000 or 2000");

static int rate_hz = 20;
module_param(rate_hz, int, 0644);
MODULE_PARM_DESC(rate_hz, "Line rate for read(), 1..200 Hz");

static int baro_oss = 1;
module_param(baro_oss, int, 0444);
MODULE_PARM_DESC(baro_oss, "BMP180 oversampling 0..3 (3 = least noise)");

static int baro_period_ms = 100;
module_param(baro_period_ms, int, 0444);

/* IMU FIFO: the IMU stores every sample at fifo_hz; a driver thread drains
 * it every fifo_poll_ms into a ring that GY87_IOC_BATCH hands to userspace -
 * so a busy reader no longer loses samples. 0 = off (old behaviour). */
static int fifo_hz = 1000;
module_param(fifo_hz, int, 0444);
MODULE_PARM_DESC(fifo_hz, "IMU FIFO sample rate, 50..1000 Hz (lowered if the bus is too slow); 0 = no FIFO");
static int fifo_poll_ms = 10;
module_param(fifo_poll_ms, int, 0444);
MODULE_PARM_DESC(fifo_poll_ms, "how often the FIFO is drained, ms");
MODULE_PARM_DESC(baro_period_ms, "How often the barometer is refreshed");

/* ------------------------------------------------------------- registers */

#define MPU_ADDR          0x68
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_FIFO_EN       0x23
#define MPU_INT_PIN_CFG   0x37
#define MPU_INT_STATUS    0x3A
#define MPU_FIFO_COUNTH   0x72
#define MPU_FIFO_R_W      0x74
#define MPU_FIFO_BYTES    1024
#define MPU_FIFO_SAMPLE   14       /* accel 6, temp 2, gyro 6 */
#define MPU_FIFO_OFLOW    0x10
#define RING_SIZE         8192     /* power of two: 8 s at 1 kHz */
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_USER_CTRL     0x6A
#define MPU_PWR_MGMT_1    0x6B
#define MPU_WHO_AM_I      0x75
#define MPU_BYPASS_EN     0x02

#define HMC_ADDR          0x1E
#define QMCL_ADDR         0x0D
#define QMCP_ADDR         0x2C

#define BMP_ADDR          0x77
#define BMP_CHIP_ID       0xD0
#define BMP_CAL           0xAA
#define BMP_CTRL          0xF4
#define BMP_OUT           0xF6

/* ------------------------------------------------------------------ state */

struct gy87 {
	struct i2c_adapter *adap;
	struct i2c_client *mpu, *mag, *baro;

	u8 mpu_who;
	u32 mag_type;
	s32 mag_lsb_per_gauss;
	s32 accel_lsb_per_g, gyro_lsb_x10;

	struct bmp180_cal cal;
	bool baro_valid;
	s32 baro_pa, baro_temp_dc;

	/* serialises every bus transaction and the cached barometer values */
	struct mutex lock;
	struct delayed_work baro_work;
	bool stopping;
	u32 seq;

	/* FIFO mode */
	struct task_struct *fifo_task;
	struct gy87_sample *ring;      /* RING_SIZE samples                  */
	u64 head;                      /* samples ever written to the ring   */
	spinlock_t ring_lock;
	wait_queue_head_t ring_wq;
	u64 period_ns;                 /* measured IMU sample period         */
	u64 t_start;                   /* time of sample 0 since FIFO reset  */
	u64 n_since;                   /* samples since FIFO reset           */
	u64 last_t;
	bool gap;                      /* next sample follows lost ones      */
	u32 fifo_resets;

	/* diagnostics, read (and the maxima reset) through
	 * /sys/class/gy87/gy87/stats */
	u64 last_drain_ns;
	u32 max_drain_gap_us;          /* longest time between two drains    */
	u32 max_fill;                  /* fullest the FIFO was found, bytes  */
	u32 max_i2c_us;                /* longest single drain on the bus    */
	u32 bus_bytes_per_s;           /* measured at load                   */
	u64 drains;

	dev_t devt;
	struct cdev cdev;
	struct class *cls;
	struct device *dev;
};

static struct gy87 *g;

struct gy87_file {
	u64 next_ns;            /* when the next paced read() may run */
	u64 rd;                 /* next ring sample this reader takes */
	struct gy87_sample *tmp;
};

/* ------------------------------------------------------------- bus helpers */

/* register read with a repeated start, which every part here accepts */
static int gy87_read(struct i2c_client *c, u8 reg, u8 *buf, u16 len)
{
	struct i2c_msg m[2] = {
		{ .addr = c->addr, .flags = 0,        .len = 1,   .buf = &reg },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = len, .buf = buf  },
	};
	int r = i2c_transfer(c->adapter, m, 2);

	if (r < 0)
		return r;
	return r == 2 ? 0 : -EIO;
}

static int gy87_write(struct i2c_client *c, u8 reg, u8 val)
{
	u8 b[2] = { reg, val };
	struct i2c_msg m = { .addr = c->addr, .flags = 0, .len = 2, .buf = b };
	int r = i2c_transfer(c->adapter, &m, 1);

	if (r < 0)
		return r;
	return r == 1 ? 0 : -EIO;
}

static struct i2c_client *gy87_client(u16 addr)
{
	struct i2c_client *c = i2c_new_dummy_device(g->adap, addr);

	return IS_ERR(c) ? NULL : c;
}

/* ------------------------------------------------------------------- MPU */

static int mpu_init(void)
{
	static const struct { int fs; u8 sel; s32 lsb; } acc[] = {
		{ 2, 0, 16384 }, { 4, 1, 8192 }, { 8, 2, 4096 }, { 16, 3, 2048 },
	};
	static const struct { int fs; u8 sel; s32 lsb10; } gyr[] = {
		{ 250, 0, 1310 }, { 500, 1, 655 }, { 1000, 2, 328 },
		{ 2000, 3, 164 },
	};
	unsigned int i;
	int ret;
	u8 asel = 0xff, gsel = 0xff;

	for (i = 0; i < ARRAY_SIZE(acc); i++)
		if (acc[i].fs == accel_fs) {
			asel = acc[i].sel;
			g->accel_lsb_per_g = acc[i].lsb;
		}
	for (i = 0; i < ARRAY_SIZE(gyr); i++)
		if (gyr[i].fs == gyro_fs) {
			gsel = gyr[i].sel;
			g->gyro_lsb_x10 = gyr[i].lsb10;
		}
	if (asel == 0xff || gsel == 0xff) {
		pr_err(DRV_NAME ": unsupported range accel_fs=%d gyro_fs=%d\n",
		       accel_fs, gyro_fs);
		return -EINVAL;
	}

	ret = gy87_read(g->mpu, MPU_WHO_AM_I, &g->mpu_who, 1);
	if (ret) {
		pr_err(DRV_NAME ": no answer at 0x%02x on i2c-%d (%d)\n",
		       MPU_ADDR, bus, ret);
		return ret;
	}
	if (g->mpu_who == 0x00 || g->mpu_who == 0xff)
		return -ENODEV;
	if (g->mpu_who != 0x68)
		pr_warn(DRV_NAME ": WHO_AM_I 0x%02x - not a genuine MPU6050, "
			"continuing as register-compatible\n", g->mpu_who);

	ret = gy87_write(g->mpu, MPU_PWR_MGMT_1, 0x80);     /* reset       */
	if (ret)
		return ret;
	msleep(100);
	ret = gy87_write(g->mpu, MPU_PWR_MGMT_1, 0x01);     /* wake, PLL   */
	msleep(10);
	if (fifo_hz) {
		/* internal rate 1 kHz with the low-pass on; DLPF kept well
		 * below the Nyquist frequency of the chosen rate */
		u8 dlpf = fifo_hz <= 250 ? 0x03 : fifo_hz <= 500 ? 0x02 : 0x01;

		ret = ret ?: gy87_write(g->mpu, MPU_SMPLRT_DIV, 1000 / fifo_hz - 1);
		ret = ret ?: gy87_write(g->mpu, MPU_CONFIG, dlpf);
	} else {
		ret = ret ?: gy87_write(g->mpu, MPU_SMPLRT_DIV, 0x04);  /* 200 Hz */
		ret = ret ?: gy87_write(g->mpu, MPU_CONFIG, 0x03);      /* 44 Hz  */
	}
	ret = ret ?: gy87_write(g->mpu, MPU_GYRO_CONFIG, gsel << 3);
	ret = ret ?: gy87_write(g->mpu, MPU_ACCEL_CONFIG, asel << 3);
	/* connect the auxiliary bus to the main one: master off, bypass on */
	ret = ret ?: gy87_write(g->mpu, MPU_USER_CTRL, 0x00);
	ret = ret ?: gy87_write(g->mpu, MPU_INT_PIN_CFG, MPU_BYPASS_EN);
	msleep(10);
	return ret;
}

/* ---------------------------------------------------------- magnetometer */

static const char *mag_name(u32 t)
{
	switch (t) {
	case GY87_MAG_HMC5883L: return "HMC5883L";
	case GY87_MAG_QMC5883L: return "QMC5883L";
	case GY87_MAG_QMC5883P: return "QMC5883P";
	default:                return "none";
	}
}

/*
 * Each part is identified by its own ID register before it is written to:
 * writing another part's configuration into an unknown chip is how
 * sensors end up in odd modes.
 */
static void mag_probe(void)
{
	struct i2c_client *c;
	u8 id[3];

	/* HMC5883L: identification registers 0x0A..0x0C read "H43" */
	c = gy87_client(HMC_ADDR);
	if (c) {
		if (!gy87_read(c, 0x0A, id, 3) &&
		    id[0] == 'H' && id[1] == '4' && id[2] == '3') {
			gy87_write(c, 0x00, 0x78);  /* 8-sample avg, 75 Hz     */
			gy87_write(c, 0x01, 0x20);  /* +-1.3 Ga, 1090 LSB/Ga   */
			gy87_write(c, 0x02, 0x00);  /* continuous              */
			g->mag = c;
			g->mag_type = GY87_MAG_HMC5883L;
			g->mag_lsb_per_gauss = 1090;
			return;
		}
		i2c_unregister_device(c);
	}

	/* QMC5883P: chip ID register 0x00 reads 0x80 */
	c = gy87_client(QMCP_ADDR);
	if (c) {
		if (!gy87_read(c, 0x00, id, 1) && id[0] == 0x80) {
			/* LSB per gauss for RNG = 00 / 01 / 10 / 11 */
			static const s32 lsb[4] = { 1000, 2500, 3750, 15000 };
			static const int range_g[4] = { 30, 12, 8, 2 };
			u8 c1 = 0, c2 = 0;
			int tries;

			/*
			 * Configure, then READ BACK. On real modules the range
			 * write has been seen not to take, leaving the chip at
			 * its +-30 G default while the driver scaled for +-2 G:
			 * every reading came out fifteen times too small. So the
			 * scale is taken from what the chip reports, not from
			 * what was asked for.
			 */
			for (tries = 0; tries < 3; tries++) {
				gy87_write(c, 0x0B, 0x80);  /* soft reset          */
				msleep(50);
				gy87_write(c, 0x0A, 0x00);  /* suspend: config now */
				gy87_write(c, 0x29, 0x06);  /* axis sign, required */
				gy87_write(c, 0x0B, 0x0C);  /* +-2 G, set/reset on */
				gy87_write(c, 0x0A, 0xC7);  /* continuous, 50 Hz   */
				msleep(10);
				if (!gy87_read(c, 0x0A, &c1, 1) &&
				    !gy87_read(c, 0x0B, &c2, 1) &&
				    c1 == 0xC7 && (c2 & 0x0C) == 0x0C)
					break;
			}
			if (tries == 3)
				pr_warn(DRV_NAME ": QMC5883P did not accept the "
					"configuration (CTRL1 0x%02x CTRL2 0x%02x), "
					"scaling from what it reports\n", c1, c2);
			g->mag = c;
			g->mag_type = GY87_MAG_QMC5883P;
			g->mag_lsb_per_gauss = lsb[(c2 >> 2) & 3];
			pr_info(DRV_NAME ": QMC5883P range +-%dG (%d LSB/G)\n",
				range_g[(c2 >> 2) & 3],
				g->mag_lsb_per_gauss);
			return;
		}
		i2c_unregister_device(c);
	}

	/* QMC5883L: chip ID register 0x0D reads 0xFF */
	c = gy87_client(QMCL_ADDR);
	if (c) {
		if (!gy87_read(c, 0x0D, id, 1) && id[0] == 0xFF) {
			gy87_write(c, 0x0A, 0x80);  /* soft reset              */
			msleep(10);
			gy87_write(c, 0x0B, 0x01);  /* set/reset period        */
			gy87_write(c, 0x09, 0x1D);  /* OSR512 8G 200Hz cont.   */
			g->mag = c;
			g->mag_type = GY87_MAG_QMC5883L;
			g->mag_lsb_per_gauss = 3000;
			return;
		}
		i2c_unregister_device(c);
	}

	g->mag_type = GY87_MAG_NONE;
}

static inline s16 be16(const u8 *p) { return (s16)((p[0] << 8) | p[1]); }
static inline s16 le16(const u8 *p) { return (s16)((p[1] << 8) | p[0]); }

/* caller holds g->lock */
static int mag_read(s32 *m, u32 *flags)
{
	u8 b[6];
	int ret;

	switch (g->mag_type) {
	case GY87_MAG_HMC5883L:
		/* 0x03..0x08, big-endian, in the order X, Z, Y */
		ret = gy87_read(g->mag, 0x03, b, 6);
		if (ret)
			return ret;
		m[0] = be16(&b[0]);
		m[2] = be16(&b[2]);
		m[1] = be16(&b[4]);
		if (m[0] == -4096 || m[1] == -4096 || m[2] == -4096)
			*flags |= GY87_F_MAG_OVERFLOW;
		return 0;
	case GY87_MAG_QMC5883L:
		ret = gy87_read(g->mag, 0x00, b, 6);   /* little-endian X Y Z */
		break;
	case GY87_MAG_QMC5883P:
		ret = gy87_read(g->mag, 0x01, b, 6);   /* little-endian X Y Z */
		break;
	default:
		return -ENODEV;
	}
	if (ret)
		return ret;
	m[0] = le16(&b[0]);
	m[1] = le16(&b[2]);
	m[2] = le16(&b[4]);
	return 0;
}

/* ------------------------------------------------------------- barometer */

static int baro_probe(void)
{
	u8 id = 0, raw[22];
	int ret;

	g->baro = gy87_client(BMP_ADDR);
	if (!g->baro)
		return -ENODEV;
	ret = gy87_read(g->baro, BMP_CHIP_ID, &id, 1);
	if (ret || id != 0x55) {
		pr_warn(DRV_NAME ": no BMP180 at 0x77 (id 0x%02x, %d)\n", id, ret);
		goto fail;
	}
	ret = gy87_read(g->baro, BMP_CAL, raw, sizeof(raw));
	if (ret)
		goto fail;
	if (!bmp180_cal_valid(raw)) {
		pr_warn(DRV_NAME ": BMP180 calibration EEPROM looks blank\n");
		goto fail;
	}
	bmp180_parse_cal(raw, &g->cal);
	return 0;
fail:
	i2c_unregister_device(g->baro);
	g->baro = NULL;
	return -ENODEV;
}

/*
 * One temperature + pressure cycle, rescheduled every baro_period_ms.
 * The lock is held only around bus transactions, never across the
 * conversion waits, so IMU reads are not held up by the barometer.
 */
static void baro_work_fn(struct work_struct *w)
{
	u8 b[3];
	s32 ut, up, t, p;
	int ret;

	mutex_lock(&g->lock);
	ret = gy87_write(g->baro, BMP_CTRL, 0x2E);
	mutex_unlock(&g->lock);
	if (ret)
		goto again;
	usleep_range(BMP180_TEMP_US, BMP180_TEMP_US + 1000);

	mutex_lock(&g->lock);
	ret = gy87_read(g->baro, BMP_OUT, b, 2);
	if (!ret)
		ret = gy87_write(g->baro, BMP_CTRL, 0x34 + (baro_oss << 6));
	mutex_unlock(&g->lock);
	if (ret)
		goto again;
	ut = (b[0] << 8) | b[1];
	usleep_range(bmp180_press_us[baro_oss],
		     bmp180_press_us[baro_oss] + 1000);

	mutex_lock(&g->lock);
	ret = gy87_read(g->baro, BMP_OUT, b, 3);
	if (!ret) {
		up = ((b[0] << 16) | (b[1] << 8) | b[2]) >> (8 - baro_oss);
		bmp180_compensate(&g->cal, ut, up, baro_oss, &t, &p);
		/* anything outside the sensor's range is a bad transfer */
		if (p >= 30000 && p <= 110000) {
			g->baro_pa = p;
			g->baro_temp_dc = t;
			g->baro_valid = true;
		}
	}
	mutex_unlock(&g->lock);

again:
	if (!READ_ONCE(g->stopping))
		schedule_delayed_work(&g->baro_work,
				      msecs_to_jiffies(baro_period_ms));
}

/* --------------------------------------------------------------- sampling */

/* ------------------------------------------------------------------ FIFO */

/* (re)start the IMU FIFO; caller holds g->lock */
static int fifo_reset(void)
{
	int ret;

	ret = gy87_write(g->mpu, MPU_FIFO_EN, 0x00);
	ret = ret ?: gy87_write(g->mpu, MPU_USER_CTRL, 0x04);      /* reset */
	ret = ret ?: gy87_write(g->mpu, MPU_FIFO_EN, 0xF8);        /* T, G, A */
	ret = ret ?: gy87_write(g->mpu, MPU_USER_CTRL, 0x40);      /* enable */
	/* the first sample lands one period after the reset */
	g->t_start = ktime_get_ns() + g->period_ns;
	g->n_since = 0;
	g->gap = true;
	return ret;
}

static void ring_put(const struct gy87_sample *s)
{
	spin_lock(&g->ring_lock);
	g->ring[g->head & (RING_SIZE - 1)] = *s;
	g->head++;
	spin_unlock(&g->ring_lock);
}

/* drain the FIFO once: every sample gets its time from the IMU's own
 * sample clock (sample number x measured period), not from when it was
 * read - so a late drain shifts nothing */
static void fifo_drain(void)
{
	u8 cnt[2], st, b[MPU_FIFO_SAMPLE * 16];
	struct gy87_sample s;
	s32 mag[3] = { 0, 0, 0 };
	u32 mflags = 0, n, i, k, chunk;
	u64 now, t;
	int ret;

	u64 t0 = ktime_get_ns();

	mutex_lock(&g->lock);
	if (g->last_drain_ns) {
		u64 gap_us = div_u64(t0 - g->last_drain_ns, 1000);

		if (gap_us > g->max_drain_gap_us)
			g->max_drain_gap_us = (u32)min_t(u64, gap_us, U32_MAX);
	}
	g->last_drain_ns = t0;
	g->drains++;
	ret = gy87_read(g->mpu, MPU_INT_STATUS, &st, 1);
	ret = ret ?: gy87_read(g->mpu, MPU_FIFO_COUNTH, cnt, 2);
	now = ktime_get_ns();
	if (ret)
		goto out;
	n = ((u32)cnt[0] << 8) | cnt[1];
	if (n > g->max_fill)
		g->max_fill = n;
	if ((st & MPU_FIFO_OFLOW) || n > MPU_FIFO_BYTES - MPU_FIFO_SAMPLE) {
		g->fifo_resets++;
		fifo_reset();
		goto out;
	}
	n /= MPU_FIFO_SAMPLE;
	if (!n)
		goto out;
	if (g->mag && !mag_read(mag, &mflags))
		mflags |= GY87_F_MAG_VALID;

	/* the newest sample in the FIFO was made at most one period ago:
	 * keep the sample clock in step with the system clock. Long term:
	 * period = elapsed / samples; short term: nudge the start time by a
	 * sixteenth of the phase error, so read latency jitter stays out. */
	if (g->n_since + n > (u64)fifo_hz * 5) {
		u64 span = now - g->t_start + g->period_ns / 2;

		g->period_ns = div64_u64(span, g->n_since + n);
	}
	t = g->t_start + (g->n_since + n - 1) * g->period_ns + g->period_ns / 2;
	if (now > t)
		g->t_start += (now - t) >> 4;
	else
		g->t_start -= (t - now) >> 4;

	for (i = 0; i < n; i += chunk) {
		chunk = min_t(u32, n - i, 16);
		ret = gy87_read(g->mpu, MPU_FIFO_R_W, b, chunk * MPU_FIFO_SAMPLE);
		if (ret) {
			g->fifo_resets++;
			fifo_reset();
			break;
		}
		for (k = 0; k < chunk; k++) {
			const u8 *p = b + k * MPU_FIFO_SAMPLE;

			memset(&s, 0, sizeof(s));
			s.accel[0] = be16(&p[0]);
			s.accel[1] = be16(&p[2]);
			s.accel[2] = be16(&p[4]);
			s.mpu_temp = be16(&p[6]);
			s.gyro[0]  = be16(&p[8]);
			s.gyro[1]  = be16(&p[10]);
			s.gyro[2]  = be16(&p[12]);
			s.t_ns = g->t_start + g->n_since * g->period_ns;
			if (s.t_ns <= g->last_t)    /* never backwards */
				s.t_ns = g->last_t + 1;
			g->last_t = s.t_ns;
			g->n_since++;
			s.flags = mflags | GY87_F_FIFO;
			if (g->gap) {
				s.flags |= GY87_F_GAP;
				g->gap = false;
			}
			if (mflags & GY87_F_MAG_VALID)
				memcpy(s.mag, mag, sizeof(mag));
			if (g->baro_valid) {
				s.baro_pa = g->baro_pa;
				s.baro_temp_dc = g->baro_temp_dc;
				s.flags |= GY87_F_BARO_VALID;
			}
			s.accel_lsb_per_g = g->accel_lsb_per_g;
			s.gyro_lsb_per_dps_x10 = g->gyro_lsb_x10;
			s.mag_lsb_per_gauss = g->mag_lsb_per_gauss;
			s.mag_type = g->mag_type;
			s.mpu_who = g->mpu_who;
			s.seq = ++g->seq;
			ring_put(&s);
		}
	}
out:
	{
		u32 us = (u32)div_u64(ktime_get_ns() - t0, 1000);

		if (us > g->max_i2c_us)
			g->max_i2c_us = us;
	}
	mutex_unlock(&g->lock);
	wake_up_interruptible(&g->ring_wq);
}

/* how fast the bus moves bytes: decides which FIFO rate it can carry */
static u32 bus_speed(void)
{
	u8 b[14];
	u64 t0, dt;
	int i;

	mutex_lock(&g->lock);
	t0 = ktime_get_ns();
	for (i = 0; i < 20; i++)
		if (gy87_read(g->mpu, MPU_ACCEL_XOUT_H, b, 14))
			break;
	dt = ktime_get_ns() - t0;
	mutex_unlock(&g->lock);
	if (i < 20 || !dt)
		return 0;
	return (u32)div64_u64((u64)20 * 14 * NSEC_PER_SEC, dt);
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	int len;

	mutex_lock(&g->lock);
	len = scnprintf(buf, PAGE_SIZE,
			"fifo_hz %d\nsamples %llu\ndrains %llu\nresets %u\n"
			"max_drain_gap_us %u\nmax_fill_bytes %u\nmax_drain_us %u\n"
			"bus_bytes_per_s %u\nperiod_ns %llu\n",
			g->ring ? fifo_hz : 0, g->head, g->drains, g->fifo_resets,
			g->max_drain_gap_us, g->max_fill, g->max_i2c_us,
			g->bus_bytes_per_s, g->period_ns);
	/* the maxima are per reading: a monitor polling this file sees each
	 * interval's worst case */
	g->max_drain_gap_us = g->max_fill = g->max_i2c_us = 0;
	mutex_unlock(&g->lock);
	return len;
}
static DEVICE_ATTR_RO(stats);

static int fifo_thread(void *unused)
{
	while (!kthread_should_stop()) {
		fifo_drain();
		usleep_range(fifo_poll_ms * 1000, fifo_poll_ms * 1000 + 1000);
	}
	return 0;
}

static long gy87_batch(struct gy87_file *pf, unsigned long arg)
{
	struct gy87_batch b;
	u64 head, n, i;
	u32 lost = 0;

	if (!g->ring)
		return -ENODEV;            /* loaded with fifo_hz=0 */
	if (copy_from_user(&b, (void __user *)arg, sizeof(b)))
		return -EFAULT;
	if (b.max > 256)
		b.max = 256;
	if (READ_ONCE(g->head) == pf->rd && b.timeout_ms) {
		long r = wait_event_interruptible_timeout(g->ring_wq,
				READ_ONCE(g->head) != pf->rd,
				msecs_to_jiffies(min_t(u32, b.timeout_ms, 1000)));
		if (r < 0)
			return r;
	}
	spin_lock(&g->ring_lock);
	head = g->head;
	if (head - pf->rd > RING_SIZE) {      /* this reader fell behind */
		lost = (u32)min_t(u64, head - RING_SIZE - pf->rd, U32_MAX);
		pf->rd = head - RING_SIZE;
	}
	n = min_t(u64, head - pf->rd, b.max);
	for (i = 0; i < n; i++)
		pf->tmp[i] = g->ring[(pf->rd + i) & (RING_SIZE - 1)];
	spin_unlock(&g->ring_lock);
	if (lost && n)
		pf->tmp[0].flags |= GY87_F_GAP;
	if (n && copy_to_user(u64_to_user_ptr(b.buf), pf->tmp, n * sizeof(*pf->tmp)))
		return -EFAULT;
	pf->rd += n;
	b.count = (u32)n;
	b.lost = lost;
	if (copy_to_user((void __user *)arg, &b, sizeof(b)))
		return -EFAULT;
	return 0;
}

static int gy87_take(struct gy87_sample *s)
{
	u8 b[14];
	int ret;

	memset(s, 0, sizeof(*s));
	s->accel_lsb_per_g = g->accel_lsb_per_g;
	s->gyro_lsb_per_dps_x10 = g->gyro_lsb_x10;
	s->mag_lsb_per_gauss = g->mag_lsb_per_gauss;
	s->mag_type = g->mag_type;

	mutex_lock(&g->lock);
	ret = gy87_read(g->mpu, MPU_ACCEL_XOUT_H, b, 14);
	s->t_ns = ktime_get_ns();
	if (!ret) {
		s->accel[0] = be16(&b[0]);
		s->accel[1] = be16(&b[2]);
		s->accel[2] = be16(&b[4]);
		s->mpu_temp = be16(&b[6]);
		s->gyro[0]  = be16(&b[8]);
		s->gyro[1]  = be16(&b[10]);
		s->gyro[2]  = be16(&b[12]);
		if (g->mag && !mag_read(s->mag, &s->flags))
			s->flags |= GY87_F_MAG_VALID;
		if (g->baro_valid) {
			s->baro_pa = g->baro_pa;
			s->baro_temp_dc = g->baro_temp_dc;
			s->flags |= GY87_F_BARO_VALID;
		}
		s->seq = ++g->seq;
	}
	mutex_unlock(&g->lock);
	s->mpu_who = g->mpu_who;
	return ret;
}

/* MPU die temperature in milli-degrees; the 6500-family clones scale
 * differently from a genuine 6050 */
static s32 mpu_temp_mc(s32 raw)
{
	if (g->mpu_who == 0x68)
		return raw * 1000 / 340 + 36530;
	return raw * 1000 / 334 + 21000;
}

static int gy87_format(const struct gy87_sample *s, char *buf, size_t n)
{
	s32 a = s->accel_lsb_per_g, gl = s->gyro_lsb_per_dps_x10;
	s32 ml = s->mag_lsb_per_gauss ? s->mag_lsb_per_gauss : 1;
	int len;

	len = scnprintf(buf, n,
		"seq=%u ax_mg=%d ay_mg=%d az_mg=%d "
		"gx_mdps=%d gy_mdps=%d gz_mdps=%d t_mpu_mC=%d",
		s->seq,
		s->accel[0] * 1000 / a, s->accel[1] * 1000 / a,
		s->accel[2] * 1000 / a,
		s->gyro[0] * 10000 / gl, s->gyro[1] * 10000 / gl,
		s->gyro[2] * 10000 / gl,
		mpu_temp_mc(s->mpu_temp));
	if (s->flags & GY87_F_MAG_VALID)
		len += scnprintf(buf + len, n - len,
			" mx_mG=%d my_mG=%d mz_mG=%d%s",
			s->mag[0] * 1000 / ml, s->mag[1] * 1000 / ml,
			s->mag[2] * 1000 / ml,
			(s->flags & GY87_F_MAG_OVERFLOW) ? " mag=overflow" : "");
	if (s->flags & GY87_F_BARO_VALID)
		len += scnprintf(buf + len, n - len, " p_Pa=%d t_baro_dC=%d",
				 s->baro_pa, s->baro_temp_dc);
	len += scnprintf(buf + len, n - len, "\n");
	return len;
}

/* --------------------------------------------------------- file operations */

static int gy87_open(struct inode *inode, struct file *f)
{
	struct gy87_file *pf = kzalloc(sizeof(*pf), GFP_KERNEL);

	if (!pf)
		return -ENOMEM;
	if (g->ring) {
		pf->tmp = kmalloc_array(256, sizeof(*pf->tmp), GFP_KERNEL);
		if (!pf->tmp) {
			kfree(pf);
			return -ENOMEM;
		}
		pf->rd = READ_ONCE(g->head);       /* a new reader starts at now */
	}
	f->private_data = pf;
	/* a sensor stream has no position to seek to */
	return stream_open(inode, f);
}

static int gy87_release(struct inode *inode, struct file *f)
{
	struct gy87_file *pf = f->private_data;

	kfree(pf->tmp);
	kfree(pf);
	return 0;
}

static ssize_t gy87_fread(struct file *f, char __user *ubuf, size_t n,
			  loff_t *pos)
{
	struct gy87_file *pf = f->private_data;
	struct gy87_sample s;
	char line[256];
	int hz = clamp(READ_ONCE(rate_hz), 1, 200);
	u64 period = div_u64(NSEC_PER_SEC, hz);
	u64 now = ktime_get_ns();
	int len, ret;

	if (pf->next_ns > now) {
		unsigned int ms;

		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ms = (unsigned int)div_u64(pf->next_ns - now, NSEC_PER_MSEC) + 1;
		if (msleep_interruptible(ms))
			return -EINTR;
		now = ktime_get_ns();
	}
	/* schedule the next line; if we fell behind, do not burst to catch up */
	pf->next_ns = max(pf->next_ns + period, now);

	ret = gy87_take(&s);
	if (ret)
		return ret;
	len = gy87_format(&s, line, sizeof(line));
	if (n < (size_t)len)
		return -EINVAL;         /* one whole line or nothing */
	if (copy_to_user(ubuf, line, len))
		return -EFAULT;
	return len;
}

static long gy87_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct gy87_sample s;
	int ret;

	if (cmd == GY87_IOC_BATCH)
		return gy87_batch(f->private_data, arg);
	if (cmd != GY87_IOC_SAMPLE)
		return -ENOTTY;
	ret = gy87_take(&s);
	if (ret)
		return ret;
	if (copy_to_user((void __user *)arg, &s, sizeof(s)))
		return -EFAULT;
	return 0;
}

static const struct file_operations gy87_fops = {
	.owner          = THIS_MODULE,
	.open           = gy87_open,
	.release        = gy87_release,
	.read           = gy87_fread,
	.unlocked_ioctl = gy87_ioctl,
	.compat_ioctl   = compat_ptr_ioctl,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
	.llseek         = no_llseek,   /* removed in 6.12; stream_open covers it */
#endif
};

/* ----------------------------------------------------------- init / exit */

static void gy87_drop_clients(void)
{
	if (g->baro)
		i2c_unregister_device(g->baro);
	if (g->mag)
		i2c_unregister_device(g->mag);
	if (g->mpu)
		i2c_unregister_device(g->mpu);
	g->baro = g->mag = g->mpu = NULL;
}

static int __init gy87_init(void)
{
	int ret;

	if (baro_oss < 0 || baro_oss > 3)
		baro_oss = 1;
	if (baro_period_ms < 30)
		baro_period_ms = 30;
	if (fifo_hz)
		fifo_hz = 1000 / (1000 / clamp(fifo_hz, 50, 1000));  /* what the IMU can make */
	if (fifo_poll_ms < 2 || fifo_poll_ms > 100)
		fifo_poll_ms = 10;

	g = kzalloc(sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	mutex_init(&g->lock);
	INIT_DELAYED_WORK(&g->baro_work, baro_work_fn);
	spin_lock_init(&g->ring_lock);
	init_waitqueue_head(&g->ring_wq);

	g->adap = i2c_get_adapter(bus);
	if (!g->adap) {
		pr_err(DRV_NAME ": no i2c-%d adapter\n", bus);
		ret = -ENODEV;
		goto err_free;
	}

	g->mpu = gy87_client(MPU_ADDR);
	if (!g->mpu) {
		/* EBUSY here means another driver already owns 0x68 */
		pr_err(DRV_NAME ": cannot claim 0x%02x on i2c-%d\n",
		       MPU_ADDR, bus);
		ret = -EBUSY;
		goto err_adap;
	}
	ret = mpu_init();
	if (ret)
		goto err_clients;

	mag_probe();
	if (baro_probe())
		pr_warn(DRV_NAME ": continuing without barometer\n");

	ret = alloc_chrdev_region(&g->devt, 0, 1, DRV_NAME);
	if (ret)
		goto err_clients;
	cdev_init(&g->cdev, &gy87_fops);
	g->cdev.owner = THIS_MODULE;
	ret = cdev_add(&g->cdev, g->devt, 1);
	if (ret)
		goto err_region;

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 4, 0)
	g->cls = class_create(DRV_NAME);
#else
	g->cls = class_create(THIS_MODULE, DRV_NAME);
#endif
	if (IS_ERR(g->cls)) {
		ret = PTR_ERR(g->cls);
		goto err_cdev;
	}
	g->dev = device_create(g->cls, NULL, g->devt, NULL, DRV_NAME);
	if (IS_ERR(g->dev)) {
		ret = PTR_ERR(g->dev);
		goto err_class;
	}

	if (g->baro)
		schedule_delayed_work(&g->baro_work, 0);

	g->bus_bytes_per_s = bus_speed();
	if (fifo_hz && g->bus_bytes_per_s) {
		/* the FIFO may take at most half of the bus: the rest is for the
		 * magnetometer, the barometer and the overhead of each transfer */
		/* only rates that divide into whole 100-Hz samples downstream */
		static const int rates[] = { 1000, 500, 200, 100 };
		int want = fifo_hz;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(rates); i++)
			if (rates[i] <= want &&
			    (u32)rates[i] * MPU_FIFO_SAMPLE * 2 <= g->bus_bytes_per_s)
				break;
		fifo_hz = i < ARRAY_SIZE(rates) ? rates[i] : 100;
		if (fifo_hz != want)
			pr_warn(DRV_NAME ": bus moves %u B/s - FIFO lowered from %d to %d Hz\n",
				g->bus_bytes_per_s, want, fifo_hz);
		/* the IMU's rate registers were set for the requested rate */
		mutex_lock(&g->lock);
		gy87_write(g->mpu, MPU_SMPLRT_DIV, 1000 / fifo_hz - 1);
		gy87_write(g->mpu, MPU_CONFIG, fifo_hz <= 250 ? 0x03 : fifo_hz <= 500 ? 0x02 : 0x01);
		mutex_unlock(&g->lock);
	}
	if (fifo_hz) {
		g->period_ns = (u64)(1000 / fifo_hz) * NSEC_PER_MSEC;
		g->ring = vzalloc(RING_SIZE * sizeof(*g->ring));
		if (g->ring) {
			mutex_lock(&g->lock);
			ret = fifo_reset();
			mutex_unlock(&g->lock);
			if (!ret) {
				g->fifo_task = kthread_run(fifo_thread, NULL, "gy87-fifo");
				if (IS_ERR(g->fifo_task)) {
					g->fifo_task = NULL;
					ret = -ENOMEM;
				} else {
					/* real-time priority: a busy system must not
					 * keep the FIFO from being drained */
					sched_set_fifo(g->fifo_task);
				}
			}
			if (ret) {
				vfree(g->ring);
				g->ring = NULL;
			}
		}
		if (!g->ring)
			pr_warn(DRV_NAME ": FIFO not started, single-sample mode only\n");
		ret = 0;
	}

	pr_info(DRV_NAME ": /dev/%s (%d:%d) on i2c-%d - MPU WHO_AM_I 0x%02x "
		"+-%dg +-%ddps, magnetometer %s, barometer %s\n",
		DRV_NAME, MAJOR(g->devt), MINOR(g->devt), bus, g->mpu_who,
		accel_fs, gyro_fs, mag_name(g->mag_type),
		g->baro ? "BMP180" : "none");
	if (g->ring)
		pr_info(DRV_NAME ": FIFO %d Hz, drained every %d ms, ring %d samples, bus %u B/s\n",
			fifo_hz, fifo_poll_ms, RING_SIZE, g->bus_bytes_per_s);
	if (device_create_file(g->dev, &dev_attr_stats))
		pr_warn(DRV_NAME ": no stats file\n");
	return 0;

err_class:
	class_destroy(g->cls);
err_cdev:
	cdev_del(&g->cdev);
err_region:
	unregister_chrdev_region(g->devt, 1);
err_clients:
	gy87_drop_clients();
err_adap:
	i2c_put_adapter(g->adap);
err_free:
	kfree(g);
	g = NULL;
	return ret;
}

static void __exit gy87_exit(void)
{
	WRITE_ONCE(g->stopping, true);
	if (g->fifo_task)
		kthread_stop(g->fifo_task);
	if (g->ring) {
		mutex_lock(&g->lock);
		gy87_write(g->mpu, MPU_FIFO_EN, 0x00);
		gy87_write(g->mpu, MPU_USER_CTRL, 0x00);
		mutex_unlock(&g->lock);
	}
	cancel_delayed_work_sync(&g->baro_work);
	device_remove_file(g->dev, &dev_attr_stats);
	device_destroy(g->cls, g->devt);
	class_destroy(g->cls);
	cdev_del(&g->cdev);
	unregister_chrdev_region(g->devt, 1);
	gy87_drop_clients();
	i2c_put_adapter(g->adap);
	vfree(g->ring);
	kfree(g);
	g = NULL;
}

module_init(gy87_init);
module_exit(gy87_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Artem");
MODULE_DESCRIPTION("GY-87 (MPU6050 + HMC/QMC5883 + BMP180) character driver");
