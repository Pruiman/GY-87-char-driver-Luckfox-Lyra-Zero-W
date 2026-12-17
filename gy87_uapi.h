/* SPDX-License-Identifier: GPL-2.0 */
/*
 * gy87_uapi.h - interface of the GY-87 character driver.
 *
 * Shared by the kernel module and by userspace, so the record layout can
 * never drift between the two. Only fixed-width types, no padding holes:
 * the struct is 88 bytes on every architecture.
 */
#ifndef GY87_UAPI_H
#define GY87_UAPI_H

#include <linux/types.h>
#include <linux/ioctl.h>

/* which magnetometer the driver found behind the MPU6050 bypass */
#define GY87_MAG_NONE       0
#define GY87_MAG_HMC5883L   1   /* 0x1E */
#define GY87_MAG_QMC5883L   2   /* 0x0D */
#define GY87_MAG_QMC5883P   3   /* 0x2C */

/* flags */
#define GY87_F_MAG_VALID    (1u << 0)   /* mag[] holds a fresh reading   */
#define GY87_F_BARO_VALID   (1u << 1)   /* baro_* hold a valid reading   */
#define GY87_F_MAG_OVERFLOW (1u << 2)   /* magnetometer saturated        */
#define GY87_F_FIFO         (1u << 3)   /* from the IMU FIFO: t_ns comes
					 * from its sample clock          */
#define GY87_F_GAP          (1u << 4)   /* samples were lost right before
					 * this one (FIFO overflow, or the
					 * reader fell more than the ring
					 * behind)                         */

struct gy87_sample {
	__u64 t_ns;              /* CLOCK_MONOTONIC, when the IMU was read  */

	__s32 accel[3];          /* raw counts, X Y Z                       */
	__s32 gyro[3];           /* raw counts, X Y Z                       */
	__s32 mpu_temp;          /* raw counts                              */

	__s32 mag[3];            /* raw counts, X Y Z (order normalised)    */

	__s32 baro_pa;           /* pressure, Pa (compensated)              */
	__s32 baro_temp_dc;      /* temperature, 0.1 degC (compensated)     */

	__u32 flags;

	/* scale factors, so userspace needs no knowledge of the config */
	__s32 accel_lsb_per_g;       /* 16384 / 8192 / 4096 / 2048          */
	__s32 gyro_lsb_per_dps_x10;  /* 1310 / 655 / 328 / 164              */
	__s32 mag_lsb_per_gauss;     /* depends on the part and its range   */
	__u32 mag_type;              /* GY87_MAG_*                           */

	__u32 seq;                   /* increments on every sample taken    */

	/* WHO_AM_I of the IMU. Genuine MPU6050 answers 0x68; the 6500-family
	 * clones found on many modules answer otherwise and scale their die
	 * temperature differently - which matters to thermal calibration. */
	__u32 mpu_who;
	__u32 reserved;
};

#define GY87_IOC_MAGIC   'g'
/* fill a struct gy87_sample with a fresh reading */
#define GY87_IOC_SAMPLE  _IOR(GY87_IOC_MAGIC, 1, struct gy87_sample)

/*
 * Every sample the IMU produced since the last call, in order, from the
 * driver's ring (module parameter fifo_hz > 0). The first call after
 * open() starts at "now". Waits up to timeout_ms for the first sample.
 * buf points to max struct gy87_sample; count = how many were written;
 * lost = how many this reader missed (it fell more than the ring behind).
 * 24 bytes, no padding.
 */
struct gy87_batch {
	__u64 buf;
	__u32 max;
	__u32 count;
	__u32 lost;
	__u32 timeout_ms;
};
#define GY87_IOC_BATCH   _IOWR(GY87_IOC_MAGIC, 2, struct gy87_batch)

#endif /* GY87_UAPI_H */
