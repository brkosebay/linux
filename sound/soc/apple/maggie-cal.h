/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Apple Maggie FPGA: the Taptic Engine calibration, as iOS's
 * AppleMaggieArcAudio computes it
 */
#ifndef _SND_SOC_APPLE_MAGGIE_CAL_H_
#define _SND_SOC_APPLE_MAGGIE_CAL_H_

#include <linux/types.h>

#define MAGGIE_COEFFICIENTS_LEN		512	/* bytes: 256 registers from 0 */
#define MAGGIE_PSCL_LEN			0x250	/* the unit's syscfg PSCl */
#define MAGGIE_TCAL_LEN			0x50	/* the unit's syscfg TCal */

/* Register program words: records of register, count, values (le16) */
#define MAGGIE_CAL_PROG_WORDS		618

enum maggie_cal_set {
	MAGGIE_CAL_SET_D10,	/* firmware-name MaggieBitstream_D10.bin */
	MAGGIE_CAL_SET_D11,	/* MaggieBitstream_D11.bin, the 7 Plus */
};

struct maggie_cal_in {
	const u8 *coefficients;		/* MAGGIE_COEFFICIENTS_LEN bytes */
	const u8 *pscl;			/* MAGGIE_PSCL_LEN bytes */
	const u8 *tcal;			/* MAGGIE_TCAL_LEN bytes */
	const u8 *tuning;		/* AppleMaggieARCAudio's __TEXT,__const */
	size_t tuning_len;
	enum maggie_cal_set set;
};

struct maggie_cal_out {
	unsigned int f0;		/* the actuator's resonance, Hz */
	unsigned int row;		/* its row in the f0 tables */
	unsigned int writes;		/* registers the program writes */
};

/*
 * Checks the unit's calibration blobs as iOS does and writes the program
 * that AppleMaggieArcAudio's configuration writes after its fixed values:
 * the coefficients first, then the calibration. @prog holds
 * MAGGIE_CAL_PROG_WORDS words. Uses single-precision floating point: call
 * it between kernel_fpu_begin() and kernel_fpu_end().
 *
 * Return: the number of words written, or a negative error: -EINVAL for a
 * damaged blob, -ENOENT for a resonance without a table row (iOS refuses
 * these too), -ENODEV when @tuning holds no f0 tables, -ERANGE for values
 * the registers cannot hold, -EOPNOTSUPP on an architecture this was not
 * written for.
 */
int maggie_cal_build(const struct maggie_cal_in *in, __le16 *prog,
		     struct maggie_cal_out *out);

#endif /* _SND_SOC_APPLE_MAGGIE_CAL_H_ */
