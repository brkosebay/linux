// SPDX-License-Identifier: GPL-2.0-only OR MIT
/*
 * Apple Maggie FPGA: the Taptic Engine calibration
 *
 * iOS's AppleMaggieArcAudio derives Maggie's control loop registers from the
 * unit's two factory blobs, which iBoot puts into the Apple device tree from
 * syscfg and m1n1 passes on:
 *
 *   PSCl (0x250 bytes, magic "vibe"): the position sensor's table and two
 *        values (registers 0x1000-0x10ff, 0x27, 0x18);
 *   TCal (0x50 bytes): single-precision floats; word 3 is the actuator's
 *        resonance in Hz, word 1 scales its drive.
 *
 * The resonance selects a row of tables inside AppleMaggieARCAudio (46
 * resonances, 110 to 155 Hz; 13 tables per bitstream variant, 12 common
 * ones), whose __TEXT,__const section the firmware recipe installs as it is.
 * The tables lie between the resonance keys and the bitstream, which starts
 * with 0xff 0x00 "Lattice".
 *
 * The arithmetic is single precision, step for step as in the kext, with
 * its square root (fsqrt) and its rounding (frinta, ties away from zero),
 * so this file is built with the kernel's floating point flags.
 */

#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "maggie-cal.h"

#define F0_KEYS			46
#define F0_FIRST		110
#define TABLE_BYTES		(2 * F0_KEYS)
#define TABLES			38	/* after the keys, before the bitstream */
#define SET_TABLES		13	/* registers 0x19..0x25 */
#define COMMON_FIRST		SET_TABLES
#define D11_FIRST		(SET_TABLES + ARRAY_SIZE(maggie_common_regs))
#define GAIN_TABLE		11	/* common table of register 0x16 */

#define REG_COEFFICIENTS	0x0000
#define REG_SENSOR_TABLE	0x1000
#define PSCL_MAGIC		0x76696265	/* "vibe", little-endian */
#define PSCL_MAGIC_SWAPPED	0x65626976
#define PSCL_SENSOR_TABLE	0x44
#define PSCL_SENSOR_OFFSET	0x248
#define PSCL_SENSOR_SCALE	0x24a
#define PSCL_SUM		0x24e
#define TCAL_SUM		0x4e

/* The common tables, in the order iOS writes their registers */
static const u8 maggie_common_regs[] = {
	0x05, 0x06, 0x07, 0x08, 0x09, 0x44, 0x45, 0x0a, 0x0b, 0x11, 0x12, 0x16,
};

#ifdef __aarch64__

/* AppleMaggieArcAudio's three constants, as IEEE single precision */
#define C_DRIVE		0x40a9999a	/* 5.3 */
#define C_SENSOR	0x397e6e66	/* 0.00024261474 */
#define C_LIMIT		0x4580ce17	/* 4121.7612 */

static float maggie_float(u32 bits)
{
	float f;

	memcpy(&f, &bits, sizeof(f));
	return f;
}

static float maggie_sqrtf(float x)
{
	float r;

	asm("fsqrt %s0, %s1" : "=w" (r) : "w" (x));
	return r;
}

static float maggie_roundf(float x)
{
	float r;

	asm("frinta %s0, %s1" : "=w" (r) : "w" (x));
	return r;
}

/* The kext converts with fcvtzs/fcvtzu; refuse what they would saturate. */
static bool maggie_to_s32(float x, s32 *v)
{
	if (!(x > -2147483648.0f && x < 2147483648.0f))
		return false;
	*v = (s32)x;
	return true;
}

struct maggie_cal_math {
	u32 tcal_word1, tcal_word3;	/* IEEE single */
	u16 sensor_scale;
	const u8 *keys, *gains;		/* le16 x 46 */
	unsigned int f0, row;
	u16 drive, inv_gain, limit, limit2;
};

static int maggie_cal_math(struct maggie_cal_math *m)
{
	float a, div, d, f0, g, x;
	unsigned int i;
	s32 v;

	a = maggie_sqrtf(maggie_float(m->tcal_word1) * maggie_float(C_DRIVE));
	if (!(a >= 0.0f))
		return -EINVAL;
	div = (float)m->sensor_scale * 0.0009765625f * maggie_float(C_SENSOR);
	d = a / div;
	if (!(d >= 0.0f && d < 4294967296.0f))
		return -ERANGE;
	m->drive = ((u32)d >> 1) & 0xffff;

	f0 = maggie_roundf(maggie_float(m->tcal_word3));
	if (!maggie_to_s32(f0, &v))
		return -ERANGE;
	for (i = 0; i < F0_KEYS; i++)
		if ((s16)get_unaligned_le16(m->keys + 2 * i) == v)
			break;
	if (i == F0_KEYS)
		return -ENOENT;
	m->f0 = v;
	m->row = i;

	g = (float)(s16)get_unaligned_le16(m->gains + 2 * i) * 0.001953125f;
	if (g == 0.0f)
		return -EINVAL;
	if (!maggie_to_s32(1.0f / g * 16384.0f, &v))
		return -ERANGE;
	m->inv_gain = v;
	x = maggie_roundf(d / g);
	if (!maggie_to_s32(x, &v))
		return -ERANGE;
	m->limit = v;
	x = maggie_roundf(a * maggie_float(C_LIMIT));
	if (!maggie_to_s32(x, &v))
		return -ERANGE;
	m->limit2 = v;
	return 0;
}

#else

struct maggie_cal_math {
	u32 tcal_word1, tcal_word3;
	u16 sensor_scale;
	const u8 *keys, *gains;
	unsigned int f0, row;
	u16 drive, inv_gain, limit, limit2;
};

static int maggie_cal_math(struct maggie_cal_math *m)
{
	return -EOPNOTSUPP;
}

#endif

/* The resonance keys, unique, followed by the tables and the bitstream */
static const u8 *maggie_find_tables(const u8 *data, size_t len)
{
	static const u8 lattice[] = { 0xff, 0x00, 'L', 'a', 't', 't', 'i', 'c', 'e' };
	const size_t span = TABLE_BYTES * (1 + TABLES);
	const u8 *found = NULL;
	size_t off;
	int i;

	if (len < span + sizeof(lattice))
		return NULL;
	for (off = 0; off + span + sizeof(lattice) <= len; off += 2) {
		for (i = 0; i < F0_KEYS; i++)
			if (get_unaligned_le16(data + off + 2 * i) != F0_FIRST + i)
				break;
		if (i < F0_KEYS)
			continue;
		if (memcmp(data + off + span, lattice, sizeof(lattice)))
			continue;
		if (found)
			return NULL;
		found = data + off;
	}
	return found;
}

static __le16 *maggie_emit(__le16 *p, u16 reg, const u8 *le_vals, unsigned int count)
{
	unsigned int i;

	*p++ = cpu_to_le16(reg);
	*p++ = cpu_to_le16(count);
	for (i = 0; i < count; i++)
		*p++ = cpu_to_le16(get_unaligned_le16(le_vals + 2 * i));
	return p;
}

static __le16 *maggie_emit1(__le16 *p, u16 reg, u16 val)
{
	*p++ = cpu_to_le16(reg);
	*p++ = cpu_to_le16(1);
	*p++ = cpu_to_le16(val);
	return p;
}

static u16 maggie_sum(const u8 *data, size_t len)
{
	u16 sum = 0;

	while (len--)
		sum += *data++;
	return sum;
}

int maggie_cal_build(const struct maggie_cal_in *in, __le16 *prog,
		     struct maggie_cal_out *out)
{
	struct maggie_cal_math m = {};
	u8 pscl[MAGGIE_PSCL_LEN];
	const u8 *tables, *set;
	__le16 *p = prog;
	unsigned int i;
	u32 magic;
	int ret;

	/* PSCl: either byte order, as the kext takes it */
	magic = get_unaligned_le32(in->pscl);
	if (magic == PSCL_MAGIC) {
		memcpy(pscl, in->pscl, sizeof(pscl));
	} else if (magic == PSCL_MAGIC_SWAPPED) {
		for (i = 0; i < sizeof(pscl); i += 4)
			put_unaligned_le32(get_unaligned_be32(in->pscl + i), pscl + i);
	} else {
		return -EINVAL;
	}
	if ((u16)(maggie_sum(pscl, PSCL_SUM) + get_unaligned_le16(pscl + PSCL_SUM)))
		return -EINVAL;
	/* TCal carries a checksum from version 8 on */
	if (get_unaligned_le32(in->tcal) >= 8 &&
	    (u16)(maggie_sum(in->tcal, TCAL_SUM) + get_unaligned_le16(in->tcal + TCAL_SUM)))
		return -EINVAL;

	tables = maggie_find_tables(in->tuning, in->tuning_len);
	if (!tables)
		return -ENODEV;
	set = tables + TABLE_BYTES *
		(1 + (in->set == MAGGIE_CAL_SET_D11 ? D11_FIRST : 0));

	m.tcal_word1 = get_unaligned_le32(in->tcal + 4);
	m.tcal_word3 = get_unaligned_le32(in->tcal + 12);
	m.sensor_scale = get_unaligned_le16(pscl + PSCL_SENSOR_SCALE);
	m.keys = tables;
	m.gains = tables + TABLE_BYTES * (1 + COMMON_FIRST + GAIN_TABLE);
	ret = maggie_cal_math(&m);
	if (ret)
		return ret;

	/* AppleMaggieArcAudio's order */
	p = maggie_emit(p, REG_COEFFICIENTS, in->coefficients, MAGGIE_COEFFICIENTS_LEN / 2);
	p = maggie_emit(p, REG_SENSOR_TABLE, pscl + PSCL_SENSOR_TABLE, 0x100);
	p = maggie_emit(p, 0x27, pscl + PSCL_SENSOR_OFFSET, 1);
	p = maggie_emit1(p, 0x18, m.sensor_scale);
	p = maggie_emit1(p, 0x10, m.drive);
	p = maggie_emit1(p, 0x17, -m.drive);
	for (i = 0; i < ARRAY_SIZE(maggie_common_regs); i++)
		p = maggie_emit(p, maggie_common_regs[i],
				tables + TABLE_BYTES * (1 + COMMON_FIRST + i) + 2 * m.row, 1);
	for (i = 0; i < SET_TABLES; i++)
		p = maggie_emit(p, 0x19 + i, set + TABLE_BYTES * i + 2 * m.row, 1);
	p = maggie_emit1(p, 0x15, m.inv_gain);
	p = maggie_emit1(p, 0x40, m.limit);
	p = maggie_emit1(p, 0x41, -m.limit);
	p = maggie_emit1(p, 0x42, m.limit2);
	p = maggie_emit1(p, 0x43, -m.limit2);

	out->f0 = m.f0;
	out->row = m.row;
	out->writes = 0x100 + 0x100 + 4 + ARRAY_SIZE(maggie_common_regs) + SET_TABLES + 5;
	return p - prog;
}
