/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * cubo_compat.h - Kernel / userspace portability layer for libcubo
 */
#ifndef CUBO_COMPAT_H
#define CUBO_COMPAT_H

#ifdef __KERNEL__

#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <linux/time64.h>
#include <linux/types.h>
#include <linux/version.h>
#if LINUX_VERSION_CODE >= KERNEL_VERSION(5, 10, 0)
#include <linux/minmax.h>
#endif

typedef u8  cubo_u8;
typedef u16 cubo_u16;
typedef u32 cubo_u32;
typedef s32 cubo_s32;
typedef u64 cubo_u64;

#define cubo_min(a, b)		min_t(typeof(a), (a), (b))
#define cubo_max(a, b)		max_t(typeof(a), (a), (b))
#define cubo_clamp(v, lo, hi)	clamp_t(typeof(v), (v), (lo), (hi))

static inline cubo_u64 cubo_div_u64(cubo_u64 dividend, cubo_u64 divisor)
{
	return div64_u64(dividend, divisor);
}

static inline cubo_u64 cubo_div_u64_u32(cubo_u64 dividend, cubo_u32 divisor)
{
	return div_u64(dividend, divisor);
}

#define cubo_memset(p, v, n)	memset((p), (v), (n))

#else /* !__KERNEL__ */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

typedef uint8_t  cubo_u8;
typedef uint16_t cubo_u16;
typedef uint32_t cubo_u32;
typedef int32_t  cubo_s32;
typedef uint64_t cubo_u64;

#define cubo_min(a, b) ({ \
	typeof(a) _a = (a); \
	typeof(b) _b = (b); \
	_a < _b ? _a : (typeof(a))_b; \
})

#define cubo_max(a, b) ({ \
	typeof(a) _a = (a); \
	typeof(b) _b = (b); \
	_a > _b ? _a : (typeof(a))_b; \
})

#define cubo_clamp(v, lo, hi) ({ \
	typeof(v) _v = (v); \
	typeof(v) _lo = (typeof(v))(lo); \
	typeof(v) _hi = (typeof(v))(hi); \
	_v < _lo ? _lo : (_v > _hi ? _hi : _v); \
})

static inline cubo_u64 cubo_div_u64(cubo_u64 dividend, cubo_u64 divisor)
{
	return dividend / divisor;
}

static inline cubo_u64 cubo_div_u64_u32(cubo_u64 dividend, cubo_u32 divisor)
{
	return dividend / divisor;
}

#define cubo_memset(p, v, n)	memset((p), (v), (n))

#ifndef U32_MAX
#define U32_MAX		((cubo_u32)~0U)
#endif

#ifndef U16_MAX
#define U16_MAX		((cubo_u16)~0U)
#endif

#ifndef USEC_PER_SEC
#define USEC_PER_SEC	1000000L
#endif

#ifndef USEC_PER_MSEC
#define USEC_PER_MSEC	1000L
#endif

#endif /* __KERNEL__ */

#endif /* CUBO_COMPAT_H */
