// SPDX-License-Identifier: GPL-3.0-only
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif

// ESP32-S31 uses the RISC-V PIE instruction set. The Xtensa EE
// instructions used on an S3 and the standard RISC-V V ISA don't apply.
#if defined(CONFIG_IDF_TARGET_ESP32S31) && !defined(CONFIG_FREERTOS_UNICORE) && defined(__riscv_xespv) && defined(__riscv_xesploop) && !defined(GEA_THREE_DISABLE_PIE)
#define GEA_THREE_PIE 1
#include "esp_attr.h"
#include "esp_cpu.h"
#else
#define GEA_THREE_PIE 0
#endif

#if GEA_THREE_PIE && __has_include("hal/cache_hal.h")
#include <atomic>
#include "esp_memory_utils.h"
#include "hal/cache_hal.h"
#include "hal/cache_ll.h"
#include "soc/cache_reg.h"
#define GEA_THREE_PRELOAD 1
#else
#define GEA_THREE_PRELOAD 0
#endif

namespace gea::three::pie {

struct Fragments;

#if GEA_THREE_PRELOAD
// Both cores use the same manual L1 data preloader. Serialize just
// the submission. A busy engine can ignore a hint without stalling
// the other core. Join before releasing or resizing the storage.
struct Preload {
	inline static std::atomic_flag submitting = ATOMIC_FLAG_INIT;
	bool pending = false;
	void join()
	{
		if (pending) cache_hal_preload_wait_done(CACHE_LL_LEVEL_EXT_MEM, CACHE_TYPE_DATA);
		pending = false;
	}
	~Preload() { join(); }
	template<class T>
	inline __attribute__((always_inline)) void start(const T *data, std::size_t count)
	{
		if (!esp_ptr_external_ram(data)) return;
		constexpr unsigned line = CONFIG_CACHE_L1_DCACHE_LINE_SIZE;
		const auto first = reinterpret_cast<std::uintptr_t>(data) & ~(line - 1u);
		const auto end = (reinterpret_cast<std::uintptr_t>(data + count) + line - 1u) & ~(line - 1u);
		if (submitting.test_and_set(std::memory_order_acquire)) return;
		if (REG_GET_BIT(CACHE_L1_DCACHE_PRELOAD_CTRL_REG, CACHE_L1_DCACHE_PRELOAD_DONE)) {
			cache_hal_preload(CACHE_LL_LEVEL_EXT_MEM, CACHE_TYPE_DATA, first, end - first, CACHE_PRELOAD_ORDER_ASCENDING);
			pending = true;
		}
		submitting.clear(std::memory_order_release);
	}
};
#endif

// Each lane is one attribute. The first three lanes include the 565
// rounding bias. Depth retains all 31 bits.
struct alignas(16) Span {
	std::int32_t r, g, b, z;
	std::int32_t dr, dg, db, dz;
};

// Prove saturation can't change any of the sampled lanes. The first
// sample is in [0, 2^30), and |step| * last must be below 2^30. Folding
// negatives with ~ gives |step|-1, so a b-bit result bounds |step| by
// 2^b inclusively. This avoids four 64-bit endpoint products on RV32.
// Unusual spans outside this conservative bound stay on the scalar path.
inline unsigned spanLimit(std::int32_t dr, std::int32_t dg, std::int32_t db, std::int32_t dz)
{
	const auto magnitude = [](std::int32_t v) { return static_cast<unsigned>(v ^ (v >> 31)); };
	const unsigned bits = std::bit_width(magnitude(dr) | magnitude(dg) | magnitude(db) | magnitude(dz));
	return bits > 30 ? 0 : (1u << (30 - bits));
}

inline bool fits(const Span &s, unsigned last)
{
	return static_cast<std::uint32_t>(s.r | s.g | s.b | s.z) < (1u << 30) &&
	       last < spanLimit(s.dr, s.dg, s.db, s.dz);
}

#if GEA_THREE_PIE
// Only CPU1 has PIE on the S31. ESP-IDF migrates a task permanently on
// its first PIE instruction, even when it was explicitly pinned to CPU0.
// In particular, keep the frame builder on CPU0 during split draws.
inline bool available() { return esp_cpu_get_core_id() == 1; }

// Both ends are aligned. Restrict addresses to registers encodable in PIE
// instructions. Keep each hardware loop in a leaf, with aligned, full-size
// instructions at both ends, as required for safe interrupt resumption.
// Blocks must be positive. The end label names the last instruction.
static IRAM_ATTR __attribute__((noinline)) void copyBlocks(void *dst, const void *src, std::size_t blocks)
{
	register void *d asm("a0") = dst;
	register const void *s asm("a1") = src;
	asm volatile(
	    ".balign 4\n"
	    ".option push\n"
	    ".option norvc\n"
	    "esp.lp.setup 0, %2, 1f\n"
	    "esp.vld.128.ip q0, %1, 16\n"
	    "esp.vld.128.ip q1, %1, 16\n"
	    "esp.vld.128.ip q2, %1, 16\n"
	    "esp.vld.128.ip q3, %1, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q1, %0, 16\n"
	    "esp.vst.128.ip q2, %0, 16\n"
	    "1: esp.vst.128.ip q3, %0, 16\n"
	    ".option pop\n"
	    : "+&r"(d), "+&r"(s) : "r"(blocks) : "memory");
}

static IRAM_ATTR __attribute__((noinline)) void clearBlocks(void *dst, std::size_t blocks)
{
	register void *d asm("a0") = dst;
	asm volatile(
	    ".balign 4\n"
	    ".option push\n"
	    ".option norvc\n"
	    "esp.zero.q q0\n"
	    "esp.lp.setup 0, %1, 1f\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "1: esp.vst.128.ip q0, %0, 16\n"
	    ".option pop\n"
	    : "+&r"(d) : "r"(blocks) : "memory");
}

// The scaler writes native RGB565. Exchange the two bytes of each pixel
// while moving its result into the panel's streaming DMA slot.
static IRAM_ATTR __attribute__((noinline)) void swapBlocks(void *dst, const void *src, std::size_t blocks)
{
	register void *d asm("a0") = dst;
	register const void *s asm("a1") = src;
	asm volatile(
	    ".balign 4\n"
	    ".option push\n"
	    ".option norvc\n"
	    "esp.lp.setup 0, %2, 1f\n"
	    "esp.vld.128.ip q0, %1, 16\n"
	    "esp.vld.128.ip q1, %1, 16\n"
	    "esp.vld.128.ip q2, %1, 16\n"
	    "esp.vld.128.ip q3, %1, 16\n"
	    "esp.vunzip.8 q0, q1\n"
	    "esp.vunzip.8 q2, q3\n"
	    "esp.vzip.8 q1, q0\n"
	    "esp.vzip.8 q3, q2\n"
	    "esp.vst.128.ip q1, %0, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q3, %0, 16\n"
	    "1: esp.vst.128.ip q2, %0, 16\n"
	    ".option pop\n"
	    : "+&r"(d), "+&r"(s) : "r"(blocks) : "memory");
}

static IRAM_ATTR __attribute__((noinline)) void fillBlocks(void *dst, unsigned blocks, std::uint16_t color)
{
	const std::uint32_t pair = color * 0x10001u;
	register void *d asm("a0") = dst;
	register const void *p asm("a1") = &pair;
	asm volatile(
	    ".balign 4\n.option push\n.option norvc\n"
	    "esp.vldbc.32.ip q0, %1, 0\n"
	    "esp.lp.setup 0, %2, 1f\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "1: esp.vst.128.ip q0, %0, 16\n"
	    ".option pop\n"
	    : "+&r"(d), "+&r"(p) : "r"(blocks) : "memory");
}

// Consume a full RGB565 cache line and initialize its 32 depth values.
// Interleave independent SRAM stores with the background loads.
static IRAM_ATTR __attribute__((noinline)) void restoreBlocks(void *dst, const void *src, std::uint32_t *depth, unsigned blocks)
{
	register void *d asm("a0") = dst;
	register const void *s asm("a1") = src;
	register void *z asm("a2") = depth;
	asm volatile(
	    ".balign 4\n.option push\n.option norvc\n"
	    "esp.zero.q q4\n"
	    "esp.lp.setup 0, %3, 1f\n"
	    "esp.vld.128.ip q0, %1, 16\n"
	    "esp.vld.128.ip q1, %1, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vld.128.ip q2, %1, 16\n"
	    "esp.vld.128.ip q3, %1, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vst.128.ip q0, %0, 16\n"
	    "esp.vst.128.ip q1, %0, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "esp.vst.128.ip q2, %0, 16\n"
	    "esp.vst.128.ip q3, %0, 16\n"
	    "esp.vst.128.ip q4, %2, 16\n"
	    "1: esp.vst.128.ip q4, %2, 16\n"
	    ".option pop\n"
	    : "+&r"(d), "+&r"(s), "+&r"(z) : "r"(blocks) : "memory");
}

// Two four-lane unsigned depth tests produce a single RGB565 write mask.
// The step is signed. Check both endpoints before using saturating adds.
static IRAM_ATTR __attribute__((noinline)) bool flat8(std::uint16_t *dst, std::uint32_t *depth, unsigned groups,
                                                     std::uint32_t first, std::int32_t step, std::uint16_t color)
{
	const auto last = std::int64_t(first) + std::int64_t(step) * (groups * 8 - 1);
	if (first > INT32_MAX || last < 0 || last > INT32_MAX || step < INT32_MIN / 8 || step > INT32_MAX / 8) return false;
	alignas(16) std::uint32_t data[10];
	for (unsigned i = 0; i < 8; ++i) data[i] = first + i * step;
	data[8] = 8u * step;
	data[9] = color * 0x10001u;
	register void *d asm("a0") = dst;
	register void *z asm("a1") = depth;
	register void *p asm("a2") = data;
	asm volatile(
	    ".balign 4\n.option push\n.option norvc\n"
	    "esp.vld.128.ip q0, %2, 16\n"
	    "esp.vld.128.ip q1, %2, 16\n"
	    "esp.vldbc.32.ip q2, %2, 4\n"
	    "esp.vldbc.32.ip q3, %2, 0\n"
	    "mv %2, %1\n"
	    "esp.lp.setup 0, %3, 1f\n"
	    "esp.vld.128.ip q4, %2, 16\n"
	    "esp.vld.128.ip q5, %2, 16\n"
	    "esp.vld.128.ip q6, %0, 0\n"
	    "esp.vmax.u32 q4, q4, q0\n"
	    "esp.vmax.u32 q5, q5, q1\n"
	    "esp.vst.128.ip q4, %1, 16\n"
	    "esp.vst.128.ip q5, %1, 16\n"
	    "esp.vcmp.eq.u32 q4, q4, q0\n"
	    "esp.vcmp.eq.u32 q5, q5, q1\n"
	    "esp.xorq q7, q6, q3\n"
	    "esp.vunzip.16 q4, q5\n"
	    "esp.vadd.s32 q0, q0, q2\n"
	    "esp.andq q7, q7, q4\n"
	    "esp.vadd.s32 q1, q1, q2\n"
	    "esp.xorq q7, q7, q6\n"
	    "1: esp.vst.128.ip q7, %0, 16\n"
	    ".option pop\n"
	    : "+&r"(d), "+&r"(z), "+&r"(p) : "r"(groups) : "memory");
	return true;
}

// q0, q2 and q3 contain four biased channel samples each. Both the
// contiguous and scatter paths use the same saturation and byte order.
#if GEA_EMBEDDED_PIXEL_PANEL_ENDIAN
#define GEA_THREE_PACK_ORDER "esp.vunzip.8 q0, q4\n" "esp.vzip.8 q4, q0\n"
#else
#define GEA_THREE_PACK_ORDER "esp.orq q4, q0, q0\n"
#endif
#define GEA_THREE_PACK_LANES \
	    "esp.vsat.s32 q0, q0, a3, a5\n" \
	    "esp.vsat.s32 q2, q2, a3, a5\n" \
	    "esp.vsat.s32 q3, q3, a3, a5\n" \
	    "esp.movx.w.sar t3\n" \
	    "esp.vsr.u32 q0, q0\n" \
	    "esp.vldbc.32.ip q4, %[masks], 4\n" \
	    "esp.movx.w.sar t4\n" \
	    "esp.vsr.u32 q2, q2\n" \
	    "esp.vldbc.32.ip q7, %[masks], -4\n" \
	    "esp.movx.w.sar t5\n" \
	    "esp.vsr.u32 q3, q3\n" \
	    "esp.andq q0, q0, q4\n" \
	    "esp.andq q2, q2, q7\n" \
	    "esp.orq q0, q0, q3\n" \
	    "esp.orq q0, q0, q2\n" \
	    "esp.vunzip.16 q0, q4\n" \
	    GEA_THREE_PACK_ORDER

// Transpose four adjacent samples into one vector per attribute, so
// comparisons and packing work across pixels. Inline to keep the floating
// point planes and both edges live in registers across the hardware loop.
static inline __attribute__((always_inline)) void gouraud4(std::uint16_t *dst, std::uint32_t *depth, const Span &span, unsigned groups)
{
	alignas(16) static const DRAM_ATTR std::uint32_t masks[] = {0xf800u, 0x07e0u};
	register std::uint16_t *d asm("a0") = dst;
	register std::uint32_t *z asm("a1") = depth;
	register const Span *p asm("a2") = &span;
	register const std::uint32_t *m asm("a4") = masks;
	asm volatile(
	    "esp.movx.r.sar t6\n"
	    "li t3, 8\n"
	    "li t4, 13\n"
	    "li t5, 19\n"
	    "esp.vld.128.ip q0, %2, 16\n"
	    "esp.vld.128.ip q1, %2, 0\n"
	    "mv %2, %1\n"  // input and output depth cursors each advance by 16
	    "li a3, 0\n"
	    "li a5, 0xffffff\n"
	    ".balign 4\n"
	    ".option push\n"
	    ".option norvc\n"
	    "esp.lp.setup 0, %4, 1f\n"
	    "esp.vadd.s32.ld.incp q6, %2, q2, q0, q1\n"
	    "esp.vadd.s32 q3, q2, q1\n"
	    "esp.vadd.s32 q4, q3, q1\n"
	    "esp.vadd.s32 q5, q4, q1\n"  // carry to next group
	    "esp.vzip.32 q0, q3\n"
	    "esp.vzip.32 q2, q4\n"
	    "esp.vzip.32 q0, q2\n"        // q0 red, q2 green
	    "esp.vzip.32 q3, q4\n"        // q3 blue, q4 incoming depth
	    "esp.vmax.u32 q7, q4, q6\n"
	    "esp.vcmp.eq.u32 q6, q7, q4\n" // incoming >= stored, including ties
	    "esp.vst.128.ip q7, %1, 16\n"
	    "esp.vunzip.16 q6, q7\n"       // low 64 bits = four 16-bit masks
	    GEA_THREE_PACK_LANES
	    "esp.vld.l.64.ip q7, %0, 0\n"
	    "esp.xorq q4, q4, q7\n"
	    "esp.andq q4, q4, q6\n"
	    "esp.xorq q4, q4, q7\n"
	    "esp.orq q0, q5, q5\n"
	    "1: esp.vst.l.64.ip q4, %0, 8\n"
	    ".option pop\n"
	    "esp.movx.w.sar t6\n"
	    : "+&r"(d), "+&r"(z), "+&r"(p), [masks] "+&r"(m)
	    : "r"(groups)
	    : "a3", "a5", "t3", "t4", "t5", "t6", "memory");
}

// Collect fragments from different rows in channel order. The caller
// resolves depth before enqueueing. Scatter in submission order, even
// when several winners in a packet refer to the same pixel.
struct alignas(16) Fragments {
	// Discard the fractional bits only after interpolation and rounding.
	// Signed high halves retain both negative and overbright samples.
	std::uint32_t r[8]{}, g[8]{}, b[8]{};
	std::uint16_t *dst[8];
	unsigned used;

	IRAM_ATTR __attribute__((noinline)) void scatter()
	{
		alignas(16) std::uint16_t colors[8];
		alignas(16) static const DRAM_ATTR std::uint32_t masks[] = {0xf800f800u, 0x07e007e0u, 0x001f001fu};
		register const void *p asm("a0") = r;
		register void *out asm("a1") = colors;
		register const std::uint32_t *m asm("a4") = masks;
		asm volatile(
		    "esp.movx.r.sar t6\n"
		    "esp.vld.128.ip q1, %0, 16\n"
		    "esp.vld.128.ip q0, %0, 16\n"
		    "esp.vld.128.ip q4, %0, 16\n"
		    "esp.vld.128.ip q2, %0, 16\n"
		    "esp.vld.128.ip q5, %0, 16\n"
		    "esp.vld.128.ip q3, %0, 0\n"
		    "esp.vunzip.16 q1, q0\n"
		    "esp.vunzip.16 q4, q2\n"
		    "esp.vunzip.16 q5, q3\n"
		    "li a3, 0\n"
		    "li a5, 255\n"
		    "li t3, 8\n"
		    "li t4, 3\n"
		    "esp.vsat.s16 q0, q0, a3, a5\n"
		    "esp.vsat.s16 q2, q2, a3, a5\n"
		    "esp.vsat.s16 q3, q3, a3, a5\n"
		    // Shifts operate on pairs. Mask both halves after each shift.
		    "esp.movx.w.sar t3\n"
		    "esp.vsl.32 q0, q0\n"
		    "esp.vldbc.32.ip q4, %[masks], 4\n"
		    "esp.movx.w.sar t4\n"
		    "esp.vsl.32 q2, q2\n"
		    "esp.vsr.u32 q3, q3\n"
		    "esp.vldbc.32.ip q5, %[masks], 4\n"
		    "esp.vldbc.32.ip q6, %[masks], 0\n"
		    "esp.andq q0, q0, q4\n"
		    "esp.andq q2, q2, q5\n"
		    "esp.andq q3, q3, q6\n"
		    "esp.orq q0, q0, q2\n"
		    "esp.orq q0, q0, q3\n"
		    GEA_THREE_PACK_ORDER
		    "esp.vst.128.ip q4, %1, 0\n"
		    "esp.movx.w.sar t6\n"
		    : "+&r"(p), "+&r"(out), [masks] "+&r"(m)
		    : : "a3", "a5", "t3", "t4", "t6", "memory");
		if (used == 8) {
			for (unsigned i = 0; i < 8; ++i) *dst[i] = colors[i];
		} else {
			for (unsigned i = 0; i < used; ++i) *dst[i] = colors[i];
		}
		used = 0;
	}

	inline __attribute__((always_inline)) void append(std::uint16_t *target, unsigned red, unsigned green, unsigned blue)
	{
		const auto lane = used;
		r[lane] = red;
		g[lane] = green;
		b[lane] = blue;
		dst[lane] = target;
		used = lane + 1;
		if (used == 8) scatter();
	}

	// Unused lanes are initialized once and never reach the display.
	inline void finish()
	{
		if (used) scatter();
	}
};
#undef GEA_THREE_PACK_ORDER
#undef GEA_THREE_PACK_LANES

#endif

// Clipping, DMA buffer offsets and non-panel-width rows can all break
// alignment. Never issue an unaligned PIE access or read across a row.
inline void copy(void *dst, const void *src, std::size_t bytes)
{
#if GEA_THREE_PIE
	if (bytes >= 64 && available() && ((reinterpret_cast<std::uintptr_t>(dst) | reinterpret_cast<std::uintptr_t>(src)) & 15u) == 0) {
		copyBlocks(dst, src, bytes >> 6);
		const auto n = bytes & ~std::size_t(63);
		if (bytes == n) return;
		dst = static_cast<std::uint8_t *>(dst) + n;
		src = static_cast<const std::uint8_t *>(src) + n;
		bytes -= n;
	}
#endif
	std::memcpy(dst, src, bytes);
}

inline void swapPixels(std::uint16_t *dst, const std::uint16_t *src, std::size_t count)
{
#if GEA_THREE_PIE
	if (count >= 32 && available() && ((reinterpret_cast<std::uintptr_t>(dst) ^ reinterpret_cast<std::uintptr_t>(src)) & 15u) == 0) {
		while ((reinterpret_cast<std::uintptr_t>(dst) & 15u) != 0) {
			*dst++ = __builtin_bswap16(*src++);
			--count;
		}
		if (count >= 32) swapBlocks(dst, src, count >> 5);
		const auto n = count & ~std::size_t(31);
		dst += n;
		src += n;
		count -= n;
	}
#endif
	for (std::size_t i = 0; i < count; ++i) dst[i] = __builtin_bswap16(src[i]);
}

inline void clear(void *dst, std::size_t bytes)
{
#if GEA_THREE_PIE
	if (bytes >= 64 && available() && (reinterpret_cast<std::uintptr_t>(dst) & 15u) == 0) {
		clearBlocks(dst, bytes >> 6);
		const auto n = bytes & ~std::size_t(63);
		if (bytes == n) return;
		dst = static_cast<std::uint8_t *>(dst) + n;
		bytes -= n;
	}
#endif
	std::memset(dst, 0, bytes);
}

}  // namespace gea::three::pie
