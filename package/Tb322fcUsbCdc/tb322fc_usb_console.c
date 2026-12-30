/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* TB522FU PC candidate. USB 2.0 CDC-NCM only. Panic reporting remains local.
 * One CPU polls the gadget from the worker. No console byte or command
 * travels on network endpoints. The BSD side starts after the GUI is up. */
#include <stdbool.h>
extern void tb522fu_ncm_service(bool);
extern void tb522fu_ncm_link(bool);
extern void tb522fu_ncm_report(unsigned);
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <kern/clock.h>
#include <mach/mach_types.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/debug.h>
#include <kern/misc_protos.h>
#include <kern/cpu_number.h>
#include <kern/processor.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include "Dwc3.h"
#include "Dwc3Regs.h"

/* soc/sm8750/include/EldenUsbResources.h (elden-upstream-board). */
#define ELDEN_USB_GCC_PHYS       0x139000ULL
#define ELDEN_USB_GDSCR          0x04U
#define ELDEN_USB_MASTER_CLK     0x18U
#define ELDEN_USB_CFG_CLK        0x8cU
#define ELDEN_USB_AGGRE_CLK      0x90U
#define ELDEN_USB_DWC_PHYS       0x0a600000ULL
#define ELDEN_USB_DWC_BYTES      0xe000U
#define ELDEN_USB_SMMU_PHYS      0x15000000ULL
#define ELDEN_USB_SMMU_BYTES     0x100000U
#define ELDEN_USB_SID            0x40U
#define ELDEN_USB_QSCRATCH_PHYS  0x0a6f8800ULL

#define ELDEN_RING_BYTES (256u * 1024u)
#define ELDEN_PSCI_RESET2 0xc4000012ULL
#define ELDEN_PSCI_RESET 0x84000009ULL
#define ELDEN_RESET_BOOTLOADER 0x80010001ULL
#define ELDEN_VDOG_STATUS 0x86000006ULL
#define ELDEN_VDOG_PET 0x86000007ULL

void tb322fc_usb_putc(char c);
void tb322fc_usb_early_init(void);
void tb322fc_usb_thread_start(void);
void tb322fc_usb_panic(void);
void tb322fc_early_fb_release(void);

extern unsigned char iso_font[];

static uint8_t ring[ELDEN_RING_BYTES];
static uint64_t ring_end, ring_lost;
static volatile uint32_t ring_lock, dev_lock, panic_once, reset_once;
static volatile uint32_t capture, active, thread_running, in_reset;
static uint32_t panic_armed, panic_selector, keepalive, panic_wait = 12;
static uint64_t freq, deadline, next_pet;
static uintptr_t gcc, regs, smmu, qs, mj_tcsr;
static uint64_t dma_phys;
static uint64_t ctx[DWC3_CONTEXT_BYTES / 8];
static uint8_t dma_buf[DWC3_DMA_BYTES] __attribute__((aligned(4096)));
static uint32_t trace_ev, trace_a, trace_b;
static const char *hw_err;
static volatile uint32_t y9_late_init;

/* Immutable after early init except for live data sampled under dev_lock. */
static struct {
	uint32_t assist, before, after, step, blocked, started_io;
	uint32_t g0, c0, g, c, guard;
	int rc;
} mj_usb;

/* Zero-allocation early GOP framebuffer console (works even before vm_initialized). */
static uintptr_t fb_base;
static uint32_t fb_w, fb_h, fb_stride, fb_cols, fb_rows, fb_col, fb_row;
static uint32_t fb_fg = 0x00F0F4F8U, fb_bg = 0x00101418U;
static volatile uint32_t fb_lock, fb_active;

static void pet_due(void);
static struct dwc3 *dev(void) { return (struct dwc3 *)(void *)ctx; }
static uint64_t ticks(void) { uint64_t v; __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r"(v)); return v; }
static uint32_t rd(uintptr_t b, uint32_t o) { uint32_t v = *(volatile uint32_t *)(b + o); __asm__ volatile ("dmb oshld" ::: "memory"); return v; }
static void wr(uintptr_t b, uint32_t o, uint32_t v) { __asm__ volatile ("str %w0, [%1]\n\tdsb sy" :: "r"(v), "r"(b + o) : "memory"); }
static int trylock(volatile uint32_t *l) { uint32_t z = 0; return __atomic_compare_exchange_n(l, &z, 1, 0, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED); }
static void unlock(volatile uint32_t *l) { __atomic_store_n(l, 0, __ATOMIC_RELEASE); }

static void
fb_fill_rows(uint32_t y0, uint32_t y1, uint32_t color)
{
	if (!fb_base || y0 >= fb_h) {
		return;
	}
	if (y1 > fb_h) {
		y1 = fb_h;
	}
	for (uint32_t y = y0; y < y1; y++) {
		volatile uint32_t *row = (volatile uint32_t *)(fb_base + (uintptr_t)y * fb_stride);
		for (uint32_t x = 0; x < fb_w; x++) {
			row[x] = color;
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
fb_init(void)
{
	uint32_t on_gop = 0, on_vc = 0;
	(void)PE_parse_boot_argn("tb322fc-gop-console", &on_gop, sizeof(on_gop));
	(void)PE_parse_boot_argn("vc-text", &on_vc, sizeof(on_vc));
	if (!on_gop && !on_vc) {
		return;
	}
	uint64_t phys = ((uint64_t)PE_state.video.v_baseAddr) & ~3ULL;
	uint32_t w = (uint32_t)PE_state.video.v_width;
	uint32_t h = (uint32_t)PE_state.video.v_height;
	uint32_t stride = (uint32_t)PE_state.video.v_rowBytes;
	if (!phys || w < 320 || h < 200 || stride < w * 4u) {
		return;
	}
	if (h > 1536u) {
		h = 1536u;
	}
	uintptr_t mapped = ml_io_map(phys, (vm_size_t)h * (vm_size_t)stride);
	if (!mapped) {
		return;
	}
	fb_base = mapped;
	fb_w = w;
	fb_h = h;
	fb_stride = stride;
	fb_cols = (w - 32u) / 16u;
	fb_rows = (h - 32u) / 32u;
	fb_col = 0;
	fb_row = 0;
	fb_fill_rows(0, fb_h, fb_bg);
	fb_active = 1;
}

static void
fb_draw_glyph(uint32_t col, uint32_t row, uint8_t ch)
{
	uint32_t x0 = 16u + col * 16u;
	uint32_t y0 = 16u + row * 32u;
	const uint8_t *glyph = &iso_font[(uint32_t)ch * 16u];
	for (uint32_t gy = 0; gy < 16u; gy++) {
		uint8_t bits = glyph[gy];
		volatile uint32_t *r0 = (volatile uint32_t *)(fb_base + (uintptr_t)(y0 + gy * 2u) * fb_stride);
		volatile uint32_t *r1 = (volatile uint32_t *)(fb_base + (uintptr_t)(y0 + gy * 2u + 1u) * fb_stride);
		for (uint32_t gx = 0; gx < 8u; gx++) {
			uint32_t px = (bits & (1u << gx)) ? fb_fg : fb_bg;
			uint32_t xx = x0 + gx * 2u;
			r0[xx] = px;
			r0[xx + 1u] = px;
			r1[xx] = px;
			r1[xx + 1u] = px;
		}
	}
}

static void
fb_putc_locked(char c)
{
	if (!fb_active || !fb_base) {
		return;
	}
	if (c == '\r') {
		fb_col = 0;
		return;
	}
	if (c == '\n') {
		fb_col = 0;
		fb_row++;
		if (fb_row >= fb_rows) {
			fb_row = 0;
		}
		fb_fill_rows(16u + fb_row * 32u, 16u + (fb_row + 1u) * 32u, fb_bg);
		return;
	}
	if (c == '\t') {
		fb_col = (fb_col + 4u) & ~3u;
		if (fb_col >= fb_cols) {
			fb_putc_locked('\n');
		}
		return;
	}
	uint8_t u = (uint8_t)c;
	if (u < 32u || u > 126u) {
		u = (uint8_t)'.';
	}
	fb_draw_glyph(fb_col, fb_row, u);
	fb_col++;
	if (fb_col >= fb_cols) {
		fb_putc_locked('\n');
	}
}

static void
fb_putc(char c)
{
	if (!fb_active || !fb_base || !trylock(&fb_lock)) {
		return;
	}
	fb_putc_locked(c);
	unlock(&fb_lock);
}

static void
fb_puts_panic(const char *s)
{
	if (!fb_base || !s) {
		return;
	}
	fb_active = 1;
	while (*s) {
		fb_putc_locked(*s++);
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

void
tb322fc_early_fb_release(void)
{
	__atomic_store_n(&fb_active, 0, __ATOMIC_RELEASE);
}

static void
spin_us(uint64_t us)
{
	uint64_t start = ticks(), want = us * freq / 1000000u;
	while (ticks() - start < want) {
		__asm__ volatile ("yield");
	}
}

static uint64_t
smc4(uint64_t x0v, uint64_t x1v, uint64_t x2v, uint64_t *out1)
{
	register uint64_t x0 __asm__("x0") = x0v;
	register uint64_t x1 __asm__("x1") = x1v;
	register uint64_t x2 __asm__("x2") = x2v;
	register uint64_t x3 __asm__("x3") = 0;
	__asm__ volatile ("dsb sy\n\tsmc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) ::
	    "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13",
	    "x14", "x15", "x16", "x17", "cc", "memory");
	if (out1) {
		*out1 = x1;
	}
	return x0;
}

/* Ring: every console byte since tb322fc_usb_early_init; never spins. */
static void
ring_put(uint8_t b)
{
	if (!trylock(&ring_lock)) {
		__atomic_fetch_add(&ring_lost, 1, __ATOMIC_RELAXED);
		return;
	}
	ring[ring_end % ELDEN_RING_BYTES] = b;
	ring_end++;
	unlock(&ring_lock);
}

static void
ring_puts(const char *s)
{
	while (*s) {
		ring_put((uint8_t)*s++);
	}
}

/* Firmware may withdraw the device handoff. Never attempt a reset to reclaim it. */
static unsigned ar8_live_pin;
static int mj_permit(void);
static int mj_idle(void);
static int am_stream(unsigned pin);
static int ao_recheck(void);

/* DWC3 platform. */
static uint32_t
io_rd(void *c, uint32_t o)
{
	(void)c;
	return o < ELDEN_USB_DWC_BYTES && !(o & 3) && mj_permit() ? rd(regs, o) : 0;
}
static void
io_wr(void *c, uint32_t o, uint32_t v)
{
	(void)c;
	if (o < ELDEN_USB_DWC_BYTES && !(o & 3) && mj_permit()) {
		if (mj_usb.assist && !mj_usb.started_io) {
			if (!mj_idle()) {
				return;
			}
			mj_usb.started_io = 1;
		}
		/* A long reset can outlive the original DMA view. Revalidate
		 * during initial setup, outside the steady-state packet path. */
		if ((y9_late_init || (ar8_live_pin && !active)) && (!am_stream(0) || !mj_permit())) {
			mj_usb.blocked = 1;
			mj_usb.guard = 13;
			return;
		}
		/* First post-CSFTRST setup write. The event buffers and endpoint
		 * commands must still be unowned, across all interrupters. */
		if (o == DWC3_DEVTEN && !v && ((y9_late_init && !ao_recheck()) ||
		    (ar8_live_pin && !active && !mj_idle()))) {
			mj_usb.blocked = 1;
			mj_usb.guard = 14;
			return;
		}
		wr(regs, o, v);
	}
}
static void io_delay(void *c, uint32_t us) { (void)c; spin_us(us); }
static void io_barrier(void *c) { (void)c; __asm__ volatile ("dsb sy" ::: "memory"); }
static void
io_sync(void *c, void *cpu, size_t bytes, enum dwc3_sync_direction d)
{
	uintptr_t p = (uintptr_t)cpu, base = (uintptr_t)dma_buf, end;
	(void)c;
	if (p < base || p > base + DWC3_DMA_BYTES || bytes > base + DWC3_DMA_BYTES - p) {
		return;
	}
	end = (p + bytes + 63) & ~(uintptr_t)63;
	for (p &= ~(uintptr_t)63; p < end; p += 64) {
		if (d == DWC3_TO_DEVICE) {
			__asm__ volatile ("dc cvac, %0" :: "r"(p) : "memory");
		} else {
			__asm__ volatile ("dc civac, %0" :: "r"(p) : "memory");
		}
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}
static void
io_trace(void *c, enum dwc3_trace e, uint32_t a, uint32_t b)
{
	(void)c;
	trace_ev = (uint32_t)e; trace_a = a; trace_b = b;
}

/* The planner and both read-only checks use the same architectural window. */
struct ap_geometry {
	uint32_t groups, banks, stage2, pages, cr0, id0, id1, id2;
};

static const char *
ap_geometry_read(uint64_t dma, uint64_t bytes, struct ap_geometry *g)
{
	static const uint32_t widths[] = { 32, 36, 40, 42, 44, 48 };
	uint32_t cr0 = rd(smmu, 0), id0 = rd(smmu, 0x20), id1 = rd(smmu, 0x24), id2 = rd(smmu, 0x28);
	uint32_t streams = id0 & 255, banks = id1 & 255, stage2 = (id1 >> 16) & 255;
	uint32_t pages = 1u << (((id1 >> 28) & 7) + 1), ias = id2 & 15, oas = (id2 >> 4) & 15;
	uint32_t ubs = (id2 >> 8) & 15;
	if ((cr0 & 9) || id0 == UINT32_MAX || (id0 & 0x48000000u) != 0x48000000u || !(id2 & 0x1000) || (id1 & 0x80000000u) ||
	    !streams || !banks || banks > pages || stage2 > banks || pages * 8192u > ELDEN_USB_SMMU_BYTES) {
		mj_usb.guard = 1;
		return "smmu-id";
	}
	if (!bytes || dma + bytes < dma || ias > 5 || oas > 5 || ubs > 5 || dma + bytes > (1ULL << widths[ubs]) ||
	    dma + bytes > (1ULL << widths[ias]) || dma + bytes > (1ULL << widths[oas])) {
		mj_usb.guard = 2;
		return "smmu-width";
	}
	*g = (struct ap_geometry){streams > 128 ? 128 : streams, banks, stage2, pages, cr0, id0, id1, id2};
	return NULL;
}

static int
ap_covers(uint32_t v)
{
	/* A malformed reserved bit must never turn an overlap into a free SID. */
	return (v & 0x80000000u) && !((v ^ ELDEN_USB_SID) & 0x7fffu & ~(v >> 16));
}

/* The four extension slots on this particular APPS SMMU were already
 * inspected by the board firmware. Never allocate from them. */
static int
ar13_board(const struct ap_geometry *g)
{
	return g->id0 == 0x4c017e84u && g->cr0 == 0x250406u &&
	    g->groups == 128u && g->banks == 83u && g->pages == 128u &&
	    g->stage2 == 0;
}

/* Read-only identity check, including every subsequent DMA handoff. */
static const char *
smmu_identity(uint64_t dma, uint64_t bytes)
{
	struct ap_geometry g;
	const char *err = ap_geometry_read(dma, bytes, &g);
	if (err) return err;
	uint32_t smr = 0, slot = 0, matches = 0, s2cr, type, bank;
	const unsigned limit = ar13_board(&g) ? 132u : g.groups;
	for (uint32_t i = 0; i < limit; i++) {
		uint32_t v = rd(smmu, 0x800 + 4 * i);
		if (v == UINT32_MAX || (v && !(v & 0x80000000u) && ap_covers(v | 0x80000000u))) {
			mj_usb.guard = 3;
			return "usb-ambiguous-stream";
		}
		if (ap_covers(v)) {
			matches++; slot = i; smr = v;
		}
	}
	if (matches != 1 || slot >= g.groups || (smr & 0xffff) != ELDEN_USB_SID || ((smr >> 16) & 0x7fff)) {
		mj_usb.guard = 3;
		return "smmu-stream";
	}
	s2cr = rd(smmu, 0xc00 + 4 * slot);
	type = (s2cr >> 16) & 3;
	if (type == 1) {
		return NULL;    /* bypass */
	}
	bank = s2cr & 255;
	if (type != 0 || bank >= g.banks || bank < g.stage2 ||
	    ((rd(smmu, 0x1000 + 4 * bank) >> 16) & 3) != 1 || !(rd(smmu, 0x1800 + 4 * bank) & 1) ||
	    (rd(smmu, (g.pages + bank) * 4096) & 1)) {
		mj_usb.guard = 4;
		return "smmu-bank";
	}
	/* A shared translation target cannot be attributed to USB alone. */
	for (unsigned i = 0; i < limit; ++i) {
		if (i == slot) continue;
		uint32_t c = rd(smmu, 0xc00 + 4*i);
		if (c == UINT32_MAX || (c & 0x300ffu) == bank) {
			mj_usb.guard = 4;
			return "usb-shared-context";
		}
	}
	return NULL;
}

/* TB522FU SM8750. ssusb@a600000 describes the second register as
 * tcsr_dyn_en_dis. The matching Qualcomm driver requires its entire word
 * to be 0x0f. It is a read-only condition, never a setting for this driver.
 * The early path only checks inherited state. A worker owns the one
 * bounded cold attempt. Shared PLL configuration is not changed. */
#define MJ_TCSR     0x01fc6000ULL
#define MJ_UP       (1u << 16)
#define MJ_DOWN     (1u << 15)
#define MJ_HIGH     (1u << 31)
#define MJ_CFG_GDSC 0x08u
#define MJ_NCLK     5u
static const uint32_t mj_clk[MJ_NCLK] = {
	ELDEN_USB_CFG_CLK, ELDEN_USB_AGGRE_CLK, ELDEN_USB_MASTER_CLK, 0x28u, 0x2cu
};

static int
mj_ready(unsigned i, uint32_t v)
{
	return v != UINT32_MAX && (v & 1u) && (!(v & MJ_HIGH) || (i < 2 && (v & 2u)));
}

static int
mj_live(uint32_t g, uint32_t c)
{
	return g != UINT32_MAX && c != UINT32_MAX && (g & (MJ_HIGH | 7u)) == MJ_HIGH &&
	    (c & (MJ_UP | MJ_DOWN)) == MJ_UP;
}

static int
mj_domain(void)
{
	return mj_tcsr && rd(mj_tcsr, 0) == 0x0fu &&
	    !((rd(gcc, 0) | rd(gcc, 0x30) | rd(gcc, 0x48)) & 1u) &&
	    mj_live(rd(gcc, ELDEN_USB_GDSCR), rd(gcc, MJ_CFG_GDSC));
}

static int
mj_handoff(void)
{
	if (!mj_domain()) {
		return 0;
	}
	for (unsigned i = 0; i < MJ_NCLK; i++) {
		uint32_t cv = rd(gcc, mj_clk[i]);
		if (!mj_ready(i, cv) || (y9_late_init && (cv & MJ_HIGH))) {
			return 0;
		}
	}
	return 1;
}

/* Only the c1 worker can request the locked parent vote and dedicated USB2 clock. */
static uintptr_t am_pll, am_vote, am_ref;
static uint32_t am_master, am_mock, am_div, am_refword;
static unsigned am_bound;

static int
am_map_sources(void)
{
	if (!am_pll) am_pll = ml_io_map(0x00100000ULL, sizeof(uint32_t));
	if (!am_vote) am_vote = ml_io_map(0x00152020ULL, sizeof(uint32_t));
	if (!am_ref) am_ref = ml_io_map(0x0f206008ULL, sizeof(uint32_t));
	return am_pll && am_vote && am_ref;
}

/* No actual frequency is inferred from a CFG field. Accept two known
 * master settings already selected by the firmware, both GPLL0 main.
 * Reject the separate even output, any parked parent, or stale update.
 * ROOT_OFF may be set while all consumers are disabled. It must clear
 * before the first core access. Treat a missing external vote as a veto. */
static int
am_sources(unsigned running, unsigned pin)
{
	if (!am_pll || !am_vote || !am_ref || !gcc) return 86;
	uint32_t p = rd(am_pll, 0), v = rd(am_vote, 0), r = rd(am_ref, 0);
	if (p == UINT32_MAX || !(p & MJ_HIGH)) return 87;
	if (v == UINT32_MAX || !(v & 1u)) return 88;
	if (r == UINT32_MAX || !(r & 1u)) return 89;
	uint32_t a = rd(gcc, 0x34), b = rd(gcc, 0x4c), d = rd(gcc, 0x60);
	uint32_t cmd = rd(gcc, 0x30) | rd(gcc, 0x48);
	if ((cmd & 1u) || (running && (cmd & MJ_HIGH))) return 90;
	if (((a & 0x371fu) != 0x105u && (a & 0x371fu) != 0x108u) ||
	    (b & 0x371fu) != 1u || (d & 15u)) return 62;
	if (pin) {
		am_master = a; am_mock = b; am_div = d; am_refword = r;
	} else if (a != am_master || b != am_mock || d != am_div || r != am_refword) {
		return 91;
	}
	return 0;
}

/* A halted device with host FIFOs left over is not a safe takeover.
 * The CDC driver configures IN endpoints 0, 1 and 2. Validate the three
 * corresponding FIFOs and RX, not the seven required by Piano's gadget. */
static int
am_fifos(void)
{
	uint32_t ip = rd(regs, DWC3_GSNPSID) >> 16;
	if (ip != 0x5533u && ip != 0x3331u) return 0;
	uint32_t h1 = rd(regs, DWC3_GHWPARAMS1);
	uint32_t h6 = rd(regs, DWC3_GHWPARAMS6), h7 = rd(regs, DWC3_GHWPARAMS7);
	if (h1 == UINT32_MAX || h6 == UINT32_MAX || h7 == UINT32_MAX) return 0;
	uint32_t words = (h1 & (1u << 23)) ? (h6 >> 16) : (h7 & 0xffffu);
	uint32_t end = 0;
	for (unsigned n = 0; n != 3; ++n) {
		uint32_t tx = rd(regs, DWC3_GTXFIFOSIZ(n)), depth = tx & 0xffffu;
		if ((tx >> 16) != end || !depth || (ip == 0x3331u && (depth & 0x8000u))) return 0;
		end += depth;
		if (end > words) return 0;
	}
	uint32_t rx = rd(regs, DWC3_GRXFIFOSIZ(0));
	return rx != UINT32_MAX && (rx & 0xffffu);
}

/* Freeze the exact current SID and bank settings for the duration of
 * late takeover. All checks after initial planning are read only.
 * Never pin a slot outside the first 128. The identity check covers aliases. */
static int ar13_pinned(void);
static uint32_t am_sid[7];
static uint64_t am_dma;

static int
am_stream(unsigned pin)
{
	if (!smmu || !dma_phys || (!active && !ar13_pinned())) return 0;
	uint32_t groups = rd(smmu, 0x20) & 255u, id1 = rd(smmu, 0x24);
	if (groups > 128) groups = 128;
	if (!groups || smmu_identity(dma_phys, DWC3_DMA_BYTES)) return 0;
	uint32_t i = 0, smr = 0;
	for (; i < groups; ++i) {
		smr = rd(smmu, 0x800 + 4*i);
		if (smr == (MJ_HIGH | ELDEN_USB_SID)) break;
	}
	if (i == groups) return 0;
	uint32_t key[7] = {i, smr, rd(smmu, 0xc00 + 4*i), 0, 0, 0, id1};
	unsigned type = (key[2] >> 16) & 3u;
	if (type == 0) {
		unsigned bank = key[2] & 255u, pages = 1u << (((id1 >> 28) & 7u) + 1);
		if (bank >= (id1 & 255u) || bank >= pages || pages > 128 || (id1 & MJ_HIGH)) return 0;
		key[3] = rd(smmu, 0x1000 + 4*bank);
		key[4] = rd(smmu, 0x1800 + 4*bank);
		key[5] = rd(smmu, (pages + bank) * 4096u);
		if (((key[3] >> 16) & 3u) != 1u || key[4] == UINT32_MAX ||
		    !(key[4] & 1u) || (key[5] & 1u)) return 0;
	} else if (type != 1) return 0;
	if (pin) am_dma = dma_phys;
	if (am_dma != dma_phys) return 0;
	for (i = 0; i < 7; ++i) {
		if (pin) am_sid[i] = key[i];
		if (am_sid[i] != key[i]) return 0;
	}
	return 1;
}

static int
mj_permit(void)
{
	if (!mj_usb.assist) {
		return 1;
	}
	if (mj_usb.blocked || (y9_late_init && (panic_once || in_reset || reset_once || deadline))) {
		return 0;
	}
	/* Do not access core registers until power, clocks and TCSR are good.
	 * GCTL must still indicate DEVICE with CORESOFTRESET deasserted. */
	if (regs && mj_handoff() && (!am_bound || !am_sources(1, 0)) &&
	    (rd(regs, 0xc110) & 0x3800u) == 0x2000u &&
	    !(rd(regs, DWC3_GSTS) & 3u)) {
		return 1;
	}
	mj_usb.blocked = 1;
	mj_usb.guard = 10;
	active = 0;
	return 0;
}

/* Once before initialization and again just before the first write. The
 * existing DWC3 library can stop an inherited session. This trial must
 * decline such a session, not replace its queues or DMA mappings. */
static int
am_idle_sample(void)
{
	if (!mj_permit()) return 0;
	uint32_t h0 = rd(regs, DWC3_GHWPARAMS0);
	uint32_t h1 = rd(regs, DWC3_GHWPARAMS1);
	uint32_t params = rd(regs, DWC3_GHWPARAMS3);
	uint32_t mode = h0 & 3u, count = (h1 >> 15) & 63u;
	uint32_t total = (params >> 12) & 63u, in = (params >> 18) & 31u;
	if ((mode != 0 && mode != 2) || !count || count > 32 || total < 6 || total > 32 ||
	    in < 3 || in + 3 > total || !(params & 4u)) return 0;
	/* Global status before ANY device-only register. */
	if (!mj_permit() || (rd(regs, DWC3_GSTS) & 0x7b3u)) return 0;
	uint32_t ds = rd(regs, DWC3_DSTS);
	if (ds == UINT32_MAX || !(ds & DWC3_DSTS_DEVCTRLHLT) ||
	    (rd(regs, DWC3_DCTL) & 0xe0000000u) ||
	    rd(regs, DWC3_DALEPENA) || rd(regs, DWC3_DEVTEN)) return 0;
	if (am_bound || ar8_live_pin) {
		if (!(ds & DWC3_DSTS_COREIDLE) || !am_fifos() ||
		    (rd(regs, DWC3_DGCMD) & DWC3_DGCMD_CMDACT)) return 0;
		for (unsigned n = 0; n < total; ++n)
			if (rd(regs, DWC3_DEPCMD(n)) & DWC3_DEPCMD_CMDACT) return 0;
	}
	for (unsigned i = 0; i < count; i++) {
		if (rd(regs, DWC3_GEVNTADRLO(i)) || rd(regs, DWC3_GEVNTADRHI(i)) ||
		    (rd(regs, DWC3_GEVNTSIZ(i)) & 0xffffu) || rd(regs, DWC3_GEVNTCOUNT(i))) return 0;
	}
	return mj_permit();
}

static int
mj_idle(void)
{
	if (!am_idle_sample()) goto occupied;
	if (am_bound || ar8_live_pin) {
		spin_us(20);
		if (!am_stream(0) || !am_idle_sample()) goto occupied;
	}
	return 1;
occupied:
	mj_usb.blocked = 1;
	if (!mj_usb.guard) mj_usb.guard = 12;
	return 0;
}

static const char *
mj_check_clocks(void)
{
	mj_usb.step = 10;
	mj_usb.g0 = mj_usb.g = rd(gcc, ELDEN_USB_GDSCR);
	mj_usb.c0 = mj_usb.c = rd(gcc, MJ_CFG_GDSC);
	if (mj_usb.g == UINT32_MAX || mj_usb.c == UINT32_MAX || (rd(gcc, 0) & 1u)) {
		return "usb-reset-or-map";
	}
	mj_usb.step = 11;
	if ((mj_usb.g & 6u) || ((rd(gcc, 0x30) | rd(gcc, 0x48)) & 1u)) {
		return "usb-owner-or-rcg";
	}
	mj_usb.step = 12;
	if (!mj_live(mj_usb.g, mj_usb.c)) {
		return "usb-inherited-power";
	}
	for (unsigned i = 0; i < MJ_NCLK; i++) {
		if (!mj_ready(i, rd(gcc, mj_clk[i]))) {
			mj_usb.before |= 1u << i;
		}
	}
	mj_usb.after = mj_usb.before;
	for (unsigned i = 0; i < MJ_NCLK; i++) {
		mj_usb.step = 20 + i;
		for (unsigned n = 0; ; n++) {
			if (!mj_domain()) {
				return "usb-handoff-lost";
			}
			uint32_t v = rd(gcc, mj_clk[i]);
			if (mj_ready(i, v)) {
				mj_usb.after &= ~(1u << i);
				break;
			}
			mj_usb.after |= 1u << i;
			if (v == UINT32_MAX || !(v & 1u)) {
				return "usb-no-clock-vote";
			}
			if (n == 200) {
				return "usb-clock-timeout";
			}
			spin_us(5);
		}
	}
	mj_usb.step = 25;
	mj_usb.g = rd(gcc, ELDEN_USB_GDSCR);
	mj_usb.c = rd(gcc, MJ_CFG_GDSC);
	return mj_handoff() ? NULL : "usb-handoff-lost";
}

static const char *
mj_dma_map(void)
{
	dma_phys = ml_static_vtop((vm_offset_t)dma_buf);
	if (!dma_phys || (dma_phys & 4095u) || dma_phys > (1ULL << 36) - DWC3_DMA_BYTES) {
		mj_usb.guard = 5;
		return "dma-base";
	}
	for (unsigned i = 4095; i < DWC3_DMA_BYTES; i += 4096) {
		if (ml_static_vtop((vm_offset_t)dma_buf + i) != dma_phys + i) {
			mj_usb.guard = 6;
			return "dma-contiguity";
		}
	}
	if (!smmu) smmu = ml_io_map(ELDEN_USB_SMMU_PHYS, ELDEN_USB_SMMU_BYTES);
	if (!smmu) {
		mj_usb.guard = 7;
		return "smmu-map";
	}
	return NULL;
}

/* Cache the first usable post-firmware view. This is an observation, never
 * authority to write. If a firmware USB entry disappears we cannot safely
 * infer that the rest of its resources were surrendered. */
struct ar8_initial {
	struct ap_geometry g;
	uint32_t valid, pristine, covers, ufs, route, geometry_changed, staged;
	uint32_t free_class[8], referenced[4], released;
};
static struct ar8_initial ar8_boot;
static unsigned ar13_grant;

static int
ar8_pristine(uint32_t v, uint32_t c)
{
	return !v && (!c || c == 0x10000u || c == 0x20000u);
}

static int
ar8_ufs_cover(uint32_t v)
{
	return (v & MJ_HIGH) && !((v ^ 0x60u) & 0x7fffu & ~(v >> 16));
}

static int
ar8_same(const struct ap_geometry *g)
{
	return smmu && rd(smmu, 0) == g->cr0 && rd(smmu, 0x20) == g->id0 &&
	    rd(smmu, 0x24) == g->id1 && rd(smmu, 0x28) == g->id2;
}

/* The loader observed the same exact, invalid FAULT record before and
 * after preparing storage and again immediately before the final map.
 * Re-establish the USB and UFS ownership conditions at early init and on
 * the dedicated worker. Low bits of a FAULT entry do not grant a bank.
 * Other peripherals may start between samples. Reserve the union of their
 * translation banks without treating unrelated activity as an error. */
static int
ar13_released(const struct ap_geometry *g, uint32_t refs[4])
{
	if (!ar13_grant || !ar13_board(g) || !ar8_same(g) ||
	    (rd(smmu, 0x74) & 1u)) return 0;
	for (unsigned i = 0; i < 132u; ++i) {
		uint32_t v = rd(smmu, 0x800 + 4*i), c = rd(smmu, 0xc00 + 4*i);
		if (v == UINT32_MAX || c == UINT32_MAX || (c & 0x30000u) == 0x30000u ||
		    (i >= g->groups && (v & MJ_HIGH))) return 0;
		if (i == 3u) {
			if (v != ELDEN_USB_SID || c != 0x20003u) return 0;
		} else if (v && ap_covers(v | MJ_HIGH)) return 0;
		if (!i) {
			if (v != (MJ_HIGH | 0x60u) || c != 82u) return 0;
		} else if ((v && ar8_ufs_cover(v | MJ_HIGH)) || (c & 0x300ffu) == 82u) return 0;
		unsigned b = c & 255u;
		if (!(c & 0x30000u) && b < g->banks)
			refs[b / 32] |= 1u << (b % 32);
	}
	return ar8_same(g);
}

/* FSR[10:9] describes the selected format, not a fault. The TTBR/TCR
 * layout is meaningful in the old and new configurations, not in between
 * the VA64 and CBAR writes. Never clear faults or translation tables. */
static int
ar13_empty(unsigned cb, unsigned transitioning)
{
	if (rd(smmu, cb + 0x58u) & ~0x600u) return 0;
	if (!transitioning)
		for (unsigned j = 8; j <= 12; ++j)
			if (rd(smmu, cb + 4*j)) return 0;
	return 1;
}

static void
ar8_capture(void)
{
	if (y9_late_init || mj_usb.g0 != 0x0222f801u || mj_usb.c0 != 0x04088000u ||
	    mj_usb.step != 12 || mj_usb.started_io || in_reset || panic_once || reset_once || deadline) return;
	struct ar8_initial a = {0};
	if (mj_dma_map() || ap_geometry_read(dma_phys, DWC3_DMA_BYTES, &a.g)) return;
	for (unsigned i = 0; i < a.g.groups; ++i) {
		uint32_t v = rd(smmu, 0x800 + 4*i), c = rd(smmu, 0xc00 + 4*i);
		if (v == UINT32_MAX || c == UINT32_MAX) return;
		if (ar8_pristine(v, c)) {
			a.free_class[i / 16] |= (1u + (c >> 16)) << (2u * (i % 16));
			++a.pristine;
		}
		unsigned b = c & 255u;
		if (!(c & 0x30000u) && b < a.g.banks)
			a.referenced[b / 32] |= 1u << (b % 32);
		if (v && !(v & MJ_HIGH) && ap_covers(v | MJ_HIGH)) a.staged = 1u;
		if (ap_covers(v)) ++a.covers;
		if (ar8_ufs_cover(v)) {
			if (a.ufs || v != (MJ_HIGH | 0x60u)) return;
			a.ufs = i + 1u; a.route = c;
		}
	}
	if (!ar8_same(&a.g)) return;
	a.released = a.staged && !a.covers && a.ufs == 1u && a.route == 82u &&
	    ar13_released(&a.g, a.referenced);
	a.valid = 1;
	ar8_boot = a;
}


static const char *
mj_dma(void)
{
	const char *err = mj_dma_map();
	return err ? err : smmu_identity(dma_phys, DWC3_DMA_BYTES);
}

static const char *
hw_init(void)
{
	uint64_t ctr;
	uint32_t power, id, ctl, width;
	const char *err;
	mj_usb.step = 1;
	__asm__ volatile ("mrs %0, ctr_el0" : "=r"(ctr));
	if ((4u << ((ctr >> 16) & 15)) != 64) {
		return "cache-line";
	}
	if (!gcc) gcc = ml_io_map(ELDEN_USB_GCC_PHYS, 0x1000);
	if (!gcc) {
		return "gcc-map";
	}
	if (mj_usb.assist) {
		mj_usb.step = 3;
		if (!mj_tcsr) mj_tcsr = ml_io_map(MJ_TCSR, sizeof(uint32_t));
		if (!mj_tcsr || rd(mj_tcsr, 0) != 0x0fu) {
			mj_usb.guard = 9;
			return mj_tcsr ? "usb-disabled" : "usb-tcsr-map";
		}
		err = mj_check_clocks();
		if (err) {
			ar8_capture();
			return err;
		}
		mj_usb.step = 2;
		err = mj_dma();
		if (err) {
			return err;
		}
		if (!y9_late_init) {
			if (!am_stream(1)) {
				if (!mj_usb.guard) mj_usb.guard = 4;
				return "usb-initial-stream";
			}
			ar8_live_pin = 1;
		}
		if (!mj_handoff()) {
			mj_usb.guard = 10;
			return "usb-handoff-lost";
		}
	} else {
		power = rd(gcc, ELDEN_USB_GDSCR);
		if (!(power & MJ_HIGH) || (power & 1u) ||
		    ((rd(gcc, ELDEN_USB_MASTER_CLK) | rd(gcc, ELDEN_USB_CFG_CLK) | rd(gcc, ELDEN_USB_AGGRE_CLK)) & MJ_HIGH)) {
			return "inherited-power";
		}
	}
	mj_usb.step = 30;
	if (!regs) regs = ml_io_map(ELDEN_USB_DWC_PHYS, ELDEN_USB_DWC_BYTES);
	if (!qs) {
		qs = ml_io_map(ELDEN_USB_QSCRATCH_PHYS & ~0xfffULL, 0x1000);
		if (qs) qs += ELDEN_USB_QSCRATCH_PHYS & 0xfff;
	}
	if (!regs || !qs) {
		return "usb-map";
	}
	mj_usb.step = 31;
	if (mj_usb.assist && (!mj_handoff() ||
	    (am_bound && (am_sources(1, 0) || panic_once || reset_once || in_reset || deadline)))) {
		mj_usb.guard = 10;
		return "usb-lost-before-id";
	}
	id = rd(regs, 0xc120);
	if ((id >> 16) != 0x5533 && (id >> 16) != 0x3331) {
		return "dwc3-id";
	}
	mj_usb.step = 32;
	ctl = rd(regs, 0xc110);
	if ((ctl & 0x3800u) != 0x2000u ||
	    (mj_usb.assist && (rd(regs, DWC3_GSTS) & 3u))) {
		return "device-role";
	}
	mj_usb.step = 33;
	if (mj_usb.assist && !mj_permit()) return "usb-device-handoff";
	width = rd(regs, 0xc140) >> 24;
	/* Recheck the current stream after the transition. Keep the first
	 * failure, never return the result of a second read on error. */
	err = mj_usb.assist ? smmu_identity(dma_phys, DWC3_DMA_BYTES) : mj_dma();
	if (err) {
		return err;
	}
	if (width < 32 || width > 64 || (width < 64 && dma_phys + DWC3_DMA_BYTES > (1ULL << width))) {
		mj_usb.guard = 8;
		return "dma-width";
	}
	if ((am_bound || ar8_live_pin) && (!am_stream(0) || !mj_permit() || !am_fifos())) {
		mj_usb.guard = 13;
		return "usb-fifo-or-stream";
	}
	if (dwc3_context_bytes() > sizeof(ctx)) {
		return "context";
	}
	static const struct dwc3_platform io = { NULL, io_rd, io_wr, io_delay, io_sync, io_barrier, io_trace };
	static const struct dwc3_identity ident = { 0x1209, 0x0001, "Y900 Lab", "Y900 USB NCM", "Y900-NCM-AN" };
	mj_usb.step = 34;
	if (!mj_permit()) {
		return "usb-handoff-lost";
	}
	if (rd(qs, 0x10) == UINT32_MAX || rd(qs, 0x30) == UINT32_MAX) {
		mj_usb.guard = 11;
		return "usb-scratch-invalid";
	}
	mj_usb.step = 35;
	if (mj_usb.assist && !mj_idle()) {
		return mj_usb.guard == 12 ? "usb-not-idle" : "usb-handoff-lost";
	}
	mj_usb.step = 40;
	mj_usb.rc = dwc3_init(ctx, sizeof(ctx), &io, &ident, dma_buf, dma_phys, DWC3_DMA_BYTES);
	if (mj_usb.rc || !mj_permit()) {
		return mj_usb.blocked ? "usb-handoff-lost" : "dwc3-init";
	}
	/* Preserve the existing device-mode VBUS setup. Validate both words
	 * and the handoff again before using the snapshot. */
	if ((am_bound || ar8_live_pin) && (!am_stream(0) || !mj_permit() || !am_fifos())) {
		mj_usb.guard = 13;
		return "usb-post-init-layout";
	}
	uint32_t hs = rd(qs, 0x10), ss = rd(qs, 0x30);
	if (hs == UINT32_MAX || ss == UINT32_MAX) {
		mj_usb.guard = 11;
		return "usb-scratch-invalid";
	}
	if (!mj_permit()) {
		return "usb-handoff-lost";
	}
	if (rd(qs, 0x10) != hs) {
		mj_usb.guard = 11;
		return "usb-scratch-changed";
	}
	wr(qs, 0x10, hs | (1u << 20) | (1u << 28));
	if (!mj_permit()) {
		return "usb-handoff-lost";
	}
	if (rd(qs, 0x30) != ss) {
		mj_usb.guard = 11;
		return "usb-scratch-changed";
	}
	wr(qs, 0x30, ss | (1u << 24));
	if (!mj_permit() || rd(qs, 0x10) != (hs | (1u << 20) | (1u << 28)) ||
	    rd(qs, 0x30) != (ss | (1u << 24))) {
		mj_usb.guard = 11;
		return "usb-session-readback";
	}
	mj_usb.step = 41;
	if ((am_bound || ar8_live_pin) && (!am_stream(0) || !mj_permit() || !am_fifos() ||
	    !(rd(regs, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) ||
	    (rd(regs, DWC3_DCTL) & 0xe0000000u))) {
		mj_usb.guard = 14;
		return "usb-no-safe-start";
	}
	mj_usb.rc = dwc3_start(dev());
	if (mj_usb.rc || !mj_permit() ||
	    (rd(regs, DWC3_DCTL) & 0xe0000000u) != DWC3_DCTL_RUN_STOP) {
		return mj_usb.blocked ? "usb-handoff-lost" : "dwc3-start";
	}
	mj_usb.step = 50;
	return NULL;
}

/* TB522FU revAO. Cold wake restricted to a known collapsed state. */
extern unsigned int tb522fu_desktop_running(void);
extern volatile uint32_t native_legacy_swapstat[16];
static unsigned y9_attempted, y9_owned, y9_result, y9_before, y9_after;
static unsigned y9_desktop, y9_seen, y9_drops, y9_seq;

static int
y9_safe(void)
{
	return mj_usb.assist && !active && !mj_usb.blocked && !mj_usb.started_io &&
	    !in_reset && !reset_once && !panic_once && !deadline &&
	    gcc && mj_tcsr && rd(mj_tcsr, 0) == 15u &&
	    !((rd(gcc, 0) | rd(gcc, 0x30) | rd(gcc, 0x48)) & 1u);
}

static int
y9_parents(void)
{
	/* Match the reference 200 MHz and 19.2 MHz parents, no retune. */
	uint32_t a = rd(gcc, 0x34), b = rd(gcc, 0x4c);
	return (a & 0x371fu) == 0x105u && (b & 0x371fu) == 1u &&
	    !(rd(gcc, 0x60) & 15u);
}

/* Y900 SM8750 cold wake. Only on the dedicated worker, dev_lock held.
 * Source facts: two Y900 DTs, gcc-sun.c, tcsrcc-sun.c, dwc3-msm-core.c,
 * PianoUsbHw.h, UsbCold.h c1/c2, UsbHostHw.h and Sm8750GpuPower.c.
 * No changes to the global PLL configuration, translation or role of a
 * running controller. No active xHCI stop and no fallback under DMA. */
static int tb522fu_usb_phy_start(void);
extern volatile uint32_t sm8750_gcc_vote_owner;
static uintptr_t an_eud;
static unsigned an_report, an_actions;
static struct an_snapshot {
	uint32_t g, c, bcr, gate, eud, pll, vote, ref;
	uint32_t mc, mf, uc, uf, div, branch[MJ_NCLK];
} an_regs[2];
static struct an_core {
	uint32_t id, ctl, sts, mode, cmd, state, rx, tx0, tx1, tx2, valid;
	uint32_t q0, qsel, qend;
} an_dwc[2];
static unsigned ao_link_clock;

static int ar8_epoch(void);
static int ar8_pre_dma(void);
static int ar8_offline(void);
static int ar8_begin_wake(void);
static int ar8_finish(void);

static int
ar8_base_ok(void)
{
	return mj_usb.assist && !active && !mj_usb.blocked && !mj_usb.started_io &&
	    !in_reset && !reset_once && !panic_once && !deadline && gcc && mj_tcsr &&
	    rd(mj_tcsr, 0) == 15u && an_eud && !(rd(an_eud, 0) & 1u);
}

static int
an_ok(void)
{
	return ar8_base_ok() && ar8_epoch();
}

static void
an_sample(unsigned index)
{
	if (!gcc || !mj_tcsr || !am_pll || !am_vote || !am_ref || !an_eud) return;
	struct an_snapshot *a = &an_regs[index];
	a->g = rd(gcc, ELDEN_USB_GDSCR); a->c = rd(gcc, MJ_CFG_GDSC);
	a->bcr = rd(gcc, 0); a->gate = rd(mj_tcsr, 0); a->eud = rd(an_eud, 0);
	a->pll = rd(am_pll, 0); a->vote = rd(am_vote, 0); a->ref = rd(am_ref, 0);
	a->mc = rd(gcc, 0x30); a->mf = rd(gcc, 0x34);
	a->uc = rd(gcc, 0x48); a->uf = rd(gcc, 0x4c); a->div = rd(gcc, 0x60);
	for (unsigned i = 0; i < MJ_NCLK; ++i) a->branch[i] = rd(gcc, mj_clk[i]);
	an_report |= 1u << index;
}

/* No virtual or physical DMA addresses in console diagnostics. The DWC
 * rows are cached while the controller has power. Never read it here. */
static void
an_print(void)
{
	if (!an_report || in_reset || reset_once || panic_once) return;
	for (unsigned i = 0; i < 2; ++i) {
		if (!(an_report & (1u << i))) continue;
		const struct an_snapshot *a = &an_regs[i];
		const struct an_core *d = &an_dwc[i];
		printf("Y9C1 i=%u s=%u g=%x c=%x bcr=%x gate=%x eud=%x pll=%x vote=%x ref=%x act=%x\n",
		    i, y9_result, a->g, a->c, a->bcr, a->gate, a->eud, a->pll, a->vote, a->ref, an_actions);
		printf("Y9RCG i=%u mc=%x mf=%x uc=%x uf=%x div=%x cfg=%x agg=%x master=%x sleep=%x mock=%x\n",
		    i, a->mc, a->mf, a->uc, a->uf, a->div, a->branch[0], a->branch[1],
		    a->branch[2], a->branch[3], a->branch[4]);
		printf("Y9C2 i=%u valid=%x id=%x ctl=%x sts=%x role=%u cmd=%x state=%x tx=%x/%x/%x rx=%x qs=%x/%x/%x\n",
		    i, d->valid, d->id, d->ctl, d->sts, d->mode, d->cmd, d->state, d->tx0, d->tx1, d->tx2, d->rx, d->q0, d->qsel, d->qend);
	}
}

static int
an_power(void)
{
	return an_ok() && mj_domain();
}

/* The existing owner word is shared with A830. Never replace or clear
 * another owner's tag. No write on timeout. Preserve all unrelated votes,
 * leave the enable set even when a later stage fails. */
static int
an_gpll(void)
{
	const uint32_t tag = 0x59395542u;
	uint32_t vote = rd(am_vote, 0);
	if (vote == UINT32_MAX) return 92;
	if (!(vote & 1u)) {
		unsigned locked = 0;
		for (unsigned i = 0; i < 5000; ++i) {
			uint32_t clear = 0;
			if (!an_power()) return 93;
			if (__atomic_compare_exchange_n(&sm8750_gcc_vote_owner, &clear, tag, 0,
			    __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) { locked = 1; break; }
			spin_us(10);
		}
		if (!locked) return 94;
		int error = 0;
		vote = rd(am_vote, 0);
		if (vote == UINT32_MAX || !ar8_pre_dma() || !an_power() || rd(am_vote, 0) != vote ||
		    __atomic_load_n(&sm8750_gcc_vote_owner, __ATOMIC_ACQUIRE) != tag) {
			error = 95;
		} else if (!(vote & 1u)) {
			an_actions |= 1u;
			wr(am_vote, 0, vote | 1u);
			if (rd(am_vote, 0) != (vote | 1u)) error = 96;
		}
		uint32_t mine = tag;
		if (!__atomic_compare_exchange_n(&sm8750_gcc_vote_owner, &mine, 0, 0,
		    __ATOMIC_RELEASE, __ATOMIC_RELAXED)) return 97;
		if (error) return error;
	}
	for (unsigned n = 0; n <= 100; ++n) {
		if (!an_power()) return 98;
		vote = rd(am_vote, 0);
		uint32_t mode = rd(am_pll, 0);
		if (vote == UINT32_MAX || !(vote & 1u) || mode == UINT32_MAX) return 99;
		if (mode & MJ_HIGH) return 0;
		if (n < 100) spin_us(10);
	}
	return 100;
}

static int
an_pll_live(void)
{
	uint32_t p = rd(am_pll, 0), v = rd(am_vote, 0);
	return p != UINT32_MAX && v != UINT32_MAX && (p & MJ_HIGH) && (v & 1u);
}

/* RCGs are local to USB. Never touch a live or unrecognized controller.
 * A parked XO is expected after collapse. Leave the HW_CLK_CONTROL bit
 * alone. Only remove a ROOT_EN request that we issued and still own. */
static int
an_valid_cfg(uint32_t cmd, uint32_t cfg)
{
	if (cfg == UINT32_MAX) return 0;
	uint32_t v = cfg & 0x371fu;
	if (v == 0 || v == 1) return 1;
	return cmd == 0x30 && (v == 0x104u || v == 0x105u || v == 0x108u || v == 0x608u);
}

static int
an_rcg(uint32_t cmd, uint32_t want)
{
	if (!((cmd == 0x30 && want == 0x105u) || (cmd == 0x48 && want == 1u))) return 101;
	if (!an_power() || !an_pll_live()) return 102;
	const uint32_t old = rd(gcc, cmd), orig = rd(gcc, cmd + 4);
	if ((old & 1u) || !an_valid_cfg(cmd, orig)) return 103;
	const uint32_t goal = (orig & ~0x371fu) | want;
	if (orig == goal) return 0;
	if (rd(gcc, cmd) != old || rd(gcc, cmd + 4) != orig || !ar8_pre_dma() || !an_power()) return 104;
	const uint32_t ctrl = (old & ~MJ_HIGH) | 2u;
	if (!(old & 2u)) wr(gcc, cmd, ctrl);
	an_actions |= cmd == 0x30 ? 2u : 4u;
	for (unsigned n = 0; n <= 50; ++n) {
		uint32_t now = rd(gcc, cmd);
		if ((now & ~MJ_HIGH) != ctrl || !an_power() || !an_pll_live()) return 105;
		if (!(now & MJ_HIGH)) break;
		if (n == 50) return 106;
		spin_us(10);
	}
	if (!ar8_pre_dma() || !an_power() || rd(gcc, cmd + 4) != orig || rd(gcc, cmd) != ctrl) return 107;
	wr(gcc, cmd + 4, goal);
	if (!ar8_pre_dma() || !an_power() || rd(gcc, cmd + 4) != goal || rd(gcc, cmd) != ctrl) return 108;
	wr(gcc, cmd, ctrl | 1u);
	for (unsigned n = 0; n <= 100; ++n) {
		uint32_t now = rd(gcc, cmd);
		/* During our own UPDATE, mj_domain() intentionally says busy. */
		if (!an_ok() || !an_pll_live() || (rd(gcc, 0) & 1u) ||
		    !mj_live(rd(gcc, ELDEN_USB_GDSCR), rd(gcc, MJ_CFG_GDSC)) ||
		    (now & ~(MJ_HIGH | 1u)) != ctrl) return 109;
		if (!(now & 1u)) break;
		if (n == 100) return 110;
		spin_us(10);
	}
	if (!ar8_pre_dma() || !an_power() || !an_pll_live() || rd(gcc, cmd) != ctrl ||
	    rd(gcc, cmd + 4) != goal) return 111;
	if (!(old & 2u)) wr(gcc, cmd, ctrl & ~2u);
	if ((rd(gcc, cmd) & ~MJ_HIGH) != (old & ~MJ_HIGH) ||
	    rd(gcc, cmd + 4) != goal) return 112;
	return 0;
}

static int
an_clocks_live(void)
{
	if (!an_power() || am_sources(1, 0)) return 0;
	for (unsigned i = 0; i < MJ_NCLK; ++i) {
		uint32_t v = rd(gcc, mj_clk[i]);
		if ((v & (MJ_HIGH | 1u)) != 1u) return 0;
	}
	return 1;
}

static int
an_preflight(void)
{
	const struct an_snapshot *a = &an_regs[0];
	if (!an_ok() || !y9_safe() || a->bcr || a->gate != 15u || (a->eud & 1u) ||
	    a->g != 0x0222f801u || a->c != 0x04088000u) return 61;
	if (a->pll == UINT32_MAX || a->vote == UINT32_MAX || a->ref == UINT32_MAX ||
	    (a->div & 15u) || !an_valid_cfg(0x30, a->mf) || !an_valid_cfg(0x48, a->uf)) return 113;
	for (unsigned i = 0; i < MJ_NCLK; ++i) {
		uint32_t v = a->branch[i];
		if (v == UINT32_MAX) return 63;
		if ((v & MJ_HIGH) || !(v & 1u)) y9_before |= 1u << i;
	}
	spin_us(20);
	if (!an_ok() || !y9_safe() || !ar8_offline() || rd(gcc, 0) != a->bcr ||
	    rd(gcc, ELDEN_USB_GDSCR) != a->g || rd(gcc, MJ_CFG_GDSC) != a->c ||
	    rd(gcc, 0x30) != a->mc || rd(gcc, 0x34) != a->mf ||
	    rd(gcc, 0x48) != a->uc || rd(gcc, 0x4c) != a->uf ||
	    rd(gcc, 0x60) != a->div || rd(am_ref, 0) != a->ref) return 65;
	for (unsigned i = 0; i < MJ_NCLK; ++i)
		if (rd(gcc, mj_clk[i]) != a->branch[i]) return 65;
	return 0;
}

/* c1 for an initially collapsed domain only. Never change clock selection
 * on a later inherited owner. Every poll has a deadline. */
static int
y9_bringup(void)
{
	int err = an_preflight();
	if (err) return err;
	const uint32_t off = 0x0222f801u;
	if (!y9_safe() || !an_ok() || rd(gcc, MJ_CFG_GDSC) != 0x04088000u ||
	    rd(gcc, ELDEN_USB_GDSCR) != off) return 65;
	if (!ar8_begin_wake()) return 64;
	y9_owned = 32u;
	wr(gcc, ELDEN_USB_GDSCR, off & ~1u);
	for (unsigned n = 0; n <= 1000; ++n) {
		if (!an_ok() || !y9_safe()) return 66;
		if (mj_domain()) break;
		if (n == 1000) return 67;
		spin_us(10);
	}
	err = an_gpll();
	if (err) return err;
	/* With the PLL locked, move both parked USB roots to the SM8750
	 * hardware rate table before waiting for the consumer branches. */
	err = an_rcg(0x30, 0x105u);
	if (err) return err;
	err = an_rcg(0x48, 1u);
	if (err) return err;
	y9_after = y9_before;
	for (unsigned i = 0; i < MJ_NCLK; ++i) {
		if (!an_power() || !an_pll_live() || !y9_parents()) return 68;
		uint32_t v = rd(gcc, mj_clk[i]);
		if (v == UINT32_MAX) return 69;
		if (!(v & 1u)) {
			if (!ar8_pre_dma() || !an_power() || rd(gcc, mj_clk[i]) != v) return 70;
			y9_owned |= 1u << i;
			wr(gcc, mj_clk[i], v | 1u);
		}
		for (unsigned n = 0; n <= 1000; ++n) {
			if (!an_power() || !an_pll_live() || !y9_parents()) return 71;
			uint32_t now = rd(gcc, mj_clk[i]);
			if (now == UINT32_MAX || !(now & 1u)) return 72;
			if (!(now & MJ_HIGH)) break;
			if (n == 1000) return 73 + (int)i;
			spin_us(10);
		}
		y9_after &= ~(1u << i);
	}
	uint32_t ref = rd(am_ref, 0);
	if (ref == UINT32_MAX || ref != an_regs[0].ref ||
	    !an_power() || !an_pll_live() || !ar8_pre_dma()) return 114;
	if (!(ref & 1u)) {
		if (rd(am_ref, 0) != ref || !ar8_pre_dma() || !an_power()) return 115;
		an_actions |= 8u;
		wr(am_ref, 0, ref | 1u);
		spin_us(10);
	}
	if (rd(am_ref, 0) != (ref | 1u)) return 116;
	/* Only here pin the NEW post-update cfg/div/ref. Never compare them
	 * against the parked values captured before the active wake. */
	for (unsigned n = 0; n <= 100; ++n) {
		if (!an_power() || !an_pll_live() || !y9_parents()) return 117;
		err = am_sources(1, 1);
		if (!err) return an_clocks_live() ? 0 : 78;
		if (err != 90 || n == 100) return err;
		spin_us(10);
	}
	return 90;
}

/* Before the cold block reset, PRTCAPDIR can be the reset value or OTG.
 * Take two stable, read-only observations of the active side. Never use
 * a default role to infer a halted controller. No device commands in host
 * mode, no reset with an active DMA target, no soft reset until DEVICE. */
static int
an_core_idle(unsigned index)
{
	if (!regs || !an_clocks_live() || !ar8_pre_dma()) return 118;
	struct an_core *d = &an_dwc[index];
	uint32_t id = rd(regs, DWC3_GSNPSID);
	if (d->valid && d->id != id) return 119;
	d->id = id; d->valid |= 1u;
	if ((id >> 16) != 0x5533u && (id >> 16) != 0x3331u) return 120;
	uint32_t g = rd(regs, 0xc110), sts = rd(regs, DWC3_GSTS);
	unsigned role = (g >> 12) & 3u;
	if ((d->valid & 2u) && (d->ctl != g || d->sts != sts)) return 121;
	d->ctl = g; d->sts = sts; d->mode = role; d->valid |= 2u;
	unsigned current = sts & 3u;
	int cold = (y9_owned & 32u) && !ao_link_clock;
	int undecided = cold && (role == 0 || role == 3);
	if (g == UINT32_MAX || (g & 0x800u) || (sts & 0x7b0u) || current > 1 ||
	    (!undecided && !((role == 2 && !current) || (role == 1 && current == 1)))) return 122;
	uint32_t p0 = rd(regs, DWC3_GHWPARAMS0), p1 = rd(regs, DWC3_GHWPARAMS1);
	uint32_t p3 = rd(regs, DWC3_GHWPARAMS3);
	unsigned count = (p1 >> 15) & 63u, width = p0 >> 24;
	unsigned total = (p3 >> 12) & 63u, in = (p3 >> 18) & 31u;
	if (((p0 & 3u) != 0 && (p0 & 3u) != 2) || !count || count > 32 ||
	    total < 6 || total > 32 || in < 3 || in + 3 > total || !(p3 & 4u) ||
	    width < 32 || width > 64 ||
	    (width < 64 && dma_phys + DWC3_DMA_BYTES > (1ULL << width))) return 123;
	/* A powered-down block may retain interrupt enables and size fields.
	 * A live address, pending byte or command is never just stale setup. */
	int retained = !index && cold && !current;
	for (unsigned i = 0; i < count; ++i) {
		uint32_t size = rd(regs, DWC3_GEVNTSIZ(i));
		if (rd(regs, DWC3_GEVNTADRLO(i)) || rd(regs, DWC3_GEVNTADRHI(i)) ||
		    (size & 0x7fff0003u) || (!retained && (size & 0xffffu)) ||
		    rd(regs, DWC3_GEVNTCOUNT(i))) return 124;
	}
	if (!an_clocks_live() || rd(regs, 0xc110) != g || rd(regs, DWC3_GSTS) != sts) return 125;
	if (!current) {
		uint32_t cmd = rd(regs, DWC3_DCTL), status = rd(regs, DWC3_DSTS);
		d->cmd = cmd; d->state = status; d->valid |= 4u;
		/* COREIDLE can depend on the very PIPE clock we are bringing up.
		 * HALT, RUN_STOP, reset and command checks still apply throughout. */
		const uint32_t idle = DWC3_DSTS_DEVCTRLHLT | (cold ? 0u : DWC3_DSTS_COREIDLE);
		if (status == UINT32_MAX || (cmd & 0xe0000000u)) return 126;
		uint32_t en = rd(regs, DWC3_DALEPENA), ev = rd(regs, DWC3_DEVTEN);
		if (en == UINT32_MAX || ev == UINT32_MAX || (total < 32 && (en >> total)) ||
		    (!retained && (en || ev)) ||
		    (rd(regs, DWC3_DGCMD) & DWC3_DGCMD_CMDACT)) return 126;
		for (unsigned i = 0; i < total; ++i)
			if (rd(regs, DWC3_DEPCMD(i)) & DWC3_DEPCMD_CMDACT) return 127;
		if ((status & idle) != idle) return 149;
		d->tx0 = rd(regs, DWC3_GTXFIFOSIZ(0)); d->tx1 = rd(regs, DWC3_GTXFIFOSIZ(1));
		d->tx2 = rd(regs, DWC3_GTXFIFOSIZ(2)); d->rx = rd(regs, DWC3_GRXFIFOSIZ(0));
		d->valid |= 8u;
	} else {
		/* A host can only be considered for BCR when already halted
		 * with no active ring or context. Never write an xHCI register.
		 * CRCR's address bits are not a reliable readback. Check CRR,
		 * DCBAAP and all reported runtime interrupters independently. */
		uint32_t cap = rd(regs, 0), n = rd(regs, 4), rt = rd(regs, 0x18);
		uint32_t op = cap & 255u, version = cap >> 16, intrs = (n >> 8) & 2047u;
		if (op < 0x20u || (op & 3u) || version < 0x100u || version > 0x120u ||
		    !intrs || intrs > 32 || !(n & 255u) || !(n >> 24) || rt < 0x400u ||
		    (rt & 31u) || rt > 0xc000u - 32u * (intrs + 1u)) return 128;
		d->cmd = rd(regs, op); d->state = rd(regs, op + 4); d->valid |= 4u;
		if (d->cmd || (d->state & 0x1f0du) != 1u ||
		    (rd(regs, op + 0x18) & 0xeu) || rd(regs, op + 0x30) ||
		    rd(regs, op + 0x34) || rd(regs, op + 0x38)) return 129;
		for (unsigned i = 0; i < intrs; ++i) {
			unsigned base = rt + 32*(i+1);
			if ((rd(regs, base) & 3u) || rd(regs, base + 8) ||
			    rd(regs, base + 16) || rd(regs, base + 20) ||
			    rd(regs, base + 24) || rd(regs, base + 28)) return 130;
		}
	}
	return an_clocks_live() && rd(regs, 0xc110) == g &&
	    rd(regs, DWC3_GSTS) == sts && ar8_pre_dma() ? 0 : 131;
}

static int
an_quiet(unsigned index)
{
	int rc = an_core_idle(index);
	for (unsigned n = 0; n < 200 && rc == 149; ++n) {
		spin_us(100);
		rc = an_core_idle(index);
	}
	if (rc) return rc;
	spin_us(20);
	return an_core_idle(index);
}

/* On a proven cold wake only, pulse USB30_PRIM_BCR. Only deassert
 * our own asserted bit. The remainder of the register must not change. */
static int
an_c2(void)
{
	if (!(y9_owned & 32u) || !an_clocks_live()) return 132;
	if (!regs) regs = ml_io_map(ELDEN_USB_DWC_PHYS, ELDEN_USB_DWC_BYTES);
	if (!regs) return 133;
	int rc = an_quiet(0);
	if (rc) return rc;
	if (!an_clocks_live() || !ar8_pre_dma() || rd(gcc, 0) != 0) return 134;
	an_actions |= 16u;
	wr(gcc, 0, 1u);
	spin_us(20);
	/* Release a reset that we asserted only if ownership is unchanged.
	 * A lost safety gate refuses subsequent core access. */
	if (rd(gcc, 0) != 1u || !ar8_base_ok() ||
	    !mj_live(rd(gcc, ELDEN_USB_GDSCR), rd(gcc, MJ_CFG_GDSC)) ||
	    am_sources(0, 0)) return 135;
	wr(gcc, 0, 0u);
	spin_us(1000);
	if (!an_clocks_live() || !ar8_pre_dma()) return 136;
	rc = an_quiet(1);
	if (rc) return rc;
	if (an_dwc[1].id != an_dwc[0].id) return 137;
	if (an_dwc[1].mode != 2u) {
		/* Our BCR completed and the active side has twice proved idle.
		 * Select DEVICE explicitly even when PRTCAPDIR reset to OTG/0. */
		if (!an_clocks_live() || !ar8_pre_dma() ||
		    rd(regs, DWC3_GSTS) != an_dwc[1].sts ||
		    rd(regs, 0xc110) != an_dwc[1].ctl) return 138;
		an_actions |= 32u;
		wr(regs, 0xc110, (an_dwc[1].ctl & ~0x3000u) | 0x2000u);
		for (unsigned n = 0; n <= 1000; ++n) {
			if (!an_clocks_live()) return 139;
			if ((rd(regs, 0xc110) & 0x3800u) == 0x2000u && !(rd(regs, DWC3_GSTS) & 3u)) break;
			if (n == 1000) return 140;
			spin_us(10);
		}
		an_dwc[1].valid = 1u;
		rc = an_quiet(1);
		if (rc) return rc;
	}
	if (!an_clocks_live() || an_dwc[1].mode != 2u || !ar8_pre_dma()) return 141;
	return 0;
}

/* High-speed-only TB522FU. QSCRATCH is outside the DWC3 core. The
 * unpowered QMP cannot provide PIPE. Switch to UTMI before waiting for
 * COREIDLE and before any DCTL.CSFTRST. Keep all unrelated glue bits. */
static int
ao_recheck(void)
{
	return an_eud && !(rd(an_eud, 0) & 1u) && mj_idle();
}
static int
ao_held(void)
{
	if (!regs || !qs || an_core_idle(1) ||
	    !(y9_owned & 32u) || !(an_actions & 16u) ||
	    rd(regs, DWC3_GSNPSID) != an_dwc[1].id ||
	    (rd(regs, DWC3_GCTL) & 0x3800u) != 0x2000u ||
	    (rd(regs, DWC3_GSTS) & 0x7b3u)) return 0;
	uint32_t st = rd(regs, DWC3_DSTS);
	return st != UINT32_MAX && (st & DWC3_DSTS_DEVCTRLHLT) &&
	    !(rd(regs, DWC3_DCTL) & 0xe0000000u) && !rd(regs, DWC3_DALEPENA) &&
	    !rd(regs, DWC3_DEVTEN) && !rd(regs, DWC3_GEVNTADRLO(0)) &&
	    !rd(regs, DWC3_GEVNTADRHI(0)) && !rd(regs, DWC3_GEVNTCOUNT(0));
}
static int
ao_utmi(void)
{
	const uint32_t off = 8u, gate = 1u << 8, sel = (1u << 0) | (1u << 3);
	struct an_core *d = &an_dwc[1];
	if (!qs) {
		qs = ml_io_map(ELDEN_USB_QSCRATCH_PHYS & ~0xfffULL, 0x1000);
		if (qs) qs += ELDEN_USB_QSCRATCH_PHYS & 0xfff;
	}
	if (!ao_held()) return 150;
	d->q0 = rd(qs, off);
	if (d->q0 == UINT32_MAX) return 151;
	uint32_t v = d->q0;
	if ((v & (gate | sel)) != sel) {
		if (!ao_held() || rd(qs, off) != v) return 152;
		wr(qs, off, v |= gate);
		spin_us(100);
		if (!ao_held() || rd(qs, off) != v) return 153;
		wr(qs, off, v |= sel);
		spin_us(100);
		if (!ao_held() || (d->qsel = rd(qs, off)) != v) return 154;
		wr(qs, off, v &= ~gate);
	} else d->qsel = v;
	if (!ao_held() || (d->qend = rd(qs, off)) != v || (v & (gate | sel)) != sel) return 155;
	an_actions |= 64u;
	ao_link_clock = 1;
	return 0;
}

/* Only the single late cold attempt may publish a previously absent SID.
 * Based on PianoDwc3/SmmuStream.h (see LICENSE.PianoDwc3). Never redirect
 * a populated entry. Keep the initial match count and the final readbacks. */
enum {
	AP_INPUT, AP_REUSE, AP_INSTALL, AP_CONFLICT, AP_NOT_COLD, AP_NO_SLOT,
	AP_NO_BANK, AP_CHANGED, AP_CB, AP_S2CR, AP_SMR, AP_TIMEOUT, AP_VERIFY,
	AP_PLANNED, AP_HANDOFF
};
#define AP_NONE 255u
static struct {
	uint32_t matches, slot, bank, smr, s2cr, action;
	uint32_t groups, banks, stage2, valid_cnt, free_cnt, free_smr, free_s2cr;
} ap_log;

/* Only the pre-DMA clock/reset path can inspect a proposal. Other users
 * continue to require the exact pinned SID and the original DMA checks. */
enum { A8_NONE, A8_PLAN, A8_COMMIT, A8_FAILED };
static struct {
	struct ap_geometry g;
	uint64_t dma;
	uint32_t mode, slot, bank, smr, s2cr, ctl, va, attr;
	uint32_t pristine, pending_sid, ufs, route, uslots, inherited, deferred;
	uint32_t reclaim, phase;
} ar8;

static int
ar8_ufs_same(void)
{
	if (ar8.uslots != 1 || !ar8.ufs || ar8.ufs > ar8.g.groups ||
	    rd(smmu, 0x800 + 4*(ar8.ufs-1)) != (MJ_HIGH | 0x60u) ||
	    rd(smmu, 0xc00 + 4*(ar8.ufs-1)) != ar8.route) return 0;
	unsigned type = (ar8.route >> 16) & 3u, b = ar8.route & 255u;
	if (type == 1) return 1;
	if (type || b < ar8.g.stage2 || b >= ar8.g.banks) return 0;
	uint32_t va = rd(smmu, 0x1800 + 4*b);
	if (ar8.reclaim)
		return b == 82u && va == 1u && rd(smmu, 0x1000 + 4*b) == 0x10000u &&
		    rd(smmu, (ar8.g.pages + b)*4096u) == 0;
	return va != UINT32_MAX && (va & 1u) &&
	    (rd(smmu, 0x1000 + 4*b) & 0x30000u) == 0x10000u &&
	    !(rd(smmu, (ar8.g.pages + b)*4096u) & 1u);
}

/* After publishing, guard the interval through PHY setup and the first
 * DMA start as well. A changed ID or CR0 must never silently shrink the
 * alias search to the architectural window. */
static int
ar13_pinned(void)
{
	if (!ar8.reclaim) return 1;
	if (ar8.phase != 5u || !ar8_same(&ar8.g) || !ar8_ufs_same() ||
	    !ar13_empty((ar8.g.pages + ar8.bank)*4096u, 0) ||
	    rd(smmu, 0x800 + 4*ar8.slot) != (MJ_HIGH | ELDEN_USB_SID) ||
	    rd(smmu, 0xc00 + 4*ar8.slot) != ar8.bank ||
	    rd(smmu, 0x1800 + 4*ar8.bank) != 1u ||
	    rd(smmu, 0x1000 + 4*ar8.bank) != 0x10000u ||
	    rd(smmu, (ar8.g.pages + ar8.bank)*4096u)) return 0;
	for (unsigned i = 1; i < 132u; ++i) {
		uint32_t v = rd(smmu, 0x800 + 4*i), c = rd(smmu, 0xc00 + 4*i);
		if (v == UINT32_MAX || c == UINT32_MAX || (c & 0x300ffu) == 82u ||
		    (v && ar8_ufs_cover(v | MJ_HIGH))) return 0;
	}
	return ar8_same(&ar8.g);
}

/* This predicate also runs while the worker owns RCG UPDATE and BCR.
 * It cannot call an_ok(), touch the powered-off DWC or depend on a reset
 * having been released. Refuse drift before the next operation. */
static int
ar8_epoch(void)
{
	if (ar8.mode == A8_NONE) return 1;
	const struct ap_geometry *g = &ar8.g;
	if (ar8.mode == A8_FAILED || !y9_attempted || am_bound || y9_late_init ||
	    mj_usb.step != 12 || ao_link_clock || an_regs[0].bcr ||
	    an_regs[0].g != 0x0222f801u || an_regs[0].c != 0x04088000u ||
	    !dma_phys || dma_phys != ar8.dma || ap_log.slot != ar8.slot ||
	    ap_log.bank != ar8.bank || ap_log.matches ||
	    !ar8_same(g) || !ar8_ufs_same()) return 0;
	if (ar8.mode == A8_COMMIT) return 1;
	const unsigned i = ar8.slot, b = ar8.bank;
	return ar8.mode == A8_PLAN && i < g->groups && b < g->banks &&
	    rd(smmu, 0x800 + 4*i) == ar8.smr && rd(smmu, 0xc00 + 4*i) == ar8.s2cr &&
	    rd(smmu, (g->pages + b)*4096u) == ar8.ctl &&
	    rd(smmu, 0x1800 + 4*b) == ar8.va && rd(smmu, 0x1000 + 4*b) == ar8.attr;
}

/* Full read-only proof at each existing write boundary. Only after the
 * dedicated reset and two consistent device-mode observations. */
static int
ar8_stopped(void)
{
	const struct an_core *d = &an_dwc[1];
	if (!(y9_owned & 32u) || !(an_actions & 16u) || !regs || d->valid != 15u ||
	    d->mode != 2u || (d->sts & 3u) || !an_clocks_live() || !y9_safe() ||
	    rd(gcc, 0) || rd(regs, DWC3_GSNPSID) != d->id ||
	    rd(regs, DWC3_GCTL) != d->ctl || rd(regs, DWC3_GSTS) != d->sts ||
	    rd(regs, DWC3_DCTL) != d->cmd || (d->cmd & 0xe0000000u)) return 0;
	const uint32_t st = rd(regs, DWC3_DSTS);
	if (st == UINT32_MAX || !(st & DWC3_DSTS_DEVCTRLHLT) ||
	    rd(regs, DWC3_DALEPENA) || rd(regs, DWC3_DEVTEN) ||
	    (rd(regs, DWC3_DGCMD) & DWC3_DGCMD_CMDACT)) return 0;
	const unsigned rings = (rd(regs, DWC3_GHWPARAMS1) >> 15) & 63u;
	const unsigned eps = (rd(regs, DWC3_GHWPARAMS3) >> 12) & 63u;
	if (!rings || rings > 32 || eps < 6 || eps > 32) return 0;
	for (unsigned i = 0; i < rings; ++i)
		if (rd(regs, DWC3_GEVNTADRLO(i)) || rd(regs, DWC3_GEVNTADRHI(i)) ||
		    rd(regs, DWC3_GEVNTCOUNT(i)) || (rd(regs, DWC3_GEVNTSIZ(i)) & 0x7fffffffu)) return 0;
	for (unsigned i = 0; i < eps; ++i)
		if (rd(regs, DWC3_DEPCMD(i)) & DWC3_DEPCMD_CMDACT) return 0;
	return an_clocks_live() && rd(regs, DWC3_GCTL) == d->ctl &&
	    rd(regs, DWC3_GSTS) == d->sts && rd(regs, DWC3_DCTL) == d->cmd &&
	    rd(regs, DWC3_DSTS) == st;
}


static int
ap_cold(void)
{
	return y9_attempted && !am_bound && !y9_late_init && mj_usb.step == 12 &&
	    an_ok() && y9_safe() && !an_regs[0].bcr && !rd(gcc, 0) &&
	    an_regs[0].g == 0x0222f801u && rd(gcc, ELDEN_USB_GDSCR) == an_regs[0].g &&
	    an_regs[0].c == 0x04088000u && rd(gcc, MJ_CFG_GDSC) == an_regs[0].c;
}

static int
ap_unchanged(const struct ap_geometry *g)
{
	if (!ar8_same(g)) return 0;
	if (ar8.mode == A8_PLAN)
		return g == &ar8.g && an_ok() && y9_safe();
	if (ar8.mode == A8_COMMIT)
		return g == &ar8.g && (ar8.deferred ? ar8_stopped() : ap_cold());
	return ar8.mode == A8_NONE && ap_cold();
}

/* Recheck ownership at each boundary. Include translation S2CRs even
 * before VALID is set, in case another driver is staging an entry. */
static int
ap_exclusive(const struct ap_geometry *g, unsigned published)
{
	if (!ap_unchanged(g)) return 0;
	const unsigned limit = ar8.reclaim ? 132u : g->groups;
	if (ar8.reclaim && (!ar13_grant || !ar13_board(g) || !ar8_boot.released ||
	    ap_log.slot != 3u || ap_log.bank <= 3u || ap_log.bank >= 82u ||
	    !ar8_ufs_same() || !ar13_empty((g->pages + ap_log.bank)*4096u, ar8.phase == 2u))) return 0;
	for (unsigned i = 0; i < limit; ++i) {
		uint32_t v = rd(smmu, 0x800 + 4*i), c = rd(smmu, 0xc00 + 4*i);
		if (v == UINT32_MAX || c == UINT32_MAX) return 0;
		if (ar8.reclaim && ((c & 0x30000u) == 0x30000u ||
		    (i >= g->groups && (v & MJ_HIGH)) ||
		    (i && ((v && ar8_ufs_cover(v | MJ_HIGH)) || (c & 0x300ffu) == 82u)))) return 0;
		if (v && !(v & MJ_HIGH) && ap_covers(v | MJ_HIGH) &&
		    !(ar8.reclaim && i == ap_log.slot && v == ELDEN_USB_SID &&
		      c == (ar8.phase >= 4u ? ap_log.bank : 0x20003u))) return 0;
		if (ar8_ufs_cover(v) && i + 1u != ar8.ufs) return 0;
		if (i == ap_log.slot) {
			if (!!(v & MJ_HIGH) != published || v != ap_log.smr || c != ap_log.s2cr) return 0;
		} else if (ap_covers(v) || (c & 0x300ffu) == ap_log.bank) return 0;
	}
	return ap_unchanged(g) && !(rd(smmu, 0x74) & 1u) &&
	    rd(smmu, 0x800 + 4*ap_log.slot) == ap_log.smr &&
	    rd(smmu, 0xc00 + 4*ap_log.slot) == ap_log.s2cr;
}

/* The non-faulting fallback is still physically off at this point. */
static int
ar8_offline(void)
{
	if (ar8.mode == A8_NONE) return am_stream(0);
	return ar8.mode == A8_PLAN && ap_cold() && ap_exclusive(&ar8.g, 0);
}

static int
ar8_pre_dma(void)
{
	if (ar8.mode == A8_NONE) return am_stream(0);
	return ar8.mode == A8_PLAN && ar8.deferred && ap_exclusive(&ar8.g, 0);
}

static unsigned
ar8_prepare(const struct ap_geometry *g, const uint64_t used[2])
{
	if (!ap_cold()) return AP_NOT_COLD;
	/* This is the one board-owned USB0 record, not a pool of invalid
	 * slots. A non-matching handoff does not relax the generic path. */
	if (ap_log.slot == AP_NONE && !ar8.pristine && !ar8_boot.pristine &&
	    ar8_boot.valid && ar8_boot.released && ar8.pending_sid && !ar8.inherited &&
	    ar8.ufs == 1u && ar8.route == 82u && ar8_ufs_same() &&
	    ar13_released(g, ar8_boot.referenced)) {
		ar8.reclaim = 1;
		ap_log.slot = 3u;
		ap_log.smr = ELDEN_USB_SID;
		ap_log.s2cr = 0x20003u;
	}
	if (ap_log.slot == AP_NONE && !ar8.pristine) return AP_NO_SLOT;
	/* Refuse handoff ambiguity before changing either clocks or routing.
	 * USB and UFS use the same APPS SMMU, but distinct streams and banks. */
	if (ap_log.slot == AP_NONE || !ar8_boot.valid || ar8_boot.covers || !ar8_same(&ar8_boot.g) ||
	    !ar8_ufs_same() || ar8_boot.ufs != ar8.ufs ||
	    ar8_boot.route != ar8.route || (ar8.route & 0x20000u) ||
	    (!ar8.reclaim && (ar8_boot.staged || ar8.pending_sid || (g->id0 & 255u) > 128u))) return AP_HANDOFF;
	/* Leave the top bank for UFS. Do not use a stage-2-only bank. */
	for (unsigned b = g->banks - 1; b > g->stage2; ) {
		--b;
		if (ar8.reclaim && b <= 3u) break;
		if ((used[b / 64] >> (b % 64)) & 1u) continue;
		if (ar8_boot.referenced[b / 32] & (1u << (b % 32))) continue;
		/* Do not clear a disabled bank with VA or context metadata left. */
		if (rd(smmu, 0x1800 + 4*b) || rd(smmu, 0x1000 + 4*b)) continue;
		if (rd(smmu, (g->pages + b) * 4096u) & (ar8.reclaim ? 0x61u : 1u)) continue;
		if (ar8.reclaim && !ar13_empty((g->pages + b) * 4096u, 0)) continue;
		ap_log.bank = b;
		break;
	}
	if (ap_log.bank == AP_NONE) return AP_NO_BANK;
	const unsigned bank = ap_log.bank, cb = (g->pages + bank) * 4096u;
	const unsigned va = 0x1800 + 4*bank, attr = 0x1000 + 4*bank;
	const uint32_t ctl = rd(smmu, cb), prev_va = rd(smmu, va), prev_attr = rd(smmu, attr);
	if ((ctl & (ar8.reclaim ? 0x61u : 1u)) || prev_va || prev_attr) return AP_CHANGED;
	spin_us(20);
	if (!ap_exclusive(g, 0) || rd(smmu, cb) != ctl || rd(smmu, va) != prev_va ||
	    rd(smmu, attr) != prev_attr) return AP_CHANGED;
	ar8.dma = dma_phys;
	ar8.slot = ap_log.slot; ar8.bank = ap_log.bank;
	ar8.smr = ap_log.smr; ar8.s2cr = ap_log.s2cr;
	ar8.ctl = ctl; ar8.va = prev_va; ar8.attr = prev_attr;
	/* Only a controller where unmatched requests already fault may wake
	 * before the route is installed. Never change global SMMU policy.
	 * Otherwise retain the original power-off ordering after preflight. */
	ar8.deferred = !!(g->cr0 & (1u << 10));
	if (ar8.reclaim && !ar8.deferred) return AP_HANDOFF;
	ar8.mode = A8_PLAN;
	return AP_PLANNED;
}

static unsigned
ar8_publish(const struct ap_geometry *g)
{
	if (ar8.mode != A8_COMMIT || g != &ar8.g || ap_log.smr != ar8.smr ||
	    ap_log.s2cr != ar8.s2cr) return AP_CHANGED;
	const unsigned bank = ap_log.bank, cb = (g->pages + bank) * 4096u;
	const unsigned va = 0x1800 + 4*bank, attr = 0x1000 + 4*bank;
	const unsigned route = 0xc00 + 4*ap_log.slot, match = 0x800 + 4*ap_log.slot;
	const uint32_t prev_va = ar8.va, prev_attr = ar8.attr;
	if (!ap_exclusive(g, 0) || rd(smmu, cb) != ar8.ctl || rd(smmu, va) != prev_va ||
	    rd(smmu, attr) != prev_attr) return AP_CHANGED;
	wr(smmu, cb, 0u);
	if (ar8.reclaim) ar8.phase = 1u;
	if (!ap_exclusive(g, 0) || rd(smmu, cb) || rd(smmu, va) != prev_va ||
	    rd(smmu, attr) != prev_attr) return AP_CB;
	wr(smmu, va, 1u);
	if (ar8.reclaim) ar8.phase = 2u;
	if (!ap_exclusive(g, 0) || rd(smmu, va) != 1u || rd(smmu, attr) != prev_attr ||
	    rd(smmu, cb)) return AP_CB;
	wr(smmu, attr, 0x10000u);
	if (ar8.reclaim) ar8.phase = 3u;
	if (!ap_exclusive(g, 0) || rd(smmu, cb) || rd(smmu, va) != 1u ||
	    rd(smmu, attr) != 0x10000u || rd(smmu, match) != ap_log.smr ||
	    rd(smmu, route) != ap_log.s2cr) return AP_CB;
	wr(smmu, route, bank);
	if (ar8.reclaim) ar8.phase = 4u;
	ap_log.s2cr = rd(smmu, route);
	if (ap_log.s2cr != bank || !ap_exclusive(g, 0) ||
	    rd(smmu, cb) || rd(smmu, va) != 1u ||
	    rd(smmu, attr) != 0x10000u || rd(smmu, route) != ap_log.s2cr ||
	    rd(smmu, match) != ap_log.smr) return AP_S2CR;
	wr(smmu, match, MJ_HIGH | ELDEN_USB_SID);
	if (ar8.reclaim) ar8.phase = 5u;
	ap_log.smr = rd(smmu, match);
	if (ap_log.smr != (MJ_HIGH | ELDEN_USB_SID) || !ap_unchanged(g) ||
	    rd(smmu, route) != ap_log.s2cr) return AP_SMR;
	if (!ap_exclusive(g, 1)) return AP_VERIFY;
	wr(smmu, 0x68, UINT32_MAX);
	wr(smmu, 0x70, UINT32_MAX);
	for (unsigned n = 0; ; ++n) {
		if (!(rd(smmu, 0x74) & 1u)) break;
		if (n == 10000u || !an_ok() || !y9_safe()) return AP_TIMEOUT;
		spin_us(10);
	}
	if (!ap_exclusive(g, 1) || rd(smmu, cb) || rd(smmu, va) != 1u ||
	    rd(smmu, attr) != 0x10000u) return AP_VERIFY;
	return AP_INSTALL;
}

static int
ar8_begin_wake(void)
{
	if (ar8.mode == A8_PLAN && !ar8.deferred && !ar8_finish()) return 0;
	return ar8_pre_dma() && y9_safe() && an_ok() && !rd(gcc, 0) &&
	    rd(gcc, MJ_CFG_GDSC) == 0x04088000u && rd(gcc, ELDEN_USB_GDSCR) == 0x0222f801u;
}

static int
ar8_pin(const struct ap_geometry *g)
{
	if (!ar8_same(g) || !an_ok() || !y9_safe() || smmu_identity(dma_phys, DWC3_DMA_BYTES) ||
	    !am_stream(1) || am_sid[0] != ap_log.slot || am_sid[1] != ap_log.smr ||
	    am_sid[2] != ap_log.s2cr || am_sid[6] != g->id1) {
		ap_log.action = AP_VERIFY;
		if (!mj_usb.guard) mj_usb.guard = 4;
		return 0;
	}
	return 1;
}

/* No escaping with a provisional route. On any fault, preserve the last
 * readback for diagnostics, then refuse PHY, DMA, and all further claims. */
static int
ar8_finish(void)
{
	if (ar8.mode == A8_NONE) return am_stream(0);
	if (ar8.mode != A8_PLAN || !ap_exclusive(&ar8.g, 0) ||
	    (ar8.deferred ? !ar8_stopped() : !ap_cold())) {
		ap_log.action = AP_CHANGED;
	} else {
		ar8.mode = A8_COMMIT;
		ap_log.action = ar8_publish(&ar8.g);
		if (ap_log.action == AP_INSTALL && ar8_pin(&ar8.g)) {
			ar8.mode = A8_NONE;
			an_actions |= 0x200u;
			return 1;
		}
	}
	ar8.mode = A8_FAILED;
	if (!mj_usb.guard) mj_usb.guard = (ap_log.action == AP_CB) ? 4 : 3;
	return 0;
}

static int
ap_stream(unsigned inherited)
{
	struct ap_geometry g;
	uint64_t used[2] = {0, 0};
	if (ar8.mode != A8_NONE) return 0;
	ar8.inherited = inherited;
	ap_log.slot = ap_log.bank = AP_NONE;
	if (mj_dma_map() || ap_geometry_read(dma_phys, DWC3_DMA_BYTES, &g)) return 0;
	ar8.g = g;
	ar8_boot.geometry_changed = ar8_boot.valid && !ar8_same(&ar8_boot.g);
	ap_log.groups = g.groups; ap_log.banks = g.banks; ap_log.stage2 = g.stage2;
	ap_log.valid_cnt = ap_log.free_cnt = ap_log.free_smr = ap_log.free_s2cr = 0;
	/* VALID clear is not proof of ownership. Count invalid entries for
	 * diagnostics but only consider a pristine slot. Reserve every S2CR
	 * translation target, including one staged by another driver. */
	for (unsigned i = 0; i < g.groups; ++i) {
		const uint32_t v = rd(smmu, 0x800 + 4*i), c = rd(smmu, 0xc00 + 4*i);
		if (v == UINT32_MAX || c == UINT32_MAX) {
			ap_log.action = AP_CONFLICT;
			mj_usb.guard = 3;
			return 0;
		}
		unsigned b = c & 255u;
		if (!(c & 0x30000u) && b < g.banks) used[b / 64] |= 1ull << (b % 64);
		if (ar8_pristine(v, c)) ++ar8.pristine;
		if (v && !(v & MJ_HIGH) && ap_covers(v | MJ_HIGH)) ar8.pending_sid = 1;
		if (ar8_ufs_cover(v)) {
			++ar8.uslots;
			if (v == (MJ_HIGH | 0x60u)) { ar8.ufs = i + 1u; ar8.route = c; }
		}
		if (v & MJ_HIGH) {
			++ap_log.valid_cnt;
		} else if (!ap_log.free_cnt++) {
			ap_log.free_smr = v;
			ap_log.free_s2cr = c;
		}
		if (ap_covers(v)) {
			++ap_log.matches;
			ap_log.slot = i; ap_log.smr = v; ap_log.s2cr = c;
			ap_log.bank = !(c & 0x30000u) ? b : AP_NONE;
		} else if (ar8_pristine(v, c) &&
		    ((ar8_boot.free_class[i / 16] >> (2u * (i % 16))) & 3u) == 1u + (c >> 16) && ap_log.slot == AP_NONE) {
			ap_log.slot = i; ap_log.smr = v; ap_log.s2cr = c;
		}
	}
	if (ap_log.matches) {
		if (ar8.pending_sid || ap_log.matches != 1 || ap_log.smr != (MJ_HIGH | ELDEN_USB_SID)) {
			ap_log.action = AP_CONFLICT;
			mj_usb.guard = 3;
			return 0;
		}
		ap_log.action = AP_REUSE;
	} else {
		ap_log.action = inherited ? AP_NOT_COLD : ar8_prepare(&g, used);
		if (ap_log.action != AP_PLANNED) {
			if (ap_log.action == AP_HANDOFF) {
				/* Keep the legacy action range understood by the desktop. */
				an_actions |= 0x800u;
				ap_log.action = AP_CHANGED;
			}
			mj_usb.guard = (ap_log.action == AP_NO_BANK || ap_log.action == AP_CB) ? 4 : 3;
			return 0;
		}
		an_actions |= ar8.deferred ? 0x100u : 0x80u;
		return 1;
	}
	return ar8_pin(&g);
}

static int
an_c12(unsigned inherited)
{
	if (!am_map_sources()) return 86;
	if (!an_eud) an_eud = ml_io_map(0x088e2000ULL, sizeof(uint32_t));
	if (!an_eud) return 142;
	an_sample(0);
	if (!an_ok() || !y9_safe()) return 143;
	if (!ap_stream(inherited)) return 64;
	if (ar8.inherited) an_actions |= 0x400u;
	if (inherited) {
		/* No retune, PHY write or reset on a live external handoff. */
		int err = am_sources(1, 1);
		if (err) return err;
		spin_us(20);
		return an_clocks_live() && am_stream(0) ? 0 : 144;
	}
	int err = y9_bringup();
	if (err) return err;
	err = an_c2();
	if (err) return err;
	if (!ar8_finish()) return 64;
	if (!an_clocks_live() || !am_stream(0)) return 145;
	err = tb522fu_usb_phy_start();
	if (err) return err >= 160 && err <= 199 ? err : 159;
	if (!an_clocks_live() || !am_stream(0)) return 146;
	an_dwc[1].valid = 1u;
	err = an_quiet(1);
	if (err || an_dwc[1].mode != 2u) return err ? err : 147;
	err = ao_utmi();
	if (err) return err;
	an_dwc[1].valid = 1u;
	err = an_quiet(1);
	if (err) return err;
	return an_dwc[1].mode == 2u && am_fifos() ? 0 : 147;
}

/* Caller owns dev_lock. The original attempt stopped before core access.
 * If firmware later powered the controller, skip the wake altogether.
 * On an incomplete wake, keep the enables, never drop another user's vote.
 * Do not repeat any write after a timeout or loss of ownership. */
/* TB522FU c3..c5. Supplies resolved by name through the running board's
 * command DB. A single EE0 channel for the DT's pmih010x@7/fd00 only.
 * Related sources: SM8750 Sm8750Rpmh.h, PianoSpmi.h, PianoUsbHw.h,
 * QCOM phy-msm-m31-eusb2.c and repeater-qti-pmic-eusb2.c. */
#include "Sm8750Rpmh.h"
static Sm8750CmdDb an_db; /* 128 KiB, never on the kernel stack */
static struct {
	unsigned started, mask, rail, step, tcs, apid, ix;
	int rc;
	uint32_t st, en, fe, fv, por, common, hs, ov;
	uintptr_t core, cfg, obs, chan, m31, reset;
} an_p;
/* First word in the board's shared PianoSpmiWords. Bounded claim only,
 * never force ownership. No allocation, logging or sleep while held. */
extern volatile uint32_t piano_spmi_words;
static uint32_t an_rd(void *p,uint32_t off) { return rd((uintptr_t)p,off); }
static void an_wr(void *p,uint32_t off,uint32_t val) { wr((uintptr_t)p,off,val); }

static int
an_supply(void)
{
	/* Always-on aliases for UFS refgen & analog: enable only. Do not
	 * replace another consumer's mode or voltage for either shared rail. */
	static const struct { const char *id; unsigned mv; } r[] = {
		{"ldof1",0}, {"ldog3",0}, {"ldod2",880}, {"ldob15",1800}, {"ldob5",3104}
	};
	const Sm8750RpmhIo db = {(void *)(uintptr_t)ml_io_map(0x81c60000ULL,Sm8750CmdDbBytes),an_rd,NULL,NULL};
	const Sm8750RpmhIo drv = {(void *)(uintptr_t)ml_io_map(0x16520000ULL,0x10000),an_rd,an_wr,io_delay};
	if (!db.context || !drv.context) return 160;
	an_p.rc = Sm8750CmdDbCopy(&db,&an_db);
	if (an_p.rc) return 161;
	uint32_t addr[5];
	for (unsigned i=0;i<5;++i) {
		an_p.rail = i;
		an_p.rc = Sm8750CmdDbVrm(&an_db,r[i].id,&addr[i]);
		if (an_p.rc || (addr[i] >> 16) != 4 || (addr[i] & 15u)) return 162;
		for (unsigned j=0;j<i;++j) if (addr[i] == addr[j]) return 163;
	}
	for (unsigned i=0;i<5;++i) {
		an_p.rail = i;
		if (!an_clocks_live() || !am_stream(0)) return 164;
		Sm8750RpmhCmd cmd[3] = {{addr[i]+8,7}, {addr[i],r[i].mv}, {addr[i]+4,1}};
		Sm8750RpmhResult result = {0};
		unsigned first = r[i].mv ? 0u : 2u;
		/* Shared SM8750 implementation owns the DRV2 lock and selects
		 * only an idle ACTIVE TCS. No sleep votes and no retry on error. */
		an_p.rc = Sm8750RpmhWriteActive(&drv,cmd+first,3-first,7u>>first,&result);
		an_p.step = result.step;
		an_p.tcs = result.tcs;
		if (an_p.rc) return 165+(int)i;
		an_p.mask |= 1u<<i;
		spin_us(100);
	}
	spin_us(1000);
	return 0;
}

static int
an_apid_valid(void)
{
	return an_p.apid<1024 && ((rd(an_p.core,0x2000+4*an_p.apid)>>8)&0xfffu)==0x7fdu &&
	    (rd(an_p.cfg,4*an_p.apid)&7u)==0;
}
static int
an_repeater_map(void)
{
	an_p.core=ml_io_map(0x0c400000ULL,0x3000);
	an_p.cfg=ml_io_map(0x0c42d000ULL,0x4000);
	if (!an_p.core || !an_p.cfg) return 170;
	unsigned n=rd(an_p.core,4)&0x7ffu;
	if ((rd(an_p.core,0)>>28)!=7u || n==0 || n>1024) return 171;
	for (unsigned i=0;i<n;++i) {
		if (((rd(an_p.core,0x2000+4*i)>>8)&0xfffu)!=0x7fdu ||
		    (rd(an_p.cfg,4*i)&7u)) continue;
		if (an_p.apid!=0xffffu) return 172;
		an_p.apid=i;
	}
	if (!an_apid_valid()) return 173;
	an_p.obs=ml_io_map(0x0c440000ULL+0x20ULL*an_p.apid,0x20);
	an_p.chan=ml_io_map(0x0c500000ULL+0x1000ULL*an_p.apid,0x20);
	return an_p.obs && an_p.chan ? 0 : 174;
}

static int
an_spmi(unsigned reg, uint32_t *val, unsigned write)
{
	if (reg!=0x46 && reg!=0xe8 && reg!=0xed && !(reg==8 && !write)) return 0;
	uintptr_t port = write ? an_p.chan : an_p.obs;
	const uint32_t tag=0x59395350u;
	if (!an_clocks_live() || !an_apid_valid()) return 0;
	for (unsigned t=0;t<2000;++t) {
		int prev=ml_set_interrupts_enabled(0);
		uint32_t freeword=0;
		if (!__atomic_compare_exchange_n(&piano_spmi_words,&freeword,tag,0,__ATOMIC_ACQUIRE,__ATOMIC_RELAXED)) {
			ml_set_interrupts_enabled(prev);
			spin_us(1);
			continue;
		}
		int ok=0;
		if (an_apid_valid() && !panic_once && !in_reset && !reset_once) {
			if (write) wr(port,0x10,*val&255u);
			wr(port,0,(write?0u:1u<<27)|(reg<<4));
			for (unsigned poll=0;poll<1000;++poll) {
				uint32_t st=rd(port,8);
				if (st&15u) {
					ok=(st&15u)==1u;
					if (ok && !write) *val=rd(port,0x18)&255u;
					break;
				}
				spin_us(1);
			}
		}
		uint32_t mine=tag;
		if (!__atomic_compare_exchange_n(&piano_spmi_words,&mine,0,0,__ATOMIC_RELEASE,__ATOMIC_RELAXED)) ok=0;
		ml_set_interrupts_enabled(prev);
		return ok;
	}
	return 0;
}
static int
an_bit(unsigned reg,uint32_t mask,uint32_t value,uint32_t *result)
{
	uint32_t a=0,b=0;
	if (!an_spmi(reg,&a,0) || !an_spmi(reg,&b,0) || a!=b) return 0;
	uint32_t next=(a&~mask)|(value&mask);
	if (next!=a && !an_spmi(reg,&next,1)) return 0;
	return an_spmi(reg,result,0) && (*result&mask)==(value&mask);
}
static int
an_repeater(void)
{
	/* The TB522FU DT contains no repeater tuning override. Preserve trim. */
	if (!an_bit(0x46,0x80,0x80,&an_p.en)) return 175;
	if (!an_bit(0xe8,0x40,0,&an_p.fe)) return 176;
	if (!an_bit(0xed,0x40,0,&an_p.fv)) return 177;
	for (unsigned i=0;i<100;++i) {
		if (!an_spmi(8,&an_p.st,0)) return 178;
		if (an_p.st&0x80u) return 0;
		spin_us(100);
	}
	return 179;
}
static int
an_m31_start(void)
{
	static const struct { uint16_t off; uint8_t mask, value; } prog[] = {
		{0x94,2,2}, {0x50,2,2}, {0x154,1,1}, {0xb8,1,1},
		/* 38.4 MHz reference, distinct from mock UTMI RCG's 19.2 MHz */
		{0x54,0x7d,0x69}, {0x16c,12,0}, {0x17c,15,7}, {0x168,7,0}, {0x15c,3,0},
		{0x64,0x0f,0x0f}, {0x3c,1,1}, {0x54,2,2}, {0x54,4,0},
		{0x50,2,0}, {0x64,8,0}, {0x94,2,0}
	};
	/* Only the cold worker that powered the dedicated USB domain,
	 * reset the idle core and confirmed device role may release this
	 * PHY reset. It may already be held after a cold power-up. */
	if (!(y9_owned & 32u) || !(an_actions & 16u) || an_dwc[1].mode != 2u ||
	    !an_clocks_live() || !am_stream(0)) return 181;
	const uint32_t b=rd(an_p.reset,0);
	if (b > 1u) return 182;
	spin_us(2);
	if (!an_clocks_live() || !am_stream(0) || rd(an_p.reset,0) != b ||
	    panic_once || reset_once || in_reset || deadline) return 182;
	if (!b) wr(an_p.reset,0,1u);
	if (rd(an_p.reset,0) != 1u) return 183;
	spin_us(120);
	/* A changed word or a lost gate forbids even the release write.
	 * Do not undo the change or issue another reset. */
	if (!an_clocks_live() || !am_stream(0) || rd(an_p.reset,0) != 1u ||
	    panic_once || reset_once || in_reset || deadline) return 183;
	wr(an_p.reset,0,0u);
	if (rd(an_p.reset,0) != 0u) return 183;
	spin_us(100);
	if (!an_clocks_live() || !am_stream(0) || rd(an_p.reset,0) != 0u) return 184;
	for (unsigned i=0;i<sizeof(prog)/sizeof(prog[0]);++i) {
		an_p.ix=i+1;
		if (!an_clocks_live()) return 184;
		uint32_t off=prog[i].off,mask=prog[i].mask,v=rd(an_p.m31,off);
		if (v==0xffffffffu) return 185;
		wr(an_p.m31,off,(v&~mask)|prog[i].value);
		if ((rd(an_p.m31,off)&mask)!=prog[i].value) return 186;
		if (i==1) spin_us(10);
	}
	spin_us(20);
	an_p.por=rd(an_p.m31,0x50);
	an_p.common=rd(an_p.m31,0x54);
	an_p.hs=rd(an_p.m31,0x64);
	an_p.ov=rd(an_p.m31,0x94);
	if ((an_p.por&2) || (an_p.ov&2) || (an_p.common&0x7fu)!=0x6bu ||
	    (an_p.hs&0xdu)!=5 || !(rd(an_p.m31,0x3c)&1)) return 187;
	return 0;
}
static int
tb522fu_usb_phy_start(void)
{
	an_p.started=1;
	an_p.apid=0xffffu;
	an_p.tcs=0xffffffffu;
	an_p.reset=ml_io_map(0x00112000ULL,4);
	an_p.m31=ml_io_map(0x088e3000ULL,0x29c);
	if (!an_p.reset || !an_p.m31) return 180;
	int err=an_repeater_map();
	if (!err) err=an_supply();
	if (!err) err=an_repeater();
	if (!err) err=an_m31_start();
	return err;
}
static void
an_phy_report(void)
{
	if (!an_p.started || in_reset || reset_once || panic_once) return;
	printf("Y9RAIL mask=%x rail=%u rc=%d step=%u tcs=%x\n",
	    an_p.mask,an_p.rail,an_p.rc,an_p.step,an_p.tcs);
	printf("Y9PHY apid=%x st=%x en=%x fe=%x fv=%x ix=%u por=%x common=%x hs=%x ov=%x\n",
	    an_p.apid,an_p.st,an_p.en,an_p.fe,an_p.fv,an_p.ix,an_p.por,an_p.common,an_p.hs,an_p.ov);
}

static void
y9_recover(unsigned elapsed)
{
	if (!hw_err || y9_attempted || elapsed < 8u || !y9_safe()) return;
	int late = mj_usb.step == 2 && mj_usb.guard == 3;
	if (mj_usb.step != 12 && !late) return;
	const int inherited = mj_handoff();
	/* A late firmware mapping can arrive after the first live clock check.
	 * Never turn a failed live handoff into an active cold attempt. */
	if (late && !inherited) { y9_attempted = 1; return; }
	if (late) mj_usb.guard = 0;
	y9_attempted = 1;
	y9_result = (unsigned)an_c12((unsigned)inherited);
	if (!in_reset && !panic_once && !reset_once) an_sample(1);
	if (y9_result) {
		if (ar8.mode == A8_PLAN) {
			ar8.mode = A8_FAILED;
			ap_log.action = AP_CHANGED;
		}
		mj_usb.step = y9_result;
		mj_usb.before = y9_before;
		mj_usb.after = y9_after;
		return;
	}
	if (!y9_safe() || !an_clocks_live() || !am_stream(0)) {
		mj_usb.step = y9_result = 148;
		return;
	}
	mj_usb.before = mj_usb.after = 0;
	am_bound = 1;
	y9_late_init = 1;
	hw_err = hw_init();
	y9_late_init = 0;
	y9_result = mj_usb.step;
	if (!hw_err && !mj_usb.blocked && !in_reset && !panic_once) {
		active = 1;
		ring_puts("Y9NCM: USB initialized, awaiting link\r\n");
	}
}

/* The USB worker is the only reader and writer of the cached boot rows.
 * Keep both snapshots for the 120 s report, without resampling any MMIO. */
static unsigned ap_printed;
static void
ap_report(unsigned replay)
{
	unsigned bit = 1u << replay;
	if (!an_report || (ap_printed & bit) || in_reset || reset_once || panic_once) return;
	ap_printed |= bit;
	printf("Y9SMMU matches=%u slot=%u bank=%u smr=%x s2cr=%x action=%u\n",
	    ap_log.matches, ap_log.slot, ap_log.bank, ap_log.smr, ap_log.s2cr, ap_log.action);
	printf("Y9SMMU2 g=%u b=%u s2=%u val=%u free=%u f0=%x/%x\n",
	    ap_log.groups, ap_log.banks, ap_log.stage2, ap_log.valid_cnt, ap_log.free_cnt,
	    ap_log.free_smr, ap_log.free_s2cr);
	printf("Y9AR8 h=%u pre=%u/%u now=%u ufs=%u drift=%u pending=%u fault=%u inherited=%u act=%x raw=%u\n",
	    ar8_boot.valid, ar8_boot.pristine, ar8_boot.covers, ar8.pristine, ar8.ufs,
	    ar8_boot.geometry_changed, ar8.pending_sid | ar8_boot.staged, (ar8.g.cr0 >> 10) & 1u,
	    ar8.inherited, an_actions, ar8.g.id0 & 255u);
	an_print();
	an_phy_report();
}

/* Run from the thread, never from the console, panic path or a USB callback.
 * Scan the fixed process names only once display submissions have started. */
static void
y9_tick(unsigned elapsed)
{
	if (in_reset || reset_once || panic_once || deadline || !mj_usb.assist) return;
	unsigned copies = __atomic_load_n(&native_legacy_swapstat[7], __ATOMIC_RELAXED);
	unsigned flips = __atomic_load_n(&native_legacy_swapstat[9], __ATOMIC_RELAXED);
	if (elapsed >= 8u && (copies || flips)) {
		unsigned mask = tb522fu_desktop_running() & 7u;
		if ((y9_desktop & 1u) && !(mask & 1u)) ++y9_drops;
		y9_desktop = mask;
		y9_seen |= mask;
	}
	if (!trylock(&dev_lock)) return;
	y9_recover(elapsed);
	unsigned step = mj_usb.step, guard = mj_usb.guard, live = active;
	unlock(&dev_lock);
	ap_report(0);
	if (elapsed <= 600 || live) {
		printf("Y9LINK n=%u t=%u s=%u guard=%u wake=%u en=%x left=%x live=%u ui=%u seen=%u drops=%u copies=%u flips=%u\n",
		    ++y9_seq, elapsed, step, guard, y9_attempted, y9_owned, y9_after, live,
		    y9_desktop, y9_seen, y9_drops, copies, flips);
	}
}

/* Caller holds dev_lock. */
static void
pump(unsigned budget)
{
    if (!active || panic_once || in_reset || reset_once) return;
    int n = dwc3_poll(dev(), budget);
    if (n < 0 || mj_usb.blocked) {
        active = 0;
        mj_usb.rc = n < 0 ? n : -1;
        tb522fu_ncm_link(false);
    }
}

static void __attribute__((noreturn))
reset_to_fastboot(const char *why, int owned)
{
	(void)ml_set_interrupts_enabled(FALSE);
	ring_puts("\r\nELDEN RESET fastboot: ");
	ring_puts(why);
	ring_puts("\r\n");
	(void)owned; /* No raw serial drain on a network function. */
	(void)smc4(ELDEN_PSCI_RESET2, ELDEN_RESET_BOOTLOADER, 2, NULL);
	(void)smc4(ELDEN_PSCI_RESET, 0, 0, NULL);
	for (;;) {
		__asm__ volatile ("wfe");
	}
}

/* Pet only an enabled, unexpired watchdog the firmware armed. */
static void
pet_due(void)
{
	uint64_t now = ticks(), ctl = 0;
	if (keepalive && now >= next_pet) {
		next_pet = now + 5 * freq;
		if (smc4(ELDEN_VDOG_STATUS, 0, 0, &ctl) == 0 && (ctl & 1) && !((ctl >> 31) & 1)) {
			(void)smc4(ELDEN_VDOG_PET, 0, 0, NULL);
		}
	}
}

/* Deadline and keepalive; safe from any context. */
static void
tick(void)
{
	uint64_t now = ticks();
	if (in_reset) {
		return;
	}
	if (deadline && now >= deadline) {
		if (__atomic_exchange_n(&reset_once, 1, __ATOMIC_ACQ_REL) == 0) {
			int owned = 0;
			in_reset = 1;
			for (unsigned i = 0; i < 1000 && !(owned = trylock(&dev_lock)); i++) {
				spin_us(100);
			}
			reset_to_fastboot("autoreset deadline", owned);
		}
		return;
	}
	pet_due();
}

void
tb322fc_usb_putc(char c)
{
	fb_putc(c);
	if (!capture) {
		return;
	}
	ring_put((uint8_t)c);
	if (c != '\n' || panic_once || pmap_in_ppl()) {
		return;
	}
	tick();
}

void
tb322fc_usb_early_init(void)
{
	uint32_t on = 0, seconds = 0, v = 0;
	uint64_t ctl = 0;
	const char *err;
	char msg[192];
	fb_init();
	__asm__ volatile ("mrs %0, cntfrq_el0" : "=r"(freq));
	if (!PE_parse_boot_argn("tb322fc-usb-early", &on, sizeof(on)) || on != 1 || !freq) {
		return;
	}
	if (PE_parse_boot_argn("autoreset", &seconds, sizeof(seconds)) && seconds >= 15 && seconds <= 86400) {
		deadline = ticks() + (uint64_t)seconds * freq;
	}
	panic_armed = PE_parse_boot_argn("tb322fc-panic-fastboot", &v, sizeof(v)) && v == 1;
	/* Opt in only from a bound Y900 profile. Respect the original explicit
	 * fastboot diagnostics and watchdog deadline if either was requested. */
	v = 0;
	panic_selector = PE_parse_boot_argn("tb522fu-panic-selector", &v, sizeof(v)) &&
	    v == 1 && !panic_armed && !deadline;
	v = 0;
	/* Keepalive pets the firmware handoff watchdog when tb322fc-wdog-keepalive=1 is set;
	 * when autoreset=<s> is also present, deadline still bounds the run. */
	keepalive = PE_parse_boot_argn("tb322fc-wdog-keepalive", &v, sizeof(v)) && v == 1 &&
	    smc4(ELDEN_VDOG_STATUS, 0, 0, &ctl) == 0 && (ctl & 1);
	(void)PE_parse_boot_argn("tb322fc-usb-panic-wait", &panic_wait, sizeof(panic_wait));
	if (panic_wait > 120) {
		panic_wait = 120;
	}
	capture = 1;
	ring_puts("ELDEN_USB: early console from arm_init\r\n");
	fb_puts_panic("TB322FC XNU 12377.121.6 EARLY CONSOLE (arm_init)\n");
	v = 0;
	mj_usb.assist = PE_parse_boot_argn("mjuc", &v, sizeof(v)) && v == 1;
	v = 0;
	ar13_grant = mj_usb.assist && PE_parse_boot_argn("y9u13", &v, sizeof(v)) && v == 1;
	err = hw_init();
	hw_err = err;
	if (mj_usb.assist) {
		snprintf(msg, sizeof(msg),
		    "Y9USB s=%u rc=%d guard=%u g=%x c=%x miss=%x/%x\n",
		    mj_usb.step, mj_usb.rc, mj_usb.guard, mj_usb.g0, mj_usb.c0,
		    mj_usb.before, mj_usb.after);
		fb_puts_panic(msg);
		ring_puts(msg);
	}
	if (err) {
		ring_puts("ELDEN_USB: unavailable: ");
		ring_puts(err);
		ring_puts("\r\n");
		snprintf(msg, sizeof(msg), "USB hw_init FAILED: %s\n", err);
		fb_puts_panic(msg);
	} else {
		active = 1;
		ring_puts("Y9NCM: USB initialized, awaiting link\r\n");
		snprintf(msg, sizeof(msg), "USB NCM ready (dma_phys=0x%llx, panic_fb=%u, selector=%u, wait=%us)\n",
		    (unsigned long long)dma_phys, panic_armed, panic_selector,
            (panic_selector && panic_wait < 45u) ? 45u : (panic_wait > 8u ? panic_wait : 8u));
		fb_puts_panic(msg);
	}
	ring_puts(deadline ? "ELDEN_USB: autoreset armed\r\n" : "ELDEN_USB: no autoreset\r\n");
	ring_puts(keepalive ? "ELDEN_USB: Gunyah watchdog keepalive on\r\n" : "ELDEN_USB: watchdog keepalive off\r\n");
	tick();
}

/* Small, bounded reports for persistent logs when early messages scroll
 * off. Never take new MMIO samples if the controller failed to start. */
static void
mj_report(unsigned age)
{
	if (age == 120u) ap_report(1);
	struct dwc3_snapshot s;
	memset(&s, 0, sizeof(s));
	if (active) {
		if (!trylock(&dev_lock)) {
			return;
		}
		dwc3_snapshot(dev(), &s);
		unlock(&dev_lock);
	}
	/* Fixed-width integer arguments can also be decoded in persisted kernel logs. */
	printf("Y9USB t=%u s=%u rc=%d guard=%u g=%x c=%x before=%x after=%x blocked=%u\n",
	    age, mj_usb.step, mj_usb.rc, mj_usb.guard, mj_usb.g0, mj_usb.c0,
	    mj_usb.before, mj_usb.after, mj_usb.blocked);
	printf("Y9USB t=%u active=%u ev=%u cfg=%u dtr=%u failed=%d\n",
	    age, (unsigned)active, s.events, s.configured, s.dtr, (int)s.failed);
}

static void __attribute__((noreturn))
worker(void *arg, wait_result_t wr_)
{
	/* RX is deferred to the network worker below. */
	static const unsigned reports[] = { 4, 120, 200 };
	unsigned next = 0, next_link = 8;
	uint64_t start = ticks();
	(void)arg; (void)wr_;
	thread_bind(master_processor);
	thread_block(THREAD_CONTINUE_NULL);    /* migrate to the boot CPU */
	thread_running = 1;
	printf("ELDEN_USB: poll thread running\n");
	for (;;) {
		if (trylock(&dev_lock)) {
			pump(64);
			unlock(&dev_lock);
		}
        if (!in_reset && !panic_once && !reset_once)
            tb522fu_ncm_service(y9_seen != 0u);
        tick();
        if (mj_usb.assist && freq && ticks() - start >= freq * next_link) {
			uint64_t seconds = (ticks() - start) / freq;
			if (seconds < UINT32_MAX - 30u) {
				y9_tick((unsigned)seconds);
                tb522fu_ncm_report((unsigned)seconds);
				next_link = (unsigned)seconds + (seconds < 600 || active ? 8u : 30u);
			}
		}
		if (mj_usb.assist && next < sizeof(reports) / sizeof(reports[0]) &&
		    ticks() - start >= freq * reports[next]) {
			mj_report(reports[next++]);
		}
		unsigned delay = mj_usb.assist && !active && hw_err && !mj_usb.started_io &&
		    !mj_usb.blocked && !deadline && !panic_once && !in_reset ? 20u : 1u;
		assert_wait_timeout((event_t)(uintptr_t)&thread_running, THREAD_UNINT, delay, NSEC_PER_MSEC);
		thread_block(THREAD_CONTINUE_NULL);
	}
}


extern int (*PE_halt_restart)(unsigned int type);
#define TB322FC_PE_HALT_CPU    0
#define TB322FC_PE_RESTART_CPU 1
#define MOJITO_PSCI_SYSTEM_OFF 0x84000008ULL

static int
tb322fc_halt_restart(unsigned int type)
{
	if (type != TB322FC_PE_HALT_CPU && type != TB322FC_PE_RESTART_CPU) {
		return -1;
	}
	/* A normal reboot goes to the platform's boot selector. Never set a
	 * bootloader reason here. Panic and explicit diagnostic timeouts have
	 * independent reset paths. The platform may reject the PSCI request. */
	if (__atomic_exchange_n(&in_reset, 1, __ATOMIC_ACQ_REL)) return -1;
	int owned = 0;
	if (capture) {
		for (unsigned i = 0; i < 1000 && !(owned = trylock(&dev_lock)); i++) {
			spin_us(100);
		}
	}
	const int irq = ml_set_interrupts_enabled(FALSE);
	const uint64_t fn = type == TB322FC_PE_HALT_CPU ? MOJITO_PSCI_SYSTEM_OFF : ELDEN_PSCI_RESET;
	(void)smc4(fn, 0, 0, NULL);
	/* Success cannot return. Restore only the state acquired by this call. */
	if (owned) unlock(&dev_lock);
	if (!panic_once && !reset_once) __atomic_store_n(&in_reset, 0, __ATOMIC_RELEASE);
	(void)ml_set_interrupts_enabled(irq);
	return -1;
}

void
tb322fc_usb_thread_start(void)
{
	thread_t t = THREAD_NULL;
	if (PE_halt_restart == NULL) {
		PE_halt_restart = tb322fc_halt_restart;
	}
	if (!capture) {
		return;
	}
	printf("ELDEN_USB: %s%s; autoreset %s; panic-fastboot %u; panic-selector %u; keepalive %u\n",
	    hw_err ? "unavailable: " : "NCM gadget active", hw_err ? hw_err : "",
	    deadline ? "armed" : "off", panic_armed, panic_selector, keepalive);
	if (kernel_thread_start(worker, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	} else {
		ring_puts("ELDEN_USB: poll thread not started\r\n");
	}
}

#include "tb322fc_panic_diag.h"

/* Called from panic_spin_forever() and kdp_machine_reboot_type(); other CPUs halted. */
void
tb322fc_usb_panic(void)
{
	if (__atomic_exchange_n(&panic_once, 1, __ATOMIC_ACQ_REL)) {
		return;
	}
	(void)ml_set_interrupts_enabled(FALSE);
	tb322fc_diag_draw();
	if (!capture || !(panic_armed || panic_selector || deadline)) {
		return;
	}
	in_reset = 1;
	for (unsigned i = 0; i < 1000 && !trylock(&dev_lock); i++) {
		spin_us(100);    /* a halted CPU may hold it; take over after 100 ms */
	}
    /* Keep the display visible. No polling a DMA owner from a panic. */
    uint32_t hold = panic_wait > 8 ? panic_wait : 8;
    if (panic_selector && hold < 45u) hold = 45u;
    for (unsigned i = 0; i < hold; i++) {
        pet_due();
        spin_us(1000000);
    }
	/* SYSTEM_RESET returns only on failure. No slot/GPT changes, filesystem
	 * writes or automatic reinstall. A rejected call falls back to the old
	 * diagnostic reset path. A held user key can still select the menu. */
	if (panic_selector) (void)smc4(ELDEN_PSCI_RESET, 0, 0, NULL);
	(void)smc4(ELDEN_PSCI_RESET2, ELDEN_RESET_BOOTLOADER, 2, NULL);
	(void)smc4(ELDEN_PSCI_RESET, 0, 0, NULL);
}
