/* SPDX-License-Identifier: MIT AND BSD-2-Clause-Patent
 * Base driver derived from Asahi Linux m1n1 v1.4.17 usb_dwc3.c, see LICENSE.m1n1.
 * NCM portions adapted from PianoDwc3, Copyright (c) 2026, Leo Zhang.
 * All rights reserved. See LICENSE.PianoDwc3 for terms and disclaimer.
 * One USB 2.0 CDC-NCM function only. No serial channel or vendor commands.
 */
#include "Dwc3.h"
#include "Dwc3Regs.h"
#include <stdbool.h>

extern void tb522fu_ncm_link(bool up);
extern bool tb522fu_ncm_rx(const uint8_t *p, unsigned n);
extern unsigned tb522fu_ncm_next(uint8_t *dst, unsigned room);

#define NCM_LIMIT 4096u
#define NCM_SEGS 32u
#define NCM_MIN 14u
#define NCM_MAX 1514u
#define NCM_NTH 0x484d434eu
#define NCM_NDP 0x304d434eu
#define NCM_IDLE 0x0bu   /* EP0 both ways + notification */
#define NCM_ON   0x3bu   /* and EP2 bulk OUT / IN */
enum ncm_pending { P_NONE, P_ALT, P_SIZE, P_FILTER, P_CONFIG };

#define EP_COUNT 6u
#define EP_NOTIFY 3u
#define EP_OUT 4u
#define EP_IN 5u
#define EVENT_BYTES 4096u
#define TRB_OFFSET 4096u
#define BUFFER_OFFSET 8192u
#define EP_BUFFER_BYTES 4096u
#define COMMAND_POLLS 10000u
#define CONFIG_ACTION_MODIFY (2u << 30)

enum control_state {
    CTRL_SETUP, CTRL_IN_WAIT, CTRL_IN_ACTIVE, CTRL_OUT_WAIT, CTRL_OUT_ACTIVE,
    CTRL_STATUS_IN_WAIT, CTRL_STATUS_IN_ACTIVE, CTRL_STATUS_OUT_WAIT,
    CTRL_STATUS_OUT_ACTIVE, CTRL_SETUP_PENDING
};

enum stop_state { STOP_IDLE, STOP_PENDING, STOP_COMPLETE };

struct dwc3 {
    struct dwc3_platform io;
    uint8_t *dma_cpu;
    uint64_t dma_device;
    uint32_t event_offset, tx_used, in_length, out_length;
    uint32_t rx_generation, in_max, tx_frames, rx_frames, bad_ntbs;
    uint64_t rx_overflow;
    uint16_t seq, filter, new_value;
    uint8_t pending, notify;
    uint32_t packet_size;
    uint32_t resource[EP_COUNT];
    uint8_t active[EP_COUNT];
    uint8_t control_reply[256], mac_string[26];
    uint16_t control_length;
    uint8_t control_state, control_three_stage, configured, dtr;
    uint8_t zlp_pending, running, initialized, full_speed, usb31, stop_state;
    int failed;
    uint32_t events, commands, last_event;
    uint8_t device_descriptor[18], manufacturer[64], product[64], serial[64];
};

_Static_assert(sizeof(struct dwc3) <= DWC3_CONTEXT_BYTES,
               "DWC3 context exceeds the public storage budget");
static const uint8_t device_descriptor[] = {
    18, 1, 0, 2, 0xef, 2, 1, 64, 0, 0, 0, 0,
    0, 1, 1, 2, 3, 1
};
static const uint8_t qualifier[] = {10, 6, 0, 2, 0xef, 2, 1, 64, 1, 0};
static const uint8_t host_mac[] = {2, 0x59, 0x39, 0x4e, 0x43, 2};
#define CONFIG_BYTES(mpslo, mpshi, dtype, interval) \
    9, dtype, 94, 0, 2, 1, 0, 0x80, 50, \
    8, 0x0b, 0, 2, 2, 0x0d, 0, 0, \
    9, 4, 0, 0, 1, 2, 0x0d, 0, 0, \
    5, 0x24, 0, 0x20, 1, \
    5, 0x24, 6, 0, 1, \
    13, 0x24, 0x0f, 4, 0, 0, 0, 0, 0xea, 5, 0, 0, 0, \
    6, 0x24, 0x1a, 0, 1, 1, \
    7, 5, 0x81, 3, 16, 0, interval, \
    9, 4, 1, 0, 0, 0x0a, 0, 1, 0, \
    9, 4, 1, 1, 2, 0x0a, 0, 1, 0, \
    7, 5, 0x02, 2, mpslo, mpshi, 0, \
    7, 5, 0x82, 2, mpslo, mpshi, 0
static const uint8_t config_hs[] = {CONFIG_BYTES(0, 2, 2, 9)};
static const uint8_t config_fs[] = {CONFIG_BYTES(64, 0, 2, 32)};
static const uint8_t other_hs[] = {CONFIG_BYTES(0, 2, 7, 9)};
static const uint8_t other_fs[] = {CONFIG_BYTES(64, 0, 7, 32)};
_Static_assert(sizeof(config_hs) == 94 && sizeof(config_fs) == 94, "NCM descriptors");
_Static_assert(BUFFER_OFFSET + EP_COUNT * EP_BUFFER_BYTES <= DWC3_DMA_BYTES &&
               NCM_LIMIT == EP_BUFFER_BYTES, "NCM DMA geometry");
static const uint8_t language[] = {4, 3, 9, 4};
/* Per-instance fixed storage; identity does not retain caller pointers. */
static size_t identity_chars(const char *text)
{
    size_t n;
    if (!text) return 0;
    for (n = 0; n < 32u; ++n) {
        unsigned char c = (unsigned char)text[n];
        if (!c) return n;
        if (c < 32u || c > 126u) return 0;
    }
    return 0;
}
static void string_descriptor(uint8_t *out, const char *text, size_t chars)
{
    size_t i;
    out[0] = (uint8_t)(2 + 2 * chars); out[1] = 3;
    for (i = 0; i < chars; ++i) {
        out[2 + 2 * i] = (uint8_t)text[i]; out[3 + 2 * i] = 0;
    }
}

static void zero(void *p, size_t n)
{
    uint8_t *d = p;
    while (n--) *d++ = 0;
}
static void copy(void *to, const void *from, size_t n)
{
    uint8_t *d = to;
    const uint8_t *s = from;
    while (n--) *d++ = *s++;
}
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t rd(struct dwc3 *d, uint32_t r) { return d->io.read32(d->io.cookie, r); }
static void wr(struct dwc3 *d, uint32_t r, uint32_t v) { d->io.write32(d->io.cookie, r, v); }

static void ack_events(struct dwc3 *d, unsigned index)
{
    uint32_t reg = DWC3_GEVNTCOUNT(index);
    uint32_t pending = rd(d, reg) & DWC3_GEVNTCOUNT_MASK;
    if (pending) wr(d, reg, pending);
}

static void detach_event_buffer(struct dwc3 *d, unsigned index)
{
    wr(d, DWC3_GEVNTSIZ(index), DWC3_GEVNTSIZ_INTMASK);
    ack_events(d, index);
    wr(d, DWC3_GEVNTADRLO(index), 0);
    wr(d, DWC3_GEVNTADRHI(index), 0);
}

static void trace(struct dwc3 *d, enum dwc3_trace e, uint32_t a, uint32_t b)
{
    if (d->io.trace) d->io.trace(d->io.cookie, e, a, b);
}
static void sync(struct dwc3 *d, void *p, size_t n, enum dwc3_sync_direction dir)
{
    d->io.dma_sync(d->io.cookie, p, n, dir);
    d->io.barrier(d->io.cookie);
}
static uint8_t *buffer(struct dwc3 *d, unsigned ep)
{
    return d->dma_cpu + BUFFER_OFFSET + ep * EP_BUFFER_BYTES;
}
static struct dwc3_trb *trb(struct dwc3 *d, unsigned ep)
{
    return (struct dwc3_trb *)(void *)(d->dma_cpu + TRB_OFFSET + ep * 64u);
}
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)le16(p) | ((uint32_t)le16(p + 2) << 16);
}
static void put16(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }
static uint32_t align4(uint32_t n) { return (n + 3u) & ~3u; }

static void ncm_down(struct dwc3 *d)
{
    const bool up = d->dtr != 0;
    d->pending = P_NONE;
    d->dtr = d->notify = d->zlp_pending = 0;
    d->seq = d->filter = 0;
    d->in_max = NCM_LIMIT;
    d->in_length = d->out_length = d->tx_used = 0;
    d->rx_generation++;
    if (up) tb522fu_ncm_link(false);
}

/* No FIFO programming. Accept only non-overlapping active TX FIFO ranges
 * capable of one packet each. Use the existing USB31 depth field mask.
 * On single-port RAM, the shared RX extent must also be disjoint. */
static bool fifos_ok(struct dwc3 *d)
{
    const unsigned width = DWC3_MDWIDTH(rd(d, DWC3_GHWPARAMS0));
    const unsigned bytes = width / 8;
    const bool shared = !!(rd(d, DWC3_GHWPARAMS1) & (1u << 23));
    const uint32_t words = shared ? rd(d, DWC3_GHWPARAMS6) >> 16 :
                                    rd(d, DWC3_GHWPARAMS7) & 65535u;
    uint32_t first[4], last[4];
    static const unsigned sizes[4] = {64, 16, 512, 0};
    if (width < 32 || (width & (width - 1)) || !words || words == 65535u) return false;
    for (unsigned i = 0; i < (shared ? 4u : 3u); ++i) {
        const uint32_t raw = rd(d, i == 3 ? DWC3_GRXFIFOSIZ(0) : DWC3_GTXFIFOSIZ(i));
        const uint32_t depth = raw & (d->usb31 && i != 3 ? 0x7fffu : 0xffffu);
        first[i] = raw >> 16;
        last[i] = first[i] + depth;
        if (depth < (sizes[i] + bytes - 1u) / bytes + 2u || last[i] > words) return false;
        for (unsigned j = 0; j < i; ++j)
            if (first[i] < last[j] && first[j] < last[i]) return false;
    }
    return true;
}

/* Validate every table and frame before publishing even the first one.
 * Entries point into the current NTB. No metadata or payload aliasing.
 * A USB short packet may delimit an NTB whose block length is zero. */
struct ncm_span { uint16_t at, len; };
static bool overlaps(const struct ncm_span *a, unsigned n, unsigned at, unsigned len)
{
    for (unsigned i = 0; i < n; ++i)
        if (a[i].at < at + len && at < (unsigned)a[i].at + a[i].len) return true;
    return false;
}
static bool ncm_parse(struct dwc3 *d, const uint8_t *b, uint32_t got)
{
    struct ncm_span frames[NCM_SEGS], ndps[8];
    unsigned nf = 0, pos = 0;
    if (got > NCM_LIMIT) return false;
    while (pos < got) {
        const uint8_t *h = b + pos;
        unsigned nd = 0, old = nf;
        if (got - pos < 12 || get32(h) != NCM_NTH || le16(h + 4) != 12) return false;
        unsigned block = le16(h + 8), off = le16(h + 10);
        if (!block) block = got - pos;
        if (block > got - pos || !off) return false;
        while (off) {
            if (nd >= 8 || off < 12 || off % 4 || off + 16 > block) return false;
            const uint8_t *q = h + off;
            unsigned len = le16(q + 4);
            if (get32(q) != NCM_NDP || len < 16 || len % 4 || off + len > block ||
                overlaps(ndps, nd, off, len) || overlaps(frames, nf, pos + off, len)) return false;
            ndps[nd++] = (struct ncm_span){(uint16_t)off, (uint16_t)len};
            bool terminated = false;
            for (unsigned k = 8; k < len; k += 4) {
                unsigned at = le16(q + k), sz = le16(q + k + 2);
                if (!at && !sz) { terminated = true; continue; }
                if (terminated || nf >= NCM_SEGS || at < 12 || at + sz > block ||
                    sz < NCM_MIN || sz > NCM_MAX || overlaps(ndps, nd, at, sz) ||
                    overlaps(frames, nf, pos + at, sz)) return false;
                frames[nf++] = (struct ncm_span){(uint16_t)(pos + at), (uint16_t)sz};
            }
            if (!terminated) return false;
            off = le16(q + 6);
        }
        if (nf == old) return false;
        pos += block;
        if (pos < got && (got - pos < 4 || get32(b + pos) != NCM_NTH)) {
            while (pos < got) if (b[pos++]) return false;
        }
    }
    for (unsigned i = 0; i < nf; ++i) {
        if (tb522fu_ncm_rx(b + frames[i].at, frames[i].len)) d->rx_frames++;
        else d->rx_overflow++;
    }
    return true;
}

/* Pull only complete Ethernet frames. Caller retains its head on no fit.
 * Reserved NDP space includes one terminating zero entry. */
static int ncm_build(struct dwc3 *d, uint8_t *b)
{
    struct ncm_span frames[NCM_SEGS];
    unsigned end = 12, nf = 0;
    while (nf < NCM_SEGS) {
        unsigned reserve = 12 + 4 * (nf + 1);
        const unsigned cap = d->in_max & ~3u;
        if (end + reserve + NCM_MIN > cap) break;
        unsigned room = cap - end - reserve;
        if (room > NCM_MAX) room = NCM_MAX;
        unsigned n = tb522fu_ncm_next(b + end, room);
        if (!n) break;
        if (n < NCM_MIN || n > room) return -8;
        frames[nf++] = (struct ncm_span){(uint16_t)end, (uint16_t)n};
        end += n;
        while (end != align4(end)) b[end++] = 0;
    }
    if (!nf) return 0;
    uint8_t *q = b + end;
    unsigned len = 12 + 4 * nf;
    put32(q, NCM_NDP); put16(q + 4, len); put16(q + 6, 0);
    for (unsigned i = 0; i < nf; ++i) {
        put16(q + 8 + 4*i, frames[i].at); put16(q + 10 + 4*i, frames[i].len);
    }
    put32(q + len - 4, 0);
    put32(b, NCM_NTH); put16(b + 4, 12); put16(b + 6, d->seq++);
    put16(b + 8, end + len); put16(b + 10, end);
    d->tx_used = nf;
    return (int)(end + len);
}
static int wait_mask(struct dwc3 *d, uint32_t reg, uint32_t mask, uint32_t want)
{
    unsigned i;
    for (i = 0; i < COMMAND_POLLS; i++) {
        if ((rd(d, reg) & mask) == want) return 0;
        d->io.delay_us(d->io.cookie, 1);
    }
    trace(d, DWC3_TRACE_TIMEOUT, reg, rd(d, reg));
    return -3;
}
/* DWC_usb31 needs a much longer reset budget than an endpoint command.
 * See PianoDwc3/Dwc3Gadget.h softReset and the DWC3 programming model. */
static int wake_for_reset(struct dwc3 *d)
{
    uint32_t u2 = rd(d, DWC3_GUSB2PHYCFG(0)), u3 = rd(d, DWC3_GUSB3PIPECTL(0));
    const uint32_t s2 = DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8);
    if ((u2 & DWC3_GUSB2PHYCFG_PHYSOFTRST) || (u3 & DWC3_GUSB3PIPECTL_PHYSOFTRST)) return -11;
    if (u2 & s2) wr(d, DWC3_GUSB2PHYCFG(0), u2 & ~s2);
    if (u3 & DWC3_GUSB3PIPECTL_SUSPHY)
        wr(d, DWC3_GUSB3PIPECTL(0), u3 & ~DWC3_GUSB3PIPECTL_SUSPHY);
    if ((rd(d, DWC3_GUSB2PHYCFG(0)) & (s2 | DWC3_GUSB2PHYCFG_PHYSOFTRST)) ||
        (rd(d, DWC3_GUSB3PIPECTL(0)) & (DWC3_GUSB3PIPECTL_SUSPHY | DWC3_GUSB3PIPECTL_PHYSOFTRST))) return -11;
    return 0;
}
static int device_reset(struct dwc3 *d)
{
    const unsigned limit = d->usb31 ? 200000u : 100000u;
    const unsigned step = d->usb31 ? 20000u : 10u;
    if (wake_for_reset(d)) return -11;
    d->io.delay_us(d->io.cookie, 1000);
    uint32_t ctl = rd(d, DWC3_DCTL);
    if ((ctl & 0xe0000000u) || !(rd(d, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT)) return -12;
    wr(d, DWC3_DCTL, (ctl & ~(DWC3_DCTL_RUN_STOP | DWC3_DCTL_ULSTCHNGREQ_MASK)) |
        DWC3_DCTL_CSFTRST);
    for (unsigned t = 0; ; t += step) {
        uint32_t value = rd(d, DWC3_DCTL);
        if (!(value & DWC3_DCTL_CSFTRST)) break;
        if (value == UINT32_MAX || t >= limit) {
            trace(d, DWC3_TRACE_TIMEOUT, DWC3_DCTL, value);
            return -3;
        }
        d->io.delay_us(d->io.cookie, step);
    }
    if (d->usb31) d->io.delay_us(d->io.cookie, 50000);
    if (wake_for_reset(d)) return -11;
    for (unsigned n = 0; rd(d, DWC3_DSTS) & DWC3_DSTS_DCNRD; ++n) {
        if (n == 1000) return -13;
        d->io.delay_us(d->io.cookie, 100);
    }
    if ((rd(d, DWC3_DCTL) & 0xe0000000u) || !(rd(d, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT))
        return -12;
    return 0;
}
static int ep_command(struct dwc3 *d, unsigned ep, uint32_t cmd,
                      uint32_t p0, uint32_t p1, uint32_t p2)
{
    uint32_t result;
    uint32_t phy = rd(d, DWC3_GUSB2PHYCFG(0));
    uint32_t suspend = DWC3_GUSB2PHYCFG_SUSPHY | (1u << 8); /* ENBLSLPM */
    int ret = 0;
    d->commands++;
    /* DWC_usb31 1.90a guide 3.2.2, also Linux dwc3_send_gadget_ep_cmd:
     * HS/FS endpoint commands require both PHY suspend controls disabled. */
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy & ~suspend);
    wr(d, DWC3_DEPCMDPAR0(ep), p0);
    wr(d, DWC3_DEPCMDPAR1(ep), p1);
    wr(d, DWC3_DEPCMDPAR2(ep), p2);
    wr(d, DWC3_DEPCMD(ep), cmd | DWC3_DEPCMD_CMDACT);
    /* USB31 cannot use CMDACT polling to guarantee ENDTRANSFER completion.
     * The documented no-IOC sequence waits 1ms before buffer reuse. */
    if (d->usb31 && (cmd & 15u) == DWC3_DEPCMD_ENDTRANSFER) {
        d->io.delay_us(d->io.cookie, 1000);
        goto out;
    }
    if (wait_mask(d, DWC3_DEPCMD(ep), DWC3_DEPCMD_CMDACT, 0)) { ret = -3; goto out; }
    result = rd(d, DWC3_DEPCMD(ep));
    /* Command status is a four-bit field, unlike the old m1n1 header. */
    if ((result >> 12) & 15u) {
        trace(d, DWC3_TRACE_COMMAND, (ep << 16) | cmd, result);
        ret = -4; goto out;
    }
    if ((cmd & 15u) == DWC3_DEPCMD_STARTTRANSFER)
        d->resource[ep] = DWC3_DEPCMD_GET_RSC_IDX(result);
out:
    if (phy & suspend) wr(d, DWC3_GUSB2PHYCFG(0), phy);
    return ret;
}
static int end_transfer(struct dwc3 *d, unsigned ep)
{
    if (!d->active[ep]) return 0;
    if (ep_command(d, ep, DWC3_DEPCMD_ENDTRANSFER | DWC3_DEPCMD_HIPRI_FORCERM |
                   DWC3_DEPCMD_PARAM(d->resource[ep]), 0, 0, 0)) return -4;
    d->active[ep] = 0;
    if (ep == EP_OUT) d->out_length = 0;
    return 0;
}
static int end_noncontrol(struct dwc3 *d)
{
    unsigned ep;
    for (ep = EP_NOTIFY; ep < EP_COUNT; ep++) if (end_transfer(d, ep)) return -4;
    d->zlp_pending = 0;
    return 0;
}
static int configure_ep(struct dwc3 *d, unsigned ep, unsigned type,
                        unsigned packet, int modify)
{
    uint32_t p0 = DWC3_DEPCFG_EP_TYPE(type) | DWC3_DEPCFG_MAX_PACKET_SIZE(packet);
    uint32_t p1 = DWC3_DEPCFG_XFER_COMPLETE_EN | DWC3_DEPCFG_XFER_NOT_READY_EN |
                  DWC3_DEPCFG_EP_NUMBER(ep);
    /* FIFO number is the USB IN endpoint number, not physical endpoint index. */
    if (ep & 1u) p0 |= DWC3_DEPCFG_FIFO_NUMBER(ep >> 1);
    if (type == DWC3_DEPCMD_TYPE_INTR) p1 |= DWC3_DEPCFG_BINTERVAL_M1(8);
    if (modify == 1) p0 |= CONFIG_ACTION_MODIFY;
    if (ep_command(d, ep, DWC3_DEPCMD_SETEPCONFIG, p0, p1, 0)) return -4;
    if (!modify && ep_command(d, ep, DWC3_DEPCMD_SETTRANSFRESOURCE, 1, 0, 0)) return -4;
    return 0;
}
static int transfer(struct dwc3 *d, unsigned ep, uint32_t type, unsigned bytes)
{
    struct dwc3_trb *t = trb(d, ep);
    uint64_t data_dma = d->dma_device + BUFFER_OFFSET + ep * EP_BUFFER_BYTES;
    uint64_t trb_dma = d->dma_device + TRB_OFFSET + ep * 64u;
    if (d->active[ep] || bytes > EP_BUFFER_BYTES) return -5;
    t->bpl = (uint32_t)data_dma;
    t->bph = (uint32_t)(data_dma >> 32);
    t->size = bytes;
    t->ctrl = type | DWC3_TRB_CTRL_HWO | DWC3_TRB_CTRL_LST |
              DWC3_TRB_CTRL_ISP_IMI | DWC3_TRB_CTRL_IOC;
    sync(d, buffer(d, ep), EP_BUFFER_BYTES, DWC3_TO_DEVICE);
    sync(d, t, 64, DWC3_TO_DEVICE);
    if (ep_command(d, ep, DWC3_DEPCMD_STARTTRANSFER,
                   (uint32_t)(trb_dma >> 32), (uint32_t)trb_dma, 0)) return -4;
    d->active[ep] = 1;
    return 0;
}
static int setup_phase(struct dwc3 *d)
{
    d->pending = P_NONE;
    d->control_state = CTRL_SETUP;
    return transfer(d, 0, DWC3_TRBCTL_CONTROL_SETUP, 8);
}
static int stall(struct dwc3 *d)
{
    trace(d, DWC3_TRACE_UNSUPPORTED, buffer(d, 0)[0], buffer(d, 0)[1]);
    if (ep_command(d, 0, DWC3_DEPCMD_SETSTALL, 0, 0, 0)) return -4;
    return setup_phase(d);
}

const void *dwc3_descriptor(const struct dwc3 *d, unsigned type, unsigned index, int fs, size_t *length)
{
    const uint8_t *p = 0;
    size_t n = 0;
    if (!d || !d->initialized) { if (length) *length = 0; return 0; }
    if (index == 0) {
        switch (type) {
        case 1: p = d->device_descriptor; n = sizeof(d->device_descriptor); break;
        case 2: p = fs ? config_fs : config_hs; n = sizeof(config_hs); break;
        case 6: p = qualifier; n = sizeof(qualifier); break;
        case 7: p = fs ? other_hs : other_fs; n = sizeof(other_hs); break;
        }
    }
    if (type == 3) {
        switch (index) {
        case 0: p = language; n = sizeof(language); break;
        case 1: p = d->manufacturer; n = p[0]; break;
        case 2: p = d->product; n = p[0]; break;
        case 3: p = d->serial; n = p[0]; break;
        case 4: p = d->mac_string; n = p[0]; break;
        }
    }
    if (length) *length = n;
    return p;
}

/* Only class requests addressed to the configured communications interface.
 * NTB16, no CRC, no optional NCM 1.1 capabilities. */
static bool ncm_control(struct dwc3 *d, uint8_t req, bool in, uint16_t value,
                        uint16_t length, size_t *reply_len)
{
    uint8_t *p = d->control_reply;
    if (in) {
        if (value || !length) return false;
        switch (req) {
        case 0x80:
            zero(p, 28);
            put16(p, 28); put16(p + 2, 1);
            put32(p + 4, NCM_LIMIT); put16(p + 8, 4); put16(p + 12, 4);
            put32(p + 16, NCM_LIMIT); put16(p + 20, 4); put16(p + 24, 4);
            put16(p + 26, NCM_SEGS);
            *reply_len = 28;
            return true;
        case 0x81: copy(p, host_mac, 6); *reply_len = 6; return true;
        case 0x83:
        case 0x89: put16(p, 0); *reply_len = 2; return true;
        case 0x85: put32(p, d->in_max); *reply_len = 4; return true;
        case 0x87: put16(p, NCM_MAX); *reply_len = 2; return true;
        default: return false;
        }
    }
    if (req == 0x43 && !length && !(value & ~31u)) {
        d->pending = P_FILTER;
        d->new_value = value;
        return true;
    }
    if (d->dtr || value) return false;
    if (req == 0x84 || req == 0x8a) return !length;
    if (req == 0x86 && length == 4) {
        d->pending = P_SIZE;
        d->control_state = CTRL_OUT_WAIT;
        d->control_length = 4;
        return true;
    }
    return false;
}

/* Commit positive link state only on successful EP0 status. Suppress data
 * throughout a transition, including a repeated SET_INTERFACE(1). */
static int ncm_change(struct dwc3 *d, enum ncm_pending pending, unsigned val)
{
    uint32_t previous_size = d->in_max;
    uint16_t previous_filter = d->filter;
    if (end_noncontrol(d)) return -4;
    ncm_down(d);
    if (pending == P_CONFIG) d->configured = 0;
    if (pending == P_ALT && val) {
        d->in_max = previous_size;
        d->filter = previous_filter;
    }
    wr(d, DWC3_DALEPENA, d->configured ? NCM_IDLE : 3u);
    d->pending = (uint8_t)pending;
    d->new_value = (uint16_t)val;
    return 0;
}

static int ncm_commit(struct dwc3 *d)
{
    const unsigned val = d->new_value;
    switch (d->pending) {
    case P_CONFIG:
        d->configured = (uint8_t)val;
        wr(d, DWC3_DALEPENA, val ? NCM_IDLE : 3u);
        break;
    case P_ALT:
        if (val) {
            /* INIT resets endpoint sequence, resource allocation already done. */
            if (configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 2) ||
                configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 2)) return -4;
            wr(d, DWC3_DALEPENA, NCM_ON);
            d->dtr = 1;
            d->notify = 2;
            tb522fu_ncm_link(true);
            trace(d, DWC3_TRACE_READY, d->configured, d->dtr);
        }
        break;
    case P_SIZE: d->in_max = val; break;
    case P_FILTER: d->filter = (uint16_t)val; break;
    }
    d->pending = P_NONE;
    return 0;
}

static int setup_request(struct dwc3 *d)
{
    const uint8_t *s = buffer(d, 0), *reply = 0;
    uint16_t value = le16(s + 2), index = le16(s + 4), length = le16(s + 6);
    size_t n = 0;
    int ok = 0;
    trace(d, DWC3_TRACE_SETUP, ((uint32_t)s[0] << 24) | ((uint32_t)s[1] << 16) | value,
          ((uint32_t)index << 16) | length);
    d->control_three_stage = length != 0;
    d->control_length = 0;
    if (s[0] == 0x80 && s[1] == 6) {
        reply = dwc3_descriptor(d, value >> 8, value & 255, d->full_speed, &n);
        ok = reply != 0;
    } else if ((s[0] == 0x80 || s[0] == 0x81 || s[0] == 0x82) && s[1] == 0 &&
               value == 0 && length == 2 && ((s[0] == 0x80 && index == 0) ||
               (s[0] == 0x81 && index < 2) ||
               (s[0] == 0x82 && (index == 0 || index == 0x80 || index == 0x81 ||
                                  index == 2 || index == 0x82)))) {
        d->control_reply[0] = 0; d->control_reply[1] = 0;
        reply = d->control_reply; n = 2; ok = 1;
    } else if (s[0] == 0 && s[1] == 5 && value <= 127 && index == 0 && length == 0) {
        wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK) |
                         DWC3_DCFG_DEVADDR(value));
        ok = 1;
    } else if (s[0] == 0 && s[1] == 9 && index == 0 && length == 0 && value <= 1) {
        int ret = ncm_change(d, P_CONFIG, value);
        if (ret) return ret;
        ok = 1;
    } else if (s[0] == 0x80 && s[1] == 8 && value == 0 && index == 0 && length == 1) {
        d->control_reply[0] = d->configured; reply = d->control_reply; n = 1; ok = 1;
    } else if (s[0] == 0x81 && s[1] == 10 && !value && index < 2 && length == 1 && d->configured) {
        d->control_reply[0] = index == 1 ? d->dtr : 0;
        reply = d->control_reply; n = 1; ok = 1;
    } else if (s[0] == 1 && s[1] == 11 && !length && d->configured && index < 2 && value <= index) {
        if (index && ncm_change(d, P_ALT, value)) return -4;
        ok = 1;
    } else if ((s[0] == 0xa1 || s[0] == 0x21) && d->configured && !index) {
        ok = ncm_control(d, s[1], s[0] == 0xa1, value, length, &n);
        if (ok && d->pending == P_SIZE) return 0;
        reply = d->control_reply;
    } else if (s[0] == 2 && s[1] == 1 && value == 0 && length == 0 &&
               (index == 0x81 || index == 2 || index == 0x82)) {
        unsigned ep = ((index & 15u) << 1) | ((index >> 7) & 1u);
        ok = ep_command(d, ep, DWC3_DEPCMD_CLEARSTALL, 0, 0, 0) == 0;
    }
    if (!ok) return stall(d);
    if (length) {
        if (!(s[0] & 0x80) || !reply) return stall(d);
        if (n > length) n = length;
        if (n > sizeof(d->control_reply)) return stall(d);
        copy(buffer(d, 1), reply, n);
        d->control_length = (uint16_t)n;
        d->control_state = CTRL_IN_WAIT;
    } else d->control_state = CTRL_STATUS_IN_WAIT;
    return 0;
}

static int control_not_ready(struct dwc3 *d, unsigned ep, unsigned status)
{
    uint32_t status_type = d->control_three_stage ? DWC3_TRBCTL_CONTROL_STATUS3 :
                                                  DWC3_TRBCTL_CONTROL_STATUS2;
    /* A not-ready while the controller still owns an active transfer does
     * not request a new TRB. Use only the stage bits below. */
    if (status & DEPEVT_STATUS_TRANSFER_ACTIVE) return 0;
    status &= 3u;
    switch (d->control_state) {
    case CTRL_SETUP:
        /* The controller still expects a stage for a missed request. A
         * STALL restores SETUP without replacing the existing receive TRB. */
        if (d->active[0] && !d->active[1] &&
            (status == DEPEVT_STATUS_CONTROL_DATA || status == DEPEVT_STATUS_CONTROL_STATUS))
            return ep_command(d, 0, DWC3_DEPCMD_SETSTALL, 0, 0, 0);
        return 0;
    case CTRL_SETUP_PENDING:
        return status == DEPEVT_STATUS_CONTROL_STATUS ? stall(d) : 0;
    case CTRL_IN_WAIT:
        if (ep != 1 || status != DEPEVT_STATUS_CONTROL_DATA) return 0;
        d->control_state = CTRL_IN_ACTIVE;
        return transfer(d, 1, DWC3_TRBCTL_CONTROL_DATA, d->control_length);
    case CTRL_OUT_WAIT:
        if (ep != 0 || status != DEPEVT_STATUS_CONTROL_DATA) return 0;
        d->control_state = CTRL_OUT_ACTIVE;
        return transfer(d, 0, DWC3_TRBCTL_CONTROL_DATA, 64);
    case CTRL_STATUS_IN_WAIT:
        if (ep != 1 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_IN_ACTIVE;
        return transfer(d, 1, status_type, 0);
    case CTRL_STATUS_OUT_WAIT:
        if (ep != 0 || status != DEPEVT_STATUS_CONTROL_STATUS) return 0;
        d->control_state = CTRL_STATUS_OUT_ACTIVE;
        return transfer(d, 0, status_type, 0);
    default: return 0;
    }
}
static int control_complete(struct dwc3 *d, unsigned ep, uint32_t residual)
{
    switch (d->control_state) {
    case CTRL_SETUP:
        if (ep != 0 || residual) return stall(d);
        sync(d, buffer(d, 0), EP_BUFFER_BYTES, DWC3_FROM_DEVICE);
        return setup_request(d);
    case CTRL_IN_ACTIVE:
        if (ep != 1 || residual) return stall(d);
        d->control_state = CTRL_STATUS_OUT_WAIT; return 0;
    case CTRL_OUT_ACTIVE:
        if (ep != 0 || residual != 64u - d->control_length) return stall(d);
        sync(d, buffer(d, 0), EP_BUFFER_BYTES, DWC3_FROM_DEVICE);
        if (d->pending != P_SIZE || d->control_length != 4) return stall(d);
        const uint32_t size = get32(buffer(d, 0));
        if (size < 2048 || size > NCM_LIMIT) return stall(d);
        d->new_value = (uint16_t)size;
        d->control_state = CTRL_STATUS_IN_WAIT; return 0;
    case CTRL_STATUS_IN_ACTIVE:
        if (ep != 1 || residual) return stall(d);
        if (ncm_commit(d)) return -4;
        return setup_phase(d);
    case CTRL_STATUS_OUT_ACTIVE:
        if (ep != 0 || residual) return stall(d);
        return setup_phase(d);
    default: return stall(d);
    }
}
static int pump(struct dwc3 *d)
{
    if (!d->configured || !d->dtr) return 0;
    if (d->notify && !d->active[EP_NOTIFY]) {
        uint8_t *b = buffer(d, EP_NOTIFY);
        bool speed = d->notify == 2;
        uint32_t rate = d->full_speed ? 12000000u : 480000000u;
        b[0] = 0xa1; b[1] = speed ? 0x2a : 0;
        put16(b + 2, speed ? 0 : 1); put16(b + 4, 0); put16(b + 6, speed ? 8 : 0);
        if (speed) { put32(b + 8, rate); put32(b + 12, rate); }
        if (transfer(d, EP_NOTIFY, DWC3_TRBCTL_NORMAL, speed ? 16 : 8)) return -4;
        --d->notify;
    }
    if (!d->active[EP_OUT]) {
        if (transfer(d, EP_OUT, DWC3_TRBCTL_NORMAL, NCM_LIMIT)) return -4;
        d->out_length = NCM_LIMIT;
    }
    if (d->active[EP_IN]) return 0;
    int n = 0;
    if (d->zlp_pending) d->zlp_pending = 0;
    else {
        n = ncm_build(d, buffer(d, EP_IN));
        if (n <= 0) return n;
    }
    if (transfer(d, EP_IN, DWC3_TRBCTL_NORMAL, (unsigned)n)) return -4;
    d->in_length = (uint32_t)n;
    return 0;
}
static int device_event(struct dwc3 *d, unsigned event)
{
    unsigned speed;
    trace(d, DWC3_TRACE_DEVICE_EVENT, event, rd(d, DWC3_DSTS));
    if (event == DWC3_DEVT_USBRST || event == DWC3_DEVT_DISCONN) {
        const bool reset = event == DWC3_DEVT_USBRST;
        const bool keep = reset && d->control_state == CTRL_SETUP &&
                          d->active[0] && !d->active[1];
        d->configured = 0;
        ncm_down(d);
        /* A new SET_ADDRESS can already be in the SETUP TRB when software
         * sees USBRST. Preserve it even if HWO has cleared. Release an
         * interrupted control request before ending the bulk transfers. */
        if (!keep) {
            if (end_transfer(d, 0) || end_transfer(d, 1)) return -4;
            if (reset) {
                int rc = d->control_state == CTRL_SETUP ? setup_phase(d) : stall(d);
                if (rc) return rc;
            } else d->control_state = CTRL_SETUP;
        }
        if (end_noncontrol(d)) return -4;
        wr(d, DWC3_DALEPENA, 3);
        wr(d, DWC3_DCFG, rd(d, DWC3_DCFG) & ~DWC3_DCFG_DEVADDR_MASK);
        return 0;
    }
    if (event == DWC3_DEVT_CONNECTDONE) {
        speed = rd(d, DWC3_DSTS) & DWC3_DSTS_CONNECTSPD;
        if (speed != DWC3_DSTS_HIGHSPEED && speed != DWC3_DSTS_FULLSPEED1 &&
            speed != DWC3_DSTS_FULLSPEED2) return -6;
        d->full_speed = speed != DWC3_DSTS_HIGHSPEED;
        d->packet_size = d->full_speed ? 64 : 512;
        if (configure_ep(d, 0, DWC3_DEPCMD_TYPE_CONTROL, 64, 1) ||
            configure_ep(d, 1, DWC3_DEPCMD_TYPE_CONTROL, 64, 1) ||
            configure_ep(d, EP_IN, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1) ||
            configure_ep(d, EP_OUT, DWC3_DEPCMD_TYPE_BULK, d->packet_size, 1)) return -4;
        return d->control_state == CTRL_SETUP && !d->active[0] && !d->active[1]
                   ? setup_phase(d) : 0;
    }
    if (event == DWC3_DEVT_EVNTOVERFLOW || event == DWC3_DEVT_ERRTICERR) return -7;
    return 0;
}
static int handle_event(struct dwc3 *d, uint32_t event)
{
    unsigned ep, type, status;
    uint32_t residual;
    if (event & 1u) {
        if (((event >> 1) & 127u) == 0) return device_event(d, (event >> 8) & 15u);
        trace(d, DWC3_TRACE_BAD_EVENT, event, 0); return 0;
    }
    ep = (event >> 1) & 31u;
    type = (event >> 6) & 15u;
    status = (event >> 12) & 15u;
    if (ep >= EP_COUNT || ep == 2) {
        trace(d, DWC3_TRACE_BAD_EVENT, event, 1); return 0;
    }
    if (type == DWC3_DEPEVT_XFERCOMPLETE) {
        if (!d->active[ep]) return 0;
        sync(d, trb(d, ep), 64, DWC3_FROM_DEVICE);
        /* Keep ownership of a replacement TRB on stale completions.
         * A reported bus fault still stops polling and drops the link. */
        if (trb(d, ep)->ctrl & DWC3_TRB_CTRL_HWO)
            return (status & DEPEVT_STATUS_BUSERR) ? -8 : 0;
        residual = trb(d, ep)->size & DWC3_TRB_SIZE_MASK;
        d->active[ep] = 0;
        if (status & DEPEVT_STATUS_BUSERR) return -8;
        if (ep < 2 && DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) == DWC3_TRBSTS_SETUP_PENDING) {
            if (d->control_state == CTRL_IN_ACTIVE || d->control_state == CTRL_OUT_ACTIVE) {
                d->pending = P_NONE;
                d->control_state = CTRL_SETUP_PENDING;
                return 0;
            }
            return setup_phase(d);
        }
        if (ep < 2) return control_complete(d, ep, residual);
        if (ep == EP_OUT) {
            uint32_t armed = d->out_length;
            d->out_length = 0;
            if (!armed || residual > armed ||
                DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) != DWC3_TRBSTS_OK) {
                trace(d, DWC3_TRACE_BAD_EVENT, event, residual);
                return -8;
            }
            sync(d, buffer(d, EP_OUT), armed, DWC3_FROM_DEVICE);
            if (!ncm_parse(d, buffer(d, EP_OUT), armed - residual)) d->bad_ntbs++;
            return 0;
        }
        if (DWC3_TRB_SIZE_TRBSTS(trb(d, ep)->size) != DWC3_TRBSTS_OK || residual) return -8;
        if (ep == EP_IN) {
            d->tx_frames += d->tx_used;
            d->tx_used = 0;
            d->zlp_pending = d->in_length != 0 && d->in_length < d->in_max &&
                             (d->in_length % d->packet_size) == 0;
        }
    } else if (type == DWC3_DEPEVT_XFERNOTREADY && ep < 2 &&
               (!d->active[ep] || d->control_state == CTRL_SETUP)) {
        return control_not_ready(d, ep, status);
    }
    return 0;
}

size_t dwc3_context_bytes(void) { return sizeof(struct dwc3); }
int dwc3_init(void *context, size_t context_bytes,
                  const struct dwc3_platform *platform,
                  const struct dwc3_identity *identity,
                  void *dma_cpu, uint64_t dma_device, size_t dma_bytes)
{
    struct dwc3 *d = context;
    unsigned ep, interrupts, total_eps, in_eps;
    uint32_t id, params;
    size_t manufacturer_chars, product_chars, serial_chars;
    if (!context || ((uintptr_t)context & 7u) || context_bytes < sizeof(*d) ||
        !platform || !platform->read32 || !platform->write32 || !platform->delay_us ||
        !platform->dma_sync || !platform->barrier || !dma_cpu ||
        ((uintptr_t)dma_cpu & (DWC3_DMA_ALIGNMENT - 1)) ||
        (dma_device & (DWC3_DMA_ALIGNMENT - 1)) ||
        dma_device > UINT64_MAX - DWC3_DMA_BYTES || dma_bytes < DWC3_DMA_BYTES)
        return -1;
    if (!identity || !identity->vid || !identity->pid ||
        !(manufacturer_chars = identity_chars(identity->manufacturer)) ||
        !(product_chars = identity_chars(identity->product)) ||
        !(serial_chars = identity_chars(identity->serial))) return -1;
    zero(d, sizeof(*d)); copy(&d->io, platform, sizeof(*platform));
    copy(d->device_descriptor, device_descriptor, sizeof(device_descriptor));
    d->device_descriptor[8] = (uint8_t)identity->vid;
    d->device_descriptor[9] = (uint8_t)(identity->vid >> 8);
    d->device_descriptor[10] = (uint8_t)identity->pid;
    d->device_descriptor[11] = (uint8_t)(identity->pid >> 8);
    string_descriptor(d->manufacturer, identity->manufacturer, manufacturer_chars);
    string_descriptor(d->product, identity->product, product_chars);
    string_descriptor(d->serial, identity->serial, serial_chars);
    d->dma_cpu = dma_cpu; d->dma_device = dma_device;
    d->packet_size = 512;
    d->in_max = NCM_LIMIT;
    string_descriptor(d->mac_string, "0259394E4302", 12);
    id = rd(d, DWC3_GSNPSID); trace(d, DWC3_TRACE_ID, id, 0);
    if ((id & 0xffff0000u) != 0x55330000u && (id & 0xffff0000u) != 0x33310000u)
        return -2;
    d->usb31 = (id & 0xffff0000u) == 0x33310000u;
    params = rd(d, DWC3_GHWPARAMS3);
    total_eps = (params >> 12) & 63u;
    in_eps = (params >> 18) & 31u;
    if (total_eps < EP_COUNT || in_eps < 3 || in_eps > total_eps || total_eps - in_eps < 3)
        return -2;
    interrupts = (rd(d, DWC3_GHWPARAMS1) >> 15) & 63u;
    if (!interrupts || interrupts > 32) return -2;
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    if (wait_mask(d, DWC3_DSTS, DWC3_DSTS_DEVCTRLHLT, DWC3_DSTS_DEVCTRLHLT)) return -3;
    int reset_rc = device_reset(d);
    if (reset_rc) return reset_rc;
    if (!fifos_ok(d)) return -10;
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    /* A previous USB owner may have left other interrupters and unacknowledged
     * event counts. Halt precedes replacing any event-DMA mapping. */
    for (ep = 0; ep < interrupts; ep++) detach_event_buffer(d, ep);
    zero(dma_cpu, DWC3_DMA_BYTES);
    sync(d, dma_cpu, DWC3_DMA_BYTES, DWC3_TO_DEVICE);
    wr(d, DWC3_GCTL, (rd(d, DWC3_GCTL) & ~(DWC3_GCTL_PRTCAPDIR(3) |
         DWC3_GCTL_GBLHIBERNATIONEN)) | DWC3_GCTL_PRTCAPDIR(DWC3_GCTL_PRTCAP_DEVICE));
    wr(d, DWC3_DCFG, (rd(d, DWC3_DCFG) & ~(DWC3_DCFG_SPEED_MASK | DWC3_DCFG_DEVADDR_MASK |
         DWC3_DCFG_LPM_CAP)) | DWC3_DCFG_HIGHSPEED);
    wr(d, DWC3_GEVNTADRLO(0), (uint32_t)dma_device);
    wr(d, DWC3_GEVNTADRHI(0), (uint32_t)(dma_device >> 32));
    /* Mask the event IRQ; status still accumulates for polling. */
    wr(d, DWC3_GEVNTSIZ(0), EVENT_BYTES | DWC3_GEVNTSIZ_INTMASK);
    wr(d, DWC3_GEVNTCOUNT(0), 0);
    wr(d, DWC3_DEVTEN, DWC3_DEVTEN_DISCONNEVTEN | DWC3_DEVTEN_USBRSTEN |
         DWC3_DEVTEN_CONNECTDONEEN | DWC3_DEVTEN_EVNTOVERFLOWEN | DWC3_DEVTEN_ERRTICERREN);
    if (ep_command(d, 0, DWC3_DEPCMD_DEPSTARTCFG, 0, 0, 0)) goto fail;
    for (ep = 0; ep < EP_COUNT; ep++) {
        if (ep == 2) continue;
        unsigned type = ep < 2 ? DWC3_DEPCMD_TYPE_CONTROL :
                        ep == EP_NOTIFY ? DWC3_DEPCMD_TYPE_INTR : DWC3_DEPCMD_TYPE_BULK;
        unsigned mps = ep < 2 ? 64 : ep == EP_NOTIFY ? 16 : 512;
        if (configure_ep(d, ep, type, mps, 0)) goto fail;
    }
    wr(d, DWC3_DALEPENA, 3);
    d->initialized = 1;
    return 0;
fail:
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0); return -4;
}
int dwc3_start(struct dwc3 *d)
{
    if (!d || !d->initialized || d->failed || d->stop_state != STOP_IDLE) return -1;
    if (d->running) return 0;
    /* Arm EP0 before announcing attachment to the host. */
    int rc = setup_phase(d);
    if (rc) { d->failed = rc; return rc; }
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) | DWC3_DCTL_RUN_STOP);
    d->running = 1; return 0;
}
static int poll_events(struct dwc3 *d, unsigned budget)
{
    uint32_t bytes, event;
    unsigned done = 0;
    int ret = 0;
    if (!d || !d->running || d->failed) return -1;
    if (budget > 256) budget = 256;
    bytes = rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK;
    if (bytes > EVENT_BYTES) { d->failed = -7; return -7; }
    while (bytes >= 4 && done < budget) {
        uint8_t *p = d->dma_cpu + d->event_offset;
        sync(d, p, 4, DWC3_FROM_DEVICE);
        event = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                ((uint32_t)p[3] << 24);
        d->event_offset = (d->event_offset + 4) % EVENT_BYTES;
        ret = handle_event(d, event);
        d->events++; d->last_event = event;
        wr(d, DWC3_GEVNTCOUNT(0), 4);
        done++; bytes -= 4;
        if (ret) { d->failed = ret; return ret; }
    }
    return (int)done;
}

int dwc3_poll(struct dwc3 *d, unsigned budget)
{
    const int done = poll_events(d, budget);
    if (done < 0) { if (d && d->failed) ncm_down(d); return done; }
    const int ret = pump(d);
    if (ret) { d->failed = ret; ncm_down(d); return ret; }
    return done;
}

/* NCM-only. Former serial API is inert even if an old client is linked. */
int dwc3_recover(struct dwc3 *d) { (void)d; return -1; }
size_t dwc3_queue(struct dwc3 *d, const void *p, size_t n)
{ (void)d; (void)p; (void)n; return 0; }
size_t dwc3_read(struct dwc3 *d, void *p, size_t n)
{ (void)d; (void)p; (void)n; return 0; }
int dwc3_ready(const struct dwc3 *d) { return d && d->running && !d->failed && d->configured && d->dtr; }
size_t dwc3_queued(const struct dwc3 *d) { (void)d; return 0; }
uint64_t dwc3_dropped(const struct dwc3 *d) { return d ? d->rx_overflow : 0; }
size_t dwc3_rx_pending(const struct dwc3 *d) { (void)d; return 0; }
uint64_t dwc3_rx_overflow(const struct dwc3 *d) { return d ? d->rx_overflow : 0; }
uint32_t dwc3_rx_generation(const struct dwc3 *d) { return d ? d->rx_generation : 0; }
void dwc3_snapshot(struct dwc3 *d, struct dwc3_snapshot *s)
{
    unsigned ep;
    if (!d || !s) return;
    zero(s, sizeof(*s));
    s->events = d->events; s->commands = d->commands; s->last_event = d->last_event;
    s->event_offset = d->event_offset; s->failed = d->failed;
    s->snpsid = rd(d, DWC3_GSNPSID); s->gctl = rd(d, DWC3_GCTL);
    s->dcfg = rd(d, DWC3_DCFG); s->dctl = rd(d, DWC3_DCTL); s->dsts = rd(d, DWC3_DSTS);
    s->event_count = rd(d, DWC3_GEVNTCOUNT(0)); s->enabled_endpoints = rd(d, DWC3_DALEPENA);
    s->configured = d->configured; s->dtr = d->dtr; s->queued = d->tx_used;
    s->rx_generation = d->rx_generation;
    s->ncm_in_frames = d->tx_frames;
    s->ncm_out_frames = d->rx_frames;
    s->ncm_bad_ntbs = d->bad_ntbs;
    s->ncm_in_limit = d->in_max;
    s->rx_overflow = d->rx_overflow;
    for (ep = 0; ep < EP_COUNT; ep++) if (d->active[ep]) s->active_endpoints |= 1u << ep;
}
int dwc3_stop(struct dwc3 *d)
{
    unsigned ep, poll;
    if (!d || !d->initialized) return -1;
    if (d->stop_state == STOP_COMPLETE) return 0;
    d->stop_state = STOP_PENDING;
    d->running = 0;
    d->configured = 0;
    ncm_down(d);
    for (ep = 0; ep < EP_COUNT; ep++) {
        if (ep < 2 && d->control_state != CTRL_IN_ACTIVE && d->control_state != CTRL_OUT_ACTIVE)
            continue;
        if (end_transfer(d, ep)) return -4;
    }
    wr(d, DWC3_DEVTEN, 0); wr(d, DWC3_DALEPENA, 0);
    wr(d, DWC3_DCTL, rd(d, DWC3_DCTL) & ~DWC3_DCTL_RUN_STOP);
    for (poll = 0; poll < COMMAND_POLLS; poll++) {
        if (rd(d, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) break;
        /* Events left in the ring can block halt. Acknowledge them without
         * running event handlers that could submit fresh transfers. */
        ack_events(d, 0);
        d->io.delay_us(d->io.cookie, 1);
    }
    if (poll == COMMAND_POLLS) {
        trace(d, DWC3_TRACE_TIMEOUT, DWC3_DSTS, rd(d, DWC3_DSTS));
        return -3;
    }

    /* Init detached all previous rings and attached only interrupter zero. */
    detach_event_buffer(d, 0);
    d->io.barrier(d->io.cookie);
    const uint32_t event_mask = DWC3_GEVNTSIZ_INTMASK | DWC3_GEVNTSIZ_SIZE_MASK;
    if (!(rd(d, DWC3_DSTS) & DWC3_DSTS_DEVCTRLHLT) || (rd(d, DWC3_DCTL) & DWC3_DCTL_RUN_STOP) ||
        rd(d, DWC3_DEVTEN) || rd(d, DWC3_DALEPENA) ||
        (rd(d, DWC3_GEVNTSIZ(0)) & event_mask) != DWC3_GEVNTSIZ_INTMASK ||
        (rd(d, DWC3_GEVNTCOUNT(0)) & DWC3_GEVNTCOUNT_MASK) ||
        rd(d, DWC3_GEVNTADRLO(0)) || rd(d, DWC3_GEVNTADRHI(0))) return -9;
    d->stop_state = STOP_COMPLETE;
    return 0;
}
