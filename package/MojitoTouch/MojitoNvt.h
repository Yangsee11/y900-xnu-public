/* Y900 NT36536E offline candidate for finger contacts.
 *
 * TB522FU board sources in oxygen-pure/TB522FU-UEFI:
 * repro/woa/touch-hid/src/mojito_touch.c (6c8bb5e1af74a18dc85e21032e1dbcc3090f2047)
 * lines 714-802, 1281-1294, 1360-1375 describe a 110-byte IRQ exchange,
 * format selection, watchdog signatures and the landscape transform.
 * tools/mojito_touch_probe.c (1bcf77e57b96fb2f10685e6409676a11c52893fc)
 * lines 49-76, 1095-1153 describe the earlier diagnostic transfer.
 * This is an independent, stricter multi-contact implementation.
 * No transport, pins, firmware, device writes, event injection or globals.
 */
#ifndef Y900_MOJITO_NVT_CANDIDATE_H
#define Y900_MOJITO_NVT_CANDIDATE_H

#include <stdint.h>
#include <stddef.h>

enum {
    MOJITO_NVT_PAYLOAD_BYTES = 121,
    MOJITO_NVT_TRANSFER_BYTES = 122,
    MOJITO_NVT_IRQ_BYTES = 110,
    MOJITO_NVT_MAX_CONTACTS = 10,
    MOJITO_NVT_WIDTH = 3840,
    MOJITO_NVT_HEIGHT = 2560
};

enum MojitoNvtResult {
    MOJITO_NVT_OK = 0,
    MOJITO_NVT_ARGUMENT = 1,
    MOJITO_NVT_LENGTH = 2,
    MOJITO_NVT_CHECKSUM = 3,
    MOJITO_NVT_SILENT = 4,
    MOJITO_NVT_SLOT = 5,
    MOJITO_NVT_DUPLICATE = 6,
    MOJITO_NVT_COORDINATE = 7,
    MOJITO_NVT_WDT = 8
};

typedef struct MojitoNvtContact {
    uint8_t id;       /* 1 to 10 */
    uint8_t status;   /* active states 1 and 2 */
    uint16_t x;       /* landscape, 0 to 3839 */
    uint16_t y;       /* landscape, 0 to 2559 */
} MojitoNvtContact;

typedef struct MojitoNvtFrame {
    uint8_t count;
    MojitoNvtContact contacts[MOJITO_NVT_MAX_CONTACTS];
} MojitoNvtFrame;

/* The masks below accept a chip family. They cannot identify a board or
 * establish that a given firmware image belongs to that panel. */
static inline int mojito_nvt_trim_matches(const uint8_t *trim, size_t length)
{
    if (!trim || length != 6u) return 0;
    return (trim[0] == 0x14u || (trim[0] == 0x15u && trim[1] == 0x0eu)) &&
           trim[3] == 0x23u && trim[4] == 0x65u && trim[5] == 0x03u;
}

/* Pass FWINFO data only, excluding the SPI header and command. The report
 * itself does not identify its coordinate encoding. Callers must establish
 * the format before decoding. The alternate 12-bit encoding is unsupported. */
static inline int mojito_nvt_fwinfo_format16(const uint8_t *info, size_t length)
{
    return info && length > 12u && info[12] == 0xf1u;
}

/* Internal entry for the 65 checksum-covered bytes only. No byte in the
 * unverified pen/trailer area is accessed. An error leaves *out unchanged
 * and must not be forwarded as a release. A separate timeout policy is
 * needed if a hardware source stops supplying valid frames. */
static inline int mojito_nvt_parse_prefix(const uint8_t *payload,
                                           size_t available,
                                           MojitoNvtFrame *out)
{
    if (!payload || !out) return MOJITO_NVT_ARGUMENT;
    if (available < 65u) return MOJITO_NVT_LENGTH;
    /* A WDT notification may have an invalid checksum or may incidentally
     * satisfy the sum. Surface it separately without producing a release. */
    if (payload[0] == 0xfdu || payload[0] == 0xfeu) {
        unsigned i = 1;
        while (i < 6u && payload[i] == payload[0]) ++i;
        if (i == 6u) return MOJITO_NVT_WDT;
    }
    unsigned sum = 0;
    for (unsigned i = 0; i <= 64u; ++i) sum += payload[i];
    if ((sum & 255u) != 0u) return MOJITO_NVT_CHECKSUM;
    /* An all-zero bus passes the additive check. Fail closed until we
     * have genuine idle traces from this controller. */
    if (sum == 0u) return MOJITO_NVT_SILENT;

    unsigned seen = 0;
    MojitoNvtFrame tmp = {0, {{0, 0, 0, 0}}};
    for (unsigned i = 0; i < MOJITO_NVT_MAX_CONTACTS; ++i) {
        const uint8_t *slot = payload + 6u * i;
        const unsigned status = slot[0] & 7u;
        const unsigned id = slot[0] >> 3;
        /* Reference accepts only statuses 1 and 2. Do not assign
         * undocumented meanings to the remaining bit patterns. */
        if (status != 1u && status != 2u) continue;
        if (!id || id > MOJITO_NVT_MAX_CONTACTS) return MOJITO_NVT_SLOT;
        if (seen & (1u << id)) return MOJITO_NVT_DUPLICATE;
        seen |= 1u << id;
        const uint16_t rx = (uint16_t)(((unsigned)slot[1] << 8) | slot[2]);
        const uint16_t ry = (uint16_t)(((unsigned)slot[3] << 8) | slot[4]);
        /* Exact exclusive limits in ServiceFrame, not TB322FC values. */
        if (rx >= 10u * MOJITO_NVT_HEIGHT || ry >= 10u * MOJITO_NVT_WIDTH)
            return MOJITO_NVT_COORDINATE;
        MojitoNvtContact *c = &tmp.contacts[id - 1u];
        c->id = (uint8_t)id;
        c->status = (uint8_t)status;
        c->x = (uint16_t)(ry / 10u);
        c->y = (uint16_t)(MOJITO_NVT_HEIGHT - 1u - rx / 10u);
    }
    /* Canonical order independent of wire slot order. */
    for (unsigned i = 0; i < MOJITO_NVT_MAX_CONTACTS; ++i) {
        if (!tmp.contacts[i].id) continue;
        if (i != tmp.count) {
            tmp.contacts[tmp.count] = tmp.contacts[i];
            const MojitoNvtContact empty = {0, 0, 0, 0};
            tmp.contacts[i] = empty;
        }
        ++tmp.count;
    }
    *out = tmp;
    return MOJITO_NVT_OK;
}

/* Preferred entry for the 16-bit TB522FU IRQ report. The command/dummy
 * occupy rx[0..1]. Only rx[2..66] cover finger contacts and checksum.
 * No interrupt is not a release. Do not fabricate frames during silence. */
static inline int mojito_nvt_decode_irq(const uint8_t *rx, size_t length,
                                        MojitoNvtFrame *out)
{
    if (!rx || !out) return MOJITO_NVT_ARGUMENT;
    if (length != MOJITO_NVT_IRQ_BYTES) return MOJITO_NVT_LENGTH;
    return mojito_nvt_parse_prefix(rx + 2u, length - 2u, out);
}

/* For normalized traces represented as 121 payload bytes. */
static inline int mojito_nvt_decode_candidate(const uint8_t *payload,
                                               size_t length,
                                               MojitoNvtFrame *out)
{
    if (length != MOJITO_NVT_PAYLOAD_BYTES) return MOJITO_NVT_LENGTH;
    return mojito_nvt_parse_prefix(payload, length, out);
}

/* ServiceFrame requests 122 SPI bytes and skips the first two.
 * This leaves 120 fresh payload bytes, not 121. Only rx[2..66] are
 * meaningful to this decoder. Never copy 121 bytes from rx + 2. */
static inline int mojito_nvt_decode_transfer(const uint8_t *rx,
                                              size_t length,
                                              MojitoNvtFrame *out)
{
    if (!rx || !out) return MOJITO_NVT_ARGUMENT;
    if (length != MOJITO_NVT_TRANSFER_BYTES) return MOJITO_NVT_LENGTH;
    return mojito_nvt_parse_prefix(rx + 2u, length - 2u, out);
}
#endif
