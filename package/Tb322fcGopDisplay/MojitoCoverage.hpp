// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
namespace y9u {
struct Coverage { unsigned lit, rows, equalRows; };
// Both mappings must be live and validated by native_legacy_gop_sample_begin.
// Count all non-dark source pixels. Only one scanout read per lit scanline.
// Never retain pixel values, coordinates, row contents or image hashes.
static inline Coverage cover(const void *src, uint64_t stride, const volatile void *dst,
                             uint64_t dstStride, uint32_t width, uint32_t height)
{
    Coverage c = {};
    if (!src || !dst || width == 0 || height == 0 || width > 4096 || height > 4096 ||
        uint64_t(width) * height > 10485760u || stride < uint64_t(width)*4 || dstStride < uint64_t(width)*4 ||
        stride > (1u<<20) || dstStride > (1u<<20) || ((uintptr_t(dst) | dstStride) & 3)) return c;
    for (uint32_t y = 0; y < height; ++y) {
        const uint8_t *in = static_cast<const uint8_t *>(src) + y*stride;
        const volatile uint8_t *out = static_cast<const volatile uint8_t *>(dst) + y*dstStride;
        bool hit = false;
        for (uint32_t x = 0; x < width; ++x) {
            uint32_t pixel;
            __builtin_memcpy(&pixel, in + 4*x, 4);
            if (!(pixel & 0x00f8f8f8u)) continue;
            ++c.lit;
            if (hit) continue;
            hit = true;
            ++c.rows;
            const uint32_t shown = *reinterpret_cast<const volatile uint32_t *>(out + 4*x);
            if (!((shown ^ pixel) & 0x00ffffffu)) ++c.equalRows;
        }
    }
    return c;
}
static inline bool selected(uint64_t frame)
{
    return (frame >= 1 && frame <= 5) || frame == 8 || frame == 16 || frame == 32;
}
}
