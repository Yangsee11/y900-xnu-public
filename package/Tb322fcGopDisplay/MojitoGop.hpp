// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB522FU inherited-console acceptance policy. No register or framebuffer I/O.
#pragma once
namespace mojito_gop {
using Size = unsigned long long;
constexpr Size kBase = 0xfc800000ULL;
constexpr Size kReserved = 0x02b00000ULL;
constexpr unsigned kWidth = 3840u;
constexpr unsigned kHeight = 2560u;
constexpr unsigned kStride = 15360u;
constexpr unsigned kDpi = 355u;
constexpr unsigned kLogicalHz = 60u;
constexpr Size kFrameBytes = Size(kStride) * kHeight;
static_assert(kStride == kWidth * 4u, "BGRA row mismatch");
static_assert(kFrameBytes == 0x02580000ULL, "unexpected scanout size");
static_assert(kBase + kReserved == 0xff300000ULL, "unexpected reservation");
static_assert(kFrameBytes <= kReserved && kFrameBytes * 2 > kReserved, "one frame only");
// Match NativeLegacyDisplay's *logical* timing. Do not use it to drive DSI.
constexpr Size kClock = Size(kWidth + 160u) * (kHeight + 23u) * kLogicalHz;
static_assert(kClock % 10000 == 0 && kClock / 10000 <= 0xffffu, "EDID DTD overflow");

template <class Video>
constexpr bool accepts(const Video &v, unsigned hz)
{
    return v.v_baseAddr == kBase && v.v_width == kWidth && v.v_height == kHeight &&
           v.v_rowBytes == kStride && v.v_depth == 32u && !v.v_rotate &&
           v.v_display == 1 && hz == kLogicalHz;
}
}  // namespace mojito_gop
