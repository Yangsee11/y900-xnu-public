// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included once by Tb322fcA830Accel.cpp. Mirror the existing DCVS sample.
// Do not takeQueue again: it consumes counters. Do not log in the IRQ or submit path.
#include "Adreno830Status.h"

namespace mojito_gpu_proof {
using Word = unsigned long long;
static_assert(sizeof(Word) == 8, "64-bit counters required");
enum Index : unsigned { Sent, Done, Ws, Ext, Miss, Poll, Slow16, Fw, Fw4, Count };
constexpr unsigned kSoft = 1u, kA830 = 2u;
static unsigned registrations;
static Word sequence, total[Count];

static void registered(unsigned bit)
{
    (void)__atomic_fetch_or(&registrations, bit, __ATOMIC_RELEASE);
}

// Exactly one writer, Adreno830Start.cpp::dcvsQueueRow on the DCVS thread.
// Atomic accesses avoid data races. An odd or changed sequence skips this read,
// never spins. Driver fields themselves may straddle an upstream period edge.
static void observe(const Adreno830StatusQueue &q)
{
    const unsigned delta[Count] = {
        q.submitted, q.completed, q.rs_jobs, q.ext_jobs, q.missed,
        q.polled ? 1u : 0u, q.slow, q.fw_jobs, q.fw_over4
    };
    (void)__atomic_add_fetch(&sequence, 1ULL, __ATOMIC_SEQ_CST);
    for (unsigned i = 0; i < Count; ++i) {
        const Word before = __atomic_load_n(&total[i], __ATOMIC_SEQ_CST);
        __atomic_store_n(&total[i], before + delta[i], __ATOMIC_SEQ_CST);
    }
    (void)__atomic_add_fetch(&sequence, 1ULL, __ATOMIC_SEQ_CST);
}
}

// C++ linkage matches Adreno830Status.h. Only the caller in Adreno830Start.cpp
// is redirected by the board build. The original implementation stays intact.
void mojito_a830_status_queue(const Adreno830StatusQueue *queue);
void mojito_a830_status_queue(const Adreno830StatusQueue *queue)
{
    adreno830_status_queue(queue);
    if (queue) mojito_gpu_proof::observe(*queue);
}

extern "C" void mojito_gpu_soft_registered(void);
extern "C" void mojito_gpu_soft_registered(void)
{
    mojito_gpu_proof::registered(mojito_gpu_proof::kSoft);
}

// Called only by existing display diagnostics. 1 = first-minute Y9T clock,
// 2 = periodic MojitoDiag clock. No shared time origin between clocks.
extern "C" void mojito_gpu_publish(IOService *, unsigned, unsigned);
extern "C" void mojito_gpu_publish(IOService *platform, unsigned clockId, unsigned ms)
{
    using namespace mojito_gpu_proof;
    if (!platform) return;
    const unsigned reg = __atomic_load_n(&registrations, __ATOMIC_ACQUIRE);
    const Word seq = __atomic_load_n(&sequence, __ATOMIC_SEQ_CST);
    if (seq & 1u) return;
    Word values[Count];
    for (unsigned i = 0; i < Count; ++i)
        values[i] = __atomic_load_n(&total[i], __ATOMIC_SEQ_CST);
    if (seq != __atomic_load_n(&sequence, __ATOMIC_SEQ_CST) ||
        reg != __atomic_load_n(&registrations, __ATOMIC_ACQUIRE)) return;
    char buf[384];
    const int used = snprintf(buf, sizeof(buf),
        "v=1 clock=%u ms=%u reg=%u n=%llu sent=%llu done=%llu ws=%llu ext=%llu "
        "miss=%llu poll=%llu slow16=%llu fw=%llu fw4=%llu end=1",
        clockId, ms, reg, seq / 2, values[Sent], values[Done], values[Ws], values[Ext],
        values[Miss], values[Poll], values[Slow16], values[Fw], values[Fw4]);
    if (used > 0 && size_t(used) < sizeof(buf))
        (void)platform->setProperty("MojitoGpuProof", buf);
}
