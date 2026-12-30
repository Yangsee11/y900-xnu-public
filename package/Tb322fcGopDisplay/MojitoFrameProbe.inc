// SPDX-License-Identifier: BSD-2-Clause-Patent
// Included once by GopDisplaySupport.cpp. Read only counters in the thread call.
// A quiet compositor must still produce snapshots after its last validation.
#include <IOKit/IOPlatformExpert.h>
extern "C" void mojito_gpu_publish(IOService *, unsigned, unsigned);

// All inputs already exist in the board's ArmCpu, UFS and display archives.
// Read these counters only on the delayed thread call, never from the swap path.
extern "C" {
extern volatile uint32_t armcpu_smp_requested, armcpu_smp_running, armcpu_cpu_init_completed;
extern volatile uint32_t armcpu_smp_step[8];
extern volatile int32_t armcpu_smp_psci_rc[8];
extern volatile uint32_t native_legacy_swapstat[16], native_legacy_formats[10], native_legacy_direct[14];
extern volatile uint64_t native_ufs_verified_blocks, native_ufs_read_ticks, native_ufs_verify_ticks;
extern volatile uint64_t native_ufs_block_failures, native_ufs_store_rd_ops, native_ufs_store_wr_ops;
}
extern volatile uint64_t gCopyCount, gCopyTicksLast, gCopyTicksMax, gCopyTicksSum, gCopyBytesLast;

namespace y9t {
namespace {
thread_call_t diagTimer;
uint64_t diagOrigin;

unsigned long long diagUs(uint64_t ticks)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(ticks, &ns);
    return static_cast<unsigned long long>(ns / 1000);
}

unsigned long long diagRead(const volatile uint64_t &value)
{
    return static_cast<unsigned long long>(__atomic_load_n(&value, __ATOMIC_RELAXED));
}

void publishDiag(unsigned ms)
{
    IOService *platform = IOService::getPlatform();
    if (!platform) return;
    // Values may straddle one in-flight operation. 'sec' counts initial secondary
    // starts only. 'req' is boolean. Use hw.activecpu for the online count.
    // 'done' is retirements, not direct flips or panel refresh. UFS refers to
    // root-image transport and verification time, summed across concurrent work.
    char buf[768];
    const int used = snprintf(buf, sizeof(buf),
        "v=2 ms=%u req=%u sec=%u init=%u step=%u,%u,%u,%u,%u,%u,%u,%u psci=%d,%d,%d,%d,%d,%d,%d,%d "
        "copy=%llu total_us=%llu last_us=%llu max_us=%llu bytes=%llu ok=%u done=%u "
        "bgra=%u bga=%u half=%u waits=%u wait_us=%u wait_max=%u "
        "blocks=%llu read_us=%llu check_us=%llu err=%llu sr=%llu sw=%llu end=1",
        ms, armcpu_smp_requested, armcpu_smp_running, armcpu_cpu_init_completed,
        armcpu_smp_step[0], armcpu_smp_step[1], armcpu_smp_step[2], armcpu_smp_step[3],
        armcpu_smp_step[4], armcpu_smp_step[5], armcpu_smp_step[6], armcpu_smp_step[7],
        armcpu_smp_psci_rc[0], armcpu_smp_psci_rc[1], armcpu_smp_psci_rc[2], armcpu_smp_psci_rc[3],
        armcpu_smp_psci_rc[4], armcpu_smp_psci_rc[5], armcpu_smp_psci_rc[6], armcpu_smp_psci_rc[7],
        diagRead(gCopyCount), diagUs(diagRead(gCopyTicksSum)), diagUs(diagRead(gCopyTicksLast)),
        diagUs(diagRead(gCopyTicksMax)), diagRead(gCopyBytesLast), native_legacy_swapstat[0], native_legacy_swapstat[11],
        native_legacy_formats[0], native_legacy_formats[1], native_legacy_formats[2],
        native_legacy_direct[9], native_legacy_direct[10], native_legacy_direct[11],
        diagRead(native_ufs_verified_blocks), diagUs(diagRead(native_ufs_read_ticks)),
        diagUs(diagRead(native_ufs_verify_ticks)), diagRead(native_ufs_block_failures),
        diagRead(native_ufs_store_rd_ops), diagRead(native_ufs_store_wr_ops));
    if (used > 0 && size_t(used) < sizeof(buf)) (void)platform->setProperty("MojitoDiag", buf);
    mojito_gpu_publish(platform, 2u, ms);
}

void diagSchedule(unsigned delayMs)
{
    uint64_t delay = 0;
    nanoseconds_to_absolutetime(1000000ULL * delayMs, &delay);
    (void)thread_call_enter_delayed(diagTimer, mach_absolute_time() + delay);
}

void diagPoll(thread_call_param_t, thread_call_param_t)
{
    const auto ms = diagUs(mach_absolute_time() - diagOrigin) / 1000;
    if (ms > 2400000) return;
    publishDiag(static_cast<unsigned>(ms));
    // No catch-up bursts after a delayed callback. Cover a 30-minute Aqua
    // session plus startup. This timer neither samples pixels nor prints logs.
    if (ms < 2400000) diagSchedule(5000);
}

void startDiag(unsigned v)
{
    unsigned touch = 0;
    if (v != 2 || !PE_parse_boot_argn("y9p", &touch, sizeof(touch)) || touch != 2) return;
    diagTimer = thread_call_allocate_with_options(diagPoll, nullptr, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
    if (!diagTimer) return;
    diagOrigin = mach_absolute_time();
    diagSchedule(1000);
}
}
}

extern "C" void mojito_a830_metrics(unsigned ms);
namespace y9t {
namespace {
unsigned values[Count], currentMode, once, started, done;
thread_call_t timer;
uint64_t origin;
unsigned nextIndex;
constexpr unsigned offsetsMs[] = {250, 2000, 5000, 10000, 30000, 60000};

unsigned readMetric(Metric key) {return __atomic_load_n(&values[key], __ATOMIC_RELAXED);}
void writeMetric(Metric key, unsigned n) {__atomic_store_n(&values[key], n, __ATOMIC_RELAXED);}
unsigned mode() {return __atomic_load_n(&currentMode, __ATOMIC_ACQUIRE);}

void schedule()
{
    uint64_t interval = 0;
    nanoseconds_to_absolutetime(1000000ULL * offsetsMs[nextIndex], &interval);
    (void)thread_call_enter_delayed(timer, origin + interval);
}

void snapshot(thread_call_param_t, thread_call_param_t)
{
    // All counters are cumulative. Different fields can straddle one in-flight operation.
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - origin, &ns);
    const unsigned ms = unsigned(ns / 1000000ULL);
    mojito_a830_metrics(ms);
    if (mode() == 1u) mojito_gpu_publish(IOService::getPlatform(), 1u, ms);
    const unsigned q = readMetric(QueueState);
    const unsigned pixel = readMetric(Latest);
    printf("Y9T swap ms=%u ok=%u blank=%u rej=%u cpu=%u xfer=%u fail=%u enter=%u done=%u\n",
        ms, readMetric(Accepted), readMetric(Blanks), readMetric(Rejected), readMetric(Copy),
        readMetric(TransferOK), readMetric(TransferFailed), readMetric(EnterParent), readMetric(ReturnParent));
    printf("Y9T queue ms=%u depth=%u busy=%u kick=%u held=%u gate=%u none=%u head=%u cancel=%u\n",
        ms, q >> 1, q & 1u, readMetric(Kick), readMetric(BusyKick), readMetric(NotReady),
        readMetric(NoHead), readMetric(HeadRejected), readMetric(Cancelled));
    printf("Y9T info ms=%u mode=%u ask=%u keys=%u tag=%u call=%u ret=%u held=%u\n",
        ms, mode(), readMetric(Capability), readMetric(Keys), readMetric(RegisterMask),
        readMetric(Dispatch), readMetric(Dispatched), readMetric(Held));
    printf("Y9T send ms=%u ref=%u empty=%u ret=%u err=%u last=%u\n",
        ms, readMetric(WithRef), readMetric(EmptyRef), readMetric(SendReturned), readMetric(SendError), readMetric(LastCode));
    printf("Y9T sync ms=%u made=%u arm=%u fire=%u stop=%u late=%u call=%u ret=%u\n",
        ms, readMetric(TimerMade), readMetric(Armed), readMetric(Fired), readMetric(Stopped),
        readMetric(Missed), readMetric(SyncCall), readMetric(SyncReturn));
    printf("Y9T rgb ms=%u n=%u src=%u dst=%u lit=%u out=%u tear=%u diff=%u change=%u\n",
        ms, readMetric(Samples), pixel >> 8, pixel & 255u, readMetric(LitInput), readMetric(LitOutput),
        readMetric(ChangedDuringCopy), readMetric(StableMismatch), readMetric(LitChanged));
    if (++nextIndex < sizeof(offsetsMs) / sizeof(offsetsMs[0])) schedule();
    else __atomic_store_n(&done, 1u, __ATOMIC_RELEASE);
}
}

void configure()
{
    if (__atomic_exchange_n(&once, 1u, __ATOMIC_ACQ_REL)) return;
    unsigned v = 0;
    if (!PE_parse_boot_argn("y9t", &v, sizeof(v)) || (v != 1 && v != 2)) return;
    // This driver is built in. A single call is reused, never bound to a dying IOService.
    timer = thread_call_allocate_with_options(snapshot, nullptr, THREAD_CALL_PRIORITY_KERNEL, THREAD_CALL_OPTIONS_ONCE);
    __atomic_store_n(&currentMode, v, __ATOMIC_RELEASE);
    startDiag(v);
    printf("Y9T start mode=%u timer=%u\n", v, unsigned(timer != nullptr));
}

void mark(Metric key)
{
    if (mode()) (void)__atomic_fetch_add(&values[key], 1u, __ATOMIC_RELAXED);
}
bool sharedQueue()
{
    mark(Capability);
    // The inherited slot returns true. The trial uses the classic transport advertised at slot 320.
    return mode() != 2;
}
void queue(unsigned depth, bool busy)
{
    if (mode()) writeMetric(QueueState, (depth << 1) | unsigned(busy));
}
void beforeSend(const void *reference)
{
    if (!mode()) return;
    uint64_t word = 0;
    if (reference) __builtin_memcpy(&word, reference, sizeof(word));
    // Ignore the two IOKit flags. Never print, retain or dereference the port.
    mark((word & ~3ULL) ? WithRef : EmptyRef);
}
void afterSend(unsigned status)
{
    mark(SendReturned);
    if (status && mode()) {mark(SendError); writeMetric(LastCode, status);}
}
void validation(bool accepted, unsigned reason)
{
    if (!mode()) return;
    mark(!accepted ? Rejected : (reason == 5 ? Blanks : Accepted));
    if (!timer || __atomic_exchange_n(&started, 1u, __ATOMIC_ACQ_REL)) return;
    origin = mach_absolute_time();
    schedule();
}
bool sampling()
{
    return mode() && timer && !__atomic_load_n(&done, __ATOMIC_ACQUIRE);
}
void observe(unsigned src, unsigned dst, bool changedDuringCopy, bool mismatch)
{
    if (!sampling()) return;
    const unsigned prev = __atomic_exchange_n(&values[Latest], (src << 8) | dst, __ATOMIC_RELAXED);
    if (readMetric(Samples) && (prev >> 8) != src) mark(LitChanged);
    if (src) mark(LitInput);
    if (dst) mark(LitOutput);
    if (changedDuringCopy) mark(ChangedDuringCopy);
    if (mismatch) mark(StableMismatch);
    mark(Samples);
}
}
