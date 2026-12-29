// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB322FC Adreno 830 startup thread: runs S0..S10 bring-up on a dedicated kernel
// thread and registers the deferred AGXAccelerator once NativeAdrenoGpuPublished is live.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>

#include "NativeAdrenoPublish.h"
#include "Tb322fcA830.h"
#include "MojitoA830Policy.hpp"

extern "C" bool mojito_a830_stage_firmware(void);
extern "C" {
extern volatile int native_gpu_addon_files, native_gpu_addon_same, native_gpu_addon_written;
extern volatile int native_gpu_addon_failed, native_gpu_addon_error;
extern volatile int native_gpu_bundle_protected, native_gpu_bundle_protect_error;
extern volatile int native_gpu_addon_stage, native_gpu_addon_status, native_gpu_bundle_system_view;
}

extern kmod_info_t g_kernel_kmod_info;
extern "C" void tb322fc_a830_accel_meta_init(void) __asm__("__GLOBAL__sub_I_Tb322fcA830Accel.cpp");
extern "C" IOService *tb322fc_a830_accel_allocate(void);
extern "C" uint32_t tb322fc_a830_accel_instance_size(void);

namespace {

uint32_t gStarted = 0;
uint32_t gAccelRegistered = 0;
const OSMetaClass *gA830AccelParent = nullptr;

bool registerAccelerator(void)
{
    if (__atomic_load_n(&gAccelRegistered, __ATOMIC_ACQUIRE)) {
        return true;
    }
    IOService *published = native_adreno_published_service();
    if (!published) {
        printf("TB322FC A830: NativeAdrenoGpuPublished unavailable; skipping AGXAccelerator\n");
        return false;
    }

    const OSSymbol *accName = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
    OSReturn gfxLoad = kOSReturnSuccess;
    for (unsigned attempt = 0; !accMeta && attempt < 20; ++attempt) {
        gfxLoad = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        accMeta = accName ? OSMetaClass::getMetaClassWithName(accName) : nullptr;
        if (!accMeta) {
            IOSleep(250);
        }
    }
    if (accName) {
        accName->release();
    }
    const uint32_t parentSize = accMeta ? accMeta->getClassSize() : 0u;
    const uint32_t ownSize = tb322fc_a830_accel_instance_size();
    printf("TB322FC A830: IOAccelerator load=%x meta=%p size=0x%x (own=0x%x)\n",
           gfxLoad, accMeta, parentSize, ownSize);
    if (!accMeta || parentSize > ownSize) {
        printf("TB322FC A830: IOAccelerator parent unavailable or oversized\n");
        return false;
    }

    const OSSymbol *own=OSSymbol::withCString("AGXAccelerator");
    if(!own) return false;
    const bool conflict=OSMetaClass::getMetaClassWithName(own)!=nullptr;
    own->release();
    if(conflict) {
        printf("Y9V duplicate accelerator class, registration declined\n");
        return false;
    }
    gA830AccelParent = accMeta;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        printf("TB322FC A830: AGXAccelerator preModLoad failed\n");
        return false;
    }
    tb322fc_a830_accel_meta_init();
    OSReturn postRc = OSMetaClass::postModLoad(handle);
    if (postRc != kOSReturnSuccess) {
        printf("TB322FC A830: AGXAccelerator postModLoad failed %x\n", postRc);
        return false;
    }

    IOService *accel = tb322fc_a830_accel_allocate();
    if (!accel) {
        printf("TB322FC A830: AGXAccelerator alloc failed\n");
        return false;
    }
    const char *step = !accel->init() ? "init" :
                       !accel->attach(published) ? "attach" :
                       !accel->start(published) ? "start" : nullptr;
    if (step) {
        printf("TB322FC A830: AGXAccelerator %s failed\n", step);
        accel->release();
        return false;
    }
    __atomic_store_n(&gAccelRegistered, 1u, __ATOMIC_RELEASE);
    return true;
}

void a830StartThread(void *arg)
{
    const unsigned level = (unsigned)(uintptr_t)arg;
    // Start hardware in parallel with the authenticated root mount. Never
    // publish the accelerator until the macOS-side bundle is in place.
    const IOReturn rc=tb322fc_a830_board_start(level);
    bool registered=false;
    if(rc==kIOReturnSuccess) {
        for (unsigned tick=0;;++tick) {
            const int view=__atomic_load_n(&native_gpu_bundle_system_view,__ATOMIC_ACQUIRE);
            const auto state=mojito830::installed(native_gpu_addon_files,native_gpu_addon_written,
                native_gpu_addon_same,native_gpu_addon_failed,native_gpu_addon_error,
                native_gpu_bundle_protect_error,native_gpu_bundle_protected,
                native_gpu_addon_stage,native_gpu_addon_status,view,tick>=7200u);
            if (state==mojito830::Waiting) {IOSleep(25); continue;}
            if (state==mojito830::Ready) registered=registerAccelerator();
            break;
        }
    }
    // Publish the actual result of registering the accelerator separately
    // from copy submissions. A registered service is not a rendered frame.
    if (IOService *platform=IOService::getPlatform()) {
        (void)platform->setProperty("MojitoAccelRC",static_cast<unsigned long long>(static_cast<unsigned>(rc)),32);
        (void)platform->setProperty("MojitoAccelRegistered",registered?"yes":"no");
    }
    printf("Y9V GPU rc=%x reg=%u files=%d same=%d writes=%d fail=%d err=%d protect=%d perr=%d stage=%d status=%d view=%d\n",
           (unsigned)rc,(unsigned)registered,native_gpu_addon_files,native_gpu_addon_same,
           native_gpu_addon_written,native_gpu_addon_failed,native_gpu_addon_error,
           native_gpu_bundle_protected,native_gpu_bundle_protect_error,native_gpu_addon_stage,
           native_gpu_addon_status,native_gpu_bundle_system_view);
    IOExitThread();
}

}  // namespace

extern "C" const OSMetaClass *native_tb322fc_a830_accel_parent(void)
{
    if (!gA830AccelParent) {
        panic("TB322FC A830: IOAccelerator parent not resolved before AGXAccelerator metaclass init");
    }
    return gA830AccelParent;
}

extern "C" void native_tb322fc_a830_start(void)
{
    unsigned level = 0;
    PE_parse_boot_argn("tb322fc-a830", &level, sizeof(level));
    if (level!=2u) {
        return;
    }
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) {
        return;
    }
    // Called synchronously from bsd_init before the Data owner can retire GpuAddon.
    if(!mojito_a830_stage_firmware()) {
        printf("Y9V GPU firmware unavailable, no GPU start\n");
        return;
    }
    IOThread thr = IOCreateThread(a830StartThread, (void *)(uintptr_t)level);
    if (!thr) printf("Y9V GPU worker unavailable\n");
    printf("TB322FC A830: async bring-up level=%u thread=%p\n", level, (void *)thr);
}
