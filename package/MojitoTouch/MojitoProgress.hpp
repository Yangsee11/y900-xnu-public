// SPDX-License-Identifier: BSD-2-Clause-Patent
// Publish public counters, never window titles, input payloads or paths.
// Called only on the board worker, never in a display or interrupt callback.
#pragma once
#include <IOKit/IOPlatformExpert.h>
#include <libkern/libkern.h>
extern "C" {
extern volatile int native_cryptex_os_stage, native_cryptex_os_status;
extern volatile int native_owner_app_cryptex_stage, native_owner_app_cryptex_status;
extern volatile int native_gpu_addon_stage, native_gpu_addon_status, native_gpu_bundle_system_view;
extern volatile int native_gpu_addon_failed, native_gpu_bundle_protect_error;
}
namespace mojito_progress {
inline int value(const volatile int *p){return __atomic_load_n(p,__ATOMIC_RELAXED);}
inline void publish(unsigned route,unsigned contact,unsigned actions,unsigned failed){
    IOService *platform=IOService::getPlatform();
    if(!platform)return;
    char buf[256];
    const int n=snprintf(buf,sizeof(buf),
        "v=1 os=%d,%d app=%d,%d gpu=%d,%d,%d,%d,%d ui=%u input=%u keys=%u,%u end=1",
        value(&native_cryptex_os_stage),value(&native_cryptex_os_status),
        value(&native_owner_app_cryptex_stage),value(&native_owner_app_cryptex_status),
        value(&native_gpu_addon_stage),value(&native_gpu_addon_status),
        value(&native_gpu_bundle_system_view),value(&native_gpu_addon_failed),
        value(&native_gpu_bundle_protect_error),route,contact,actions,failed);
    if(n>0&&size_t(n)<sizeof(buf))(void)platform->setProperty("MojitoBoot",buf);
}
} // namespace mojito_progress
