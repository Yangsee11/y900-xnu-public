// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB522FU 26C5035r. All counts refer to the local 13-record hardware addon.
#pragma once
#include <stdint.h>
#include "Tb322fcGpuInputs.h"
namespace mojito830 {
enum Path { Disabled=0, Software=1, Hardware=2 };
enum State { Failed=-1, Waiting=0, Ready=1 };
static inline Path path(unsigned level,unsigned metal,unsigned addon,unsigned systemView,unsigned soft) {
    if (level==2 && metal==1 && addon==1 && systemView==1 && !soft) return Hardware;
    if (!level && !metal && soft==1) return Software;
    return Disabled;
}
// In this build only the four public-facing GPU bundle files, the publish
// marker and three software plugin files have a protection pass. The four
// OEM firmware files and APFS utility are counted only in the install tally.
static inline State installed(int files,int written,int same,int failures,int error,
                              int protectError,int protectedCount,int stage,int status,int view,bool expired) {
    if (failures || error || protectError || files < -1 || files>13 ||
        protectedCount<0 || protectedCount>27 || written<0 || written>13 ||
        same<0 || same>13 || written+same>13 || (view!=0 && view!=1)) return Failed;
    if (stage==5 && !status && view==1 && files==13 && written+same==13 && protectedCount==27)
        return Ready;
    return expired ? Failed : Waiting;
}
static inline bool gpuIrq(uint32_t id) {
    if (id==TB322FC_GPU_IRQ_GPU || id==TB322FC_GPU_IRQ_CX_HOST ||
        id==TB322FC_GPU_IRQ_HFI || id==TB322FC_GPU_IRQ_GMU || id==TB322FC_GPU_IRQ_SMMU_GLOBAL) return true;
    constexpr uint32_t banks[]=TB322FC_GPU_IRQ_SMMU_CB;
    for (uint32_t i: banks) if (id==i) return true;
    return false;
}
static constexpr uint32_t sizeAt(unsigned i) {
    return i==0 ? 88896u : i==1 ? 111892u : i==2 ? 25340u : i==3 ? 12088u : 0u;
}
// All loads are synchronous, before bsd_init returns to the Data installer.
// A complete set of owned buffers lives as long as the GPU. Never keep a
// pointer into the boot addon's releasable RAM.
template<class Loader> static bool stage(const Loader &loader,uint8_t *(&out)[4]) {
    for(unsigned i=0;i<4;++i) if(out[i])return false;
    uint8_t *candidate[4]={};
    uint32_t size[4]={};
    for(unsigned i=0;i<4;++i) {
        const int rc=loader.load(i,&candidate[i],&size[i]);
        if(rc!=0 || !candidate[i] || size[i]!=sizeAt(i)) {
            for(unsigned k=0;k<=i;++k)
                if(candidate[k])loader.release(candidate[k],size[k]);
            return false;
        }
    }
    for(unsigned i=0;i<4;++i) out[i]=candidate[i];
    return true;
}
}
