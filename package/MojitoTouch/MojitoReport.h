// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "MojitoPointer.h"
#include "MojitoNvt.h"
namespace mojito_pointer {
static_assert(MOJITO_NVT_WIDTH == width && MOJITO_NVT_HEIGHT == height &&
              MOJITO_NVT_MAX_CONTACTS == maxIds, "wrong board");
struct Stream {
    Bridge state{};
    // 'batch' is always valid after return, including an outstanding release on error.
    // SPI transfer errors call loss(); an absent interrupt calls tick().
    // Host integration must not interpret an absent frame as a finger lift.
    int receive(const uint8_t *rx, size_t bytes, uint64_t now, Packet& batch, MojitoNvtFrame *observed=nullptr) {
        MojitoNvtFrame f{};
        int status=mojito_nvt_decode_irq(rx,bytes,&f);
        if(status!=MOJITO_NVT_OK) { loss(now,batch); return status; }
        // A mixed FD/FE prefix is undocumented. A valid sum does not make
        // it a reliable lift. Discard without trying to reset the panel.
        bool ambiguous=true;
        for(unsigned i=2;i<8;++i) if(rx[i]!=0xfd && rx[i]!=0xfe) ambiguous=false;
        if(ambiguous) { loss(now,batch); return -2; }
        Finger slots[maxIds]{};
        for (unsigned i=0;i<f.count;++i)
            slots[i]={f.contacts[i].id, f.contacts[i].x, f.contacts[i].y};
        if(!state.accept(slots,f.count,now,batch)) return -1;
        if(observed)*observed=f;
        return MOJITO_NVT_OK;
    }
    void loss(uint64_t now, Packet& batch) { state.cancel(now,batch); }
    void tick(uint64_t now, Packet& batch) { state.tick(now,batch); }
};
} // namespace mojito_pointer
