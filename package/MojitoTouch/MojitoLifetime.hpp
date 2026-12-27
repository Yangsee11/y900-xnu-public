// SPDX-License-Identifier: BSD-2-Clause-Patent
// A PM callback and the worker serialize only the bounded bus operations.
// Never submit HID, wait for the next edge or sleep through firmware startup
// with this lock held. Synchronous notifier removal precedes unmapping.
#pragma once
#include <stdint.h>
namespace mojito_link {
template<class PinsType,class Mutex> struct Lease {
    PinsType& lines;
    Mutex& mutex;
    uint32_t stopped=0;
    bool running() const {return !__atomic_load_n(&stopped,__ATOMIC_ACQUIRE);}
    template<class Op> bool use(const Op &op){
        mutex.enter();
        bool ok=running() && op();
        mutex.leave();
        return ok;
    }
    void stop(bool removed){
        __atomic_fetch_or(&stopped,removed?3u:1u,__ATOMIC_ACQ_REL);
        mutex.enter();
        if(__atomic_load_n(&stopped,__ATOMIC_ACQUIRE)&2u)lines.active=false;
        else lines.release();
        mutex.leave();
    }
    void wait(unsigned ms){if(running())lines.wait(ms);}
    bool claim(){
        if(!use([&](){return lines.sampleIdle();}))return false;
        wait(1);
        return use([&](){return lines.activate();});
    }
    bool page(uint32_t addr){return use([&](){return lines.page(addr);});}
    bool put(uint32_t a,const uint8_t *p,unsigned n){return use([&](){return lines.put(a,p,n);});}
    bool read(uint32_t a,uint8_t *p,unsigned n){return use([&](){return lines.read(a,p,n);});}
    bool armInput(bool &hold){return use([&](){return lines.armInput(hold);});}
    bool frame(uint8_t (&rx)[110]){return use([&](){return lines.frame(rx);});}
    int edge(){
        mutex.enter();
        int e=running()?lines.edge():-1;
        mutex.leave();
        return e;
    }
};
} // namespace mojito_link
