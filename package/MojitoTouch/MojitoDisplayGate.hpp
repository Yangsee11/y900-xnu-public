// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
namespace mojito_display {
struct Gate {
    unsigned streak=0,last=0,session=0;
    // WindowServer is required on all routes. A fresh Data volume can
    // show Setup Assistant before Finder and Dock exist. Keep the low
    // three bits of the process scan reserved for desktop diagnostics.
    static unsigned classify(unsigned bits){
        if((bits & ~31u) || !(bits & 1u))return 0;
        if((bits & 7u)==7u)return 1; // WindowServer, Finder and Dock
        if(bits & 16u)return 2;      // Setup Assistant
        if(bits & 8u)return 3;       // loginwindow
        return 0;
    }
    bool update(unsigned t,uint32_t copies,uint32_t flips,unsigned bits){
        const unsigned current=classify(bits);
        // Permit first setup before the desktop delay only after a stable
        // WindowServer route and the same submitted frame threshold.
        const unsigned floor=current==2?15u:45u;
        if(t<floor||copies==~0u||flips==~0u||uint64_t(copies)+flips<3u||!current){
            last=streak=session=0;
            return false;
        }
        if(!last||t!=last+2u||session!=current)streak=0;
        session=current;
        last=t;
        if(streak<4)++streak;
        return streak==4;
    }
};
}
