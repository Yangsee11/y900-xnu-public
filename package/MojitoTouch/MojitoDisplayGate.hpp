// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <stdint.h>
namespace mojito_display {
struct Gate {
    unsigned streak=0,last=0;
    // Poll every two seconds after the initial boot delay. Require
    // simultaneous observations, never accumulate bits across scans.
    bool update(unsigned t,uint32_t copies,uint32_t flips,unsigned desktop){
        if(!t||t<45||copies==~0u||flips==~0u||
           uint64_t(copies)+flips<3u||desktop!=7u){last=streak=0;return false;}
        if(!last || t!=last+2u)streak=0;
        last=t;
        if(streak<4)++streak;
        return streak==4;
    }
};
}
