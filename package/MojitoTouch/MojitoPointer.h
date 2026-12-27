// SPDX-License-Identifier: BSD-2-Clause-Patent
// Transform a single validated landscape frame into ordinary display-local pointer reports.
// No hardware access. The caller owns one instance, submits valid complete frames
// in order and calls tick() when the controller is silent.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "TouchGesture.h"

namespace mojito_pointer {
constexpr unsigned width=3840, height=2560, maxIds=10;
constexpr uint64_t timeoutMs=150;
static_assert(pianotouch::kPointerBytes==7 && pianotouch::kMaxReportBytes==8,"pointer ABI");
struct Finger { unsigned id; int32_t x,y; };
struct Packet { unsigned n; uint8_t r[pianotouch::kMaxReports][7]; };
struct Bridge {
    pianotouch::Gesture gesture{};
    uint32_t ages[maxIds]{};
    uint64_t last=0;
    unsigned ids=0;
    bool blocked=false, live=false;
    void reset() {
        pianotouch::GestureConfig c{};
        c.gestures=true; c.minFrames=2; c.holdMs=500; c.slopPx=48;
        c.dragDelayMs=80; c.scrollPx=4; c.pinch=0;
        pianotouch::gestureReset(gesture,c);
        for (auto &a:ages) a=0;
        last=0; ids=0; blocked=live=false;
    }
    static void pack(const pianotouch::GestureOut &events,Packet &o) {
        o.n=0;
        for(unsigned i=0;i<events.n && i<pianotouch::kMaxReports;++i) {
            uint8_t row[pianotouch::kMaxReportBytes]{};
            pianotouch::pointerReport(events.r[i],width,height,false,row);
            for (unsigned x=0;x<7;++x) o.r[i][x]=row[x];
            ++o.n;
        }
    }
    void cancel(uint64_t now,Packet &o) {
        // Missing frames are not evidence of a tap. Only an outstanding drag gets released.
        pianotouch::GestureOut events{};
        pianotouch::gestureCancel(gesture,events,now>=last?now:last);
        pack(events,o);
        reset();
        blocked=true;
    }
    void tick(uint64_t now,Packet &o) {
        o.n=0;
        if(live && (now<last || now-last>=timeoutMs)) cancel(now,o);
    }
    bool accept(const Finger *f,unsigned count,uint64_t now,Packet &o) {
        o.n=0;
        if(count>maxIds || (count && !f) || now<last || (live && now==last)) {
            cancel(now,o);return false;
        }
        unsigned mask=0;
        for (unsigned i=0;i<count;++i) {
            if(f[i].id==0 || f[i].id>maxIds || (mask & (1u<<(f[i].id-1))) ||
               f[i].x<0 || f[i].x>=int32_t(width) || f[i].y<0 || f[i].y>=int32_t(height)) {
                cancel(now,o);return false;
            }
            mask|=1u<<(f[i].id-1);
        }
        if(live && now-last>=timeoutMs) cancel(now,o);
        if(blocked) { if(!count) reset(); return true; }
        if(count>=3) { cancel(now,o);return true; }
        // Switching to an unrelated finger in the same frame must not click the previous one.
        if(ids && mask && (!(mask&ids) || (gesture.mode==pianotouch::GestureMode::one &&
                gesture.id1 && !(mask&(1u<<(gesture.id1-1)))))) {
            cancel(now,o);return false;
        }
        for (unsigned j=0;j<maxIds;++j) {
            if (!(mask&(1u<<j))) ages[j]=0;
            else if (ages[j]<UINT32_MAX) ++ages[j];
        }
        pianotouch::GestureContact slots[2]{};
        for(unsigned j=0;j<count;++j)
            slots[j]={uint8_t(f[j].id),false,f[j].x,f[j].y,ages[f[j].id-1]};
        pianotouch::GestureOut events{};
        pianotouch::gestureUpdate(gesture, slots, count, now, events);
        pack(events,o);
        last=now; ids=mask;live=count!=0;
        return true;
    }
};
} // namespace mojito_pointer
