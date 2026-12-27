// Pure offline policy. No pin operations or assumptions about interrupt APIs.
// A trusted single-threaded source must assign one nonzero serial to each
// actual edge, including transfer failures. Re-delivery keeps that serial.
// A serial synthesized per callback instead defeats duplicate detection.
#pragma once
#include "MojitoNvt.h"

namespace mojito_irq {
enum class Action : uint8_t { receive, tick, cancel, disabled };
struct Gate {
    uint64_t lastSerial=0, lastTime=0;
    bool ready=false;
    // This validates the supplied observations only. Device identity, resource
    // ownership, power and panel selection are separate preconditions.
    // Use after setup, before the first frame. Shut down any previous stream
    // and submit its outstanding release before creating a new session.
    bool start(const uint8_t* trim, size_t trimLen, const uint8_t* fw,
               size_t fwLen, uint8_t wantedVersion) {
        if (ready || lastSerial) return false;
        ready=mojito_nvt_trim_matches(trim,trimLen) && fwLen>=14 &&
              mojito_nvt_fwinfo_format16(fw,fwLen) && fw[0]==wantedVersion &&
              unsigned(fw[0])+fw[1]==255u;
        return ready;
    }
    // nowMs is the monotonic time of dispatch, not a stale timestamp from
    // the queue. The first edge in this session must be numbered one.
    Action edge(uint64_t serial,uint64_t nowMs,bool transportOK) {
        if (!ready) return Action::disabled;
        if (!serial || nowMs<lastTime || serial<lastSerial) {
            ready=false;
            return Action::cancel;
        }
        lastTime=nowMs;
        if (serial==lastSerial) return Action::tick;
        bool gap=serial-lastSerial!=1;
        lastSerial=serial;
        return transportOK && !gap ? Action::receive : Action::cancel;
    }
    Action idle(uint64_t nowMs) {
        if (!ready) return Action::disabled;
        if (nowMs<lastTime) {
            ready=false;
            return Action::cancel;
        }
        lastTime=nowMs;
        return Action::tick;
    }
    Action stop() {
        ready=false;
        return Action::cancel;
    }
};
}
