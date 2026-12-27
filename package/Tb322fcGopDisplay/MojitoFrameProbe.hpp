// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
// Boot-lifetime diagnostics for the single Y900 GOP display. No object pointers retained.
namespace y9t {
enum Metric : unsigned {
    Accepted, Blanks, Rejected, Copy, TransferOK, TransferFailed, EnterParent, ReturnParent,
    Kick, BusyKick, NotReady, NoHead, HeadRejected, Cancelled, QueueState,
    Capability, Keys, RegisterMask, Dispatch, Dispatched, Held,
    WithRef, EmptyRef, SendReturned, SendError, LastCode,
    Armed, Fired, Stopped, Missed, TimerMade, SyncCall, SyncReturn,
    Samples, Latest, LitInput, LitOutput, ChangedDuringCopy, StableMismatch, LitChanged,
    Count
};
void configure();
bool sharedQueue();
void mark(Metric);
void queue(unsigned depth, bool busy);
void beforeSend(const void *reference);
void afterSend(unsigned status);
void validation(bool accepted, unsigned reason);
bool sampling();
void observe(unsigned src, unsigned dst, bool changedDuringCopy, bool mismatch);
}
