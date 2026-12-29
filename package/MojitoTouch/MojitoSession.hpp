// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "MojitoReport.h"
#include "MojitoZoom.hpp"
#include "MojitoIrqGate.h"
namespace mojito_session {
struct Worker {
    mojito_irq::Gate gate{};
    mojito_pointer::Stream stream{};
    uint64_t serial=0;
    uint8_t held[7]{};
    unsigned errors=0;
    int last=0;
    mojito_setup::Gesture *optionalKeys=nullptr;
    mojito_setup::Zoom scale{};
    mojito_setup::Key requested=mojito_setup::Key::None;
    void observeSetup(mojito_setup::Gesture *g,bool heldAtStart){
        optionalKeys=g;scale={};
        requested=mojito_setup::Key::None;
        if(optionalKeys)optionalKeys->forget(heldAtStart);
    }
    // One Worker per boot attempt, never recycled following close().
    void reset(bool waitForLift){stream.state.reset();stream.state.blocked=waitForLift;}
    template<class Output> bool submit(Output &dst,const mojito_pointer::Packet& pkt){
        for(unsigned i=0;i<pkt.n;++i){
            const uint8_t *r=pkt.r[i];
            if(!dst.send(r))return false;
            for(unsigned j=0;j<7;++j)held[j]=r[j];
        }
        return true;
    }
    template<class Output> void close(Output &dst) {
        (void)gate.stop();
        observeSetup(nullptr,false);
        // Only a successfully delivered down report is balanced. Never
        // replay failed clicks or wheel motion on teardown.
        if(held[0]){
            held[0]=held[5]=held[6]=0;
            if(!dst.send(held)) (void)dst.send(held);
        }
        stream.state.reset();
    }
    template<class Input,class Output> bool step(Input &source,Output &dst) {
        requested=mojito_setup::Key::None;
        if(!gate.ready)return false;
        const int edge=source.edge();
        if(edge<0){last=-10;close(dst);return false;}
        mojito_pointer::Packet pkt{};
        if(!edge){
            uint64_t t=dst.now();
            if(gate.idle(t)!=mojito_irq::Action::tick){last=-11;close(dst);return false;}
            stream.tick(t,pkt);
            if(optionalKeys){
                optionalKeys->idle(t);
                if(!stream.state.live)scale={};
            }
        }else{
            // serial is assigned once, only to a verified, cleared edge.
            uint8_t raw[110]={};
            bool success=source.frame(raw);
            uint64_t t=dst.now();
            if(gate.edge(++serial,t,success)!=mojito_irq::Action::receive){last=-12;close(dst);return false;}
            if(optionalKeys){
                MojitoNvtFrame observed{};
                last=stream.receive(raw,sizeof(raw),t,pkt,&observed);
                if(last){optionalKeys->forget();scale={};}
                else {
                    requested=optionalKeys->frame(observed,t);
                    const auto &g=stream.state.gesture;
                    const bool pinching=g.mode==pianotouch::GestureMode::pinch&&observed.count==2;
                    const auto z=scale.sample(pinching,g.zoomSum,t);
                    if(requested==mojito_setup::Key::None)requested=z;
                }
            }else last=stream.receive(raw,sizeof(raw),t,pkt);
            errors=last?errors+1u:0u;
        }
        if(!submit(dst,pkt)){last=-13;close(dst);return false;}
        if(errors>=8 || last==MOJITO_NVT_WDT){close(dst);return false;}
        return true;
    }
};
} // namespace mojito_session
