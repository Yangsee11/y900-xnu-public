// SPDX-License-Identifier: BSD-2-Clause-Patent
// Optional first-run aid. It only observes the already validated local frame.
// Does not consume normal pointer gestures, inspect text, or read another device.
#pragma once
#include "MojitoNvt.h"
namespace mojito_setup {
enum class Key : uint8_t { None, NextField, Accessibility, Bigger, Smaller };
struct Gesture {
    enum State : uint8_t { Clear, Tracking, Held, Releasing, WaitClear };
    State state=WaitClear;
    Key side=Key::None;
    struct Spot {uint16_t x,y; uint8_t id;} origin[3]{};
    uint64_t began=0,last=0,release=0;
    uint16_t mask=0;
    void forget(bool wait=true) {
        side=Key::None;
        state=wait?WaitClear:Clear;
        for(auto &s:origin)s={};
        last=began=release=mask=0;
    }
    void idle(uint64_t now) {
        if(state==Clear || state==WaitClear)return;
        if(now<=last || now-last>=150 || now-began>5000 ||
           (state==Releasing && now-release>420))forget();
    }
    static unsigned delta(unsigned x,unsigned y) {return x>y?x-y:y-x;}
    static Key zone(const MojitoNvtFrame &f) {
        if(f.count!=3)return Key::None;
        const bool left=f.contacts[0].x<1920;
        for(unsigned i=0;i<3;i++){
            auto &p=f.contacts[i];
            if(p.y<1900 || p.y>=2470 || p.x<110 || p.x>=3730 ||
               (left?p.x>=1590:p.x<2250))return Key::None;
            for(unsigned j=0;j<i;j++)
                if(delta(p.x,f.contacts[j].x)<128)return Key::None;
        }
        return left?Key::NextField:Key::Accessibility;
    }
    static bool permitted(unsigned bits) {
        // Display service and Setup Assistant must both be live. No desktop.
        return bits==17u || bits==25u;
    }
    Key frame(const MojitoNvtFrame &f,uint64_t now) {
        idle(now);
        if(!f.count){
            Key result=(state==Held||state==Releasing)?side:Key::None;
            forget(false);return result;
        }
        if(state==WaitClear)return Key::None;
        if(state==Clear){
            // One and two fingers still exclusively belong to the pointer.
            if(f.count<=2)return Key::None;
            side=zone(f);
            if(side==Key::None){forget();return Key::None;}
            for(unsigned i=0;i<3;i++){
                auto &p=f.contacts[i];
                origin[i]={p.x,p.y,p.id};
                mask|=uint16_t(1u<<p.id);
            }
            began=last=now;state=Tracking;
            return Key::None;
        }
        if(f.count>3 || (f.count<3 && state==Tracking)){forget();return Key::None;}
        uint16_t present=0;
        for(unsigned i=0;i<f.count;i++){
            const auto &p=f.contacts[i];
            bool near=false;
            for(auto &s:origin)
                near|=(s.id==p.id && delta(p.x,s.x)<=72 && delta(p.y,s.y)<=72);
            if(!near){forget();return Key::None;}
            present|=uint16_t(1u<<p.id);
        }
        if(present & ~mask){forget();return Key::None;}
        mask=present;last=now;
        if(state==Tracking && now-began>=1200)state=Held;
        if(f.count<3 && state==Held){state=Releasing;release=now;}
        return Key::None;
    }
};
} // namespace mojito_setup
