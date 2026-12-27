// SPDX-License-Identifier: BSD-2-Clause-Patent
// Five lines only: 48,49,50,51,162. No output on the interrupt pin,
// panel reset, power, serial-engine, GIC or clock-controller access.
#pragma once
#include <stdint.h>
namespace mojito_link {
enum Line : unsigned { Miso=0,Mosi=1,Clk=2,Select=3,Irq=4 };
enum Reg : unsigned { Config=0,Level=4,Event=8,Pending=12 };
constexpr unsigned profiles[5]={0x081,0x281,0x381,0x303,0x003};
template<class Port> struct Pins {
    Port& io;
    uint32_t saved[5]{},irqSaved=0,latch[5]{};
    bool active=false;
    uint32_t target(unsigned p) const{return (saved[p]&~0x3ffu)|profiles[p];}
    // SM8750 TLMM: leave the interrupt masked. Latch falling edges in
    // the raw status register, without any routing or wake-source changes.
    uint32_t edges() const{return (irqSaved&~31u)|0x1au;}
    bool owned(){
        if(!active || io.read(Irq,Event)!=edges())return false;
        for(unsigned p=0;p<5;p++)if(io.read(p,Config)!=target(p))return false;
        return true;
    }
    // Stop codes retain the failed check and line index, never MMIO contents.
    unsigned issue=0;
    uint32_t routes[5]{};
    bool fail(unsigned why){issue=why;return false;}
    bool sampleIdle(){
        issue=0;
        if(active)return fail(199);
        for(unsigned p=0;p<5;++p){
            const uint32_t cfg=io.read(p,Config),mux=(cfg>>2)&15u;
            const uint32_t route=io.read(p,Event);
            if(cfg==~0u||route==~0u)return fail(200+p);
            if((cfg&0x1800u)==0x800u)return fail(210+p);
            if(mux)return fail(300+16*p+mux);
            if(cfg&0x200u)return fail(230+p);
            if(route&0x91u)return fail(240+p);
            if(p==Irq)irqSaved=route;
            routes[p]=route;saved[p]=cfg;
            if(p==Mosi||p==Clk||p==Select){
                uint32_t level=io.read(p,Level);
                if(level==~0u)return fail(260+p);
                latch[p]=level&2u;
            }
        }
        return unchanged(saved[Select]);
    }
    bool unchanged(uint32_t selectCfg){
        if(io.read(Irq,Pending)&1u)return fail(250);
        for(unsigned p=0;p<5;++p){
            if(io.read(p,Config)!=(p==Select?selectCfg:saved[p])||
               io.read(p,Event)!=routes[p])return fail(270+p);
            if(p==Mosi||p==Clk||p==Select){
                uint32_t v=io.read(p,Level);
                if(v==~0u||(v&2u)!=latch[p])return fail(280+p);
            }
        }
        return true;
    }
    bool selectHigh(){
        const uint32_t v=io.read(Select,Level);
        return v!=~0u&&(v&1u);
    }
    // The touch CS starts as a GPIO input on this path. Never make a
    // selected peripheral an output. Try only a weak passive input bias
    // after two quiet snapshots. An externally held-low line still fails.
    bool checkSelect(){
        const uint32_t prev=saved[Select];
        if(selectHigh())return unchanged(prev)&&selectHigh() ? true : fail(issue?issue:251);
        if((prev&3u)>1u || latch[Select]!=0)return fail(251);
        if(!unchanged(prev))return false;
        const uint32_t bias=prev|3u;
        io.write(Select,Config,bias);
        bool ok=true;
        for(unsigned n=0;n<16;++n){
            io.pace();
            if(!unchanged(bias)){ok=false;break;}
            if(n>=8&&!selectHigh()){ok=fail(252);break;}
        }
        if(!ok&&io.read(Select,Config)==bias && io.read(Select,Event)==routes[Select]){
            io.write(Select,Config,prev);
            if(io.read(Select,Config)!=prev)issue=253;
        }
        return ok;
    }
    bool claim(){
        if(!sampleIdle())return false;
        io.wait(1);
        return activate();
    }
    bool activate(){
        if(active)return fail(199);
        if(!unchanged(saved[Select])||!checkSelect())return false;
        active=true;
        io.write(Select,Level,2);io.write(Clk,Level,0);io.write(Mosi,Level,0);
        io.write(Select,Config,target(Select));
        io.write(Miso,Config,target(Miso));
        io.write(Mosi,Config,target(Mosi));
        io.write(Clk,Config,target(Clk));
        io.write(Irq,Config,target(Irq));
        io.write(Irq,Event,edges());
        io.write(Irq,Pending,0);
        io.pace();
        if(!owned()){
            issue=255;
            for(unsigned p=0;p<5;++p)if(io.read(p,Config)!=target(p)){issue=290+p;break;}
            release();return false;
        }
        return true;
    }
    void release(){
        if(!active)return;
        active=false;
        if(io.read(Irq,Event)==edges() && io.read(Irq,Config)==target(Irq)){
            io.write(Irq,Pending,0);
            io.write(Irq,Event,irqSaved);
            io.write(Irq,Config,saved[Irq]);
        }
        const unsigned order[]={Select,Clk,Mosi,Miso};
        for(unsigned p:order){
            if(io.read(p,Config)!=target(p))continue; // another client changed it
            if(p==Select)io.write(Select,Level,2);
            io.write(p,Config,saved[p]);
            if(p!=Miso)io.write(p,Level,latch[p]);
        }
    }
    // Return a single event only after observing and clearing the latch.
    int edge(){
        if(!owned())return -1;
        uint32_t pending=io.read(Irq,Pending);
        if(pending==~0u)return -1;
        if(!(pending&1u))return 0;
        io.write(Irq,Pending,0);
        return io.read(Irq,Pending)&1u?-1:1;
    }
    void wait(unsigned ms){io.wait(ms);}
    bool armInput(bool &waitForLift){
        if(!owned())return false;
        // Do not use contacts present during initialization. If any startup
        // edge was observed (or IRQ stays low), require a validated empty frame.
        waitForLift=(io.read(Irq,Pending)&1u) || !(io.read(Irq,Level)&1u);
        io.write(Irq,Pending,0);
        return !(io.read(Irq,Pending)&1u);
    }
    uint8_t shift(uint8_t tx,bool sample){
        uint8_t value=0;
        for(unsigned bit=0;bit<8;++bit){
            io.write(Mosi,Level,(tx&(128u>>bit))?2u:0u);io.pace();
            io.write(Clk,Level,2);io.pace();
            if(sample)value=uint8_t((uint32_t(value)<<1)|(io.read(Miso,Level)&1u));
            io.write(Clk,Level,0);io.pace();
        }
        return value;
    }
    void begin(){io.write(Select,Level,0);io.pace();}
    void end(){io.pace();io.write(Select,Level,2);io.pace();}
    bool page(uint32_t addr) {
        if(addr>=0x800000u||!owned())return false;
        begin();
        (void)shift(255,false);(void)shift(uint8_t(addr>>15),false);(void)shift(uint8_t(addr>>7),false);
        end();return true;
    }
    bool put(uint32_t addr,const uint8_t *src,unsigned bytes) {
        if(!src||!bytes||bytes>1024||addr>0x800000u-bytes||!page(addr))return false;
        begin();
        (void)shift(uint8_t(0x80u|(addr&127u)),false);
        for(unsigned i=0;i<bytes;++i)(void)shift(src[i],false);
        end();return true;
    }
    bool read(uint32_t addr,uint8_t *dst,unsigned bytes) {
        if(!dst||!bytes||bytes>48||addr>0x800000u-bytes||!page(addr))return false;
        begin();
        (void)shift(uint8_t(addr&127u),true);(void)shift(0,true);
        for(unsigned i=0;i<bytes;++i)dst[i]=shift(0,true);
        end();return true;
    }
    bool frame(uint8_t (&rx)[110]){
        if(!owned())return false;
        begin();for(auto& c:rx)c=shift(0,true);
        end();return true;
    }
};
} // namespace mojito_link
