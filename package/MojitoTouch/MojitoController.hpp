// SPDX-License-Identifier: BSD-2-Clause-Patent
// Board-specific NT36536E volatile host download. The integration layer must
// authenticate the fixed 253952-byte local image and board BEFORE claiming pins.
// Reference transfer lengths and bank semantics: TB522FU-UEFI, WOA 1.3.15.0.
// No persistent controller programming, GPIO reset, regulator changes or retries.
#pragma once
#include "MojitoIrqGate.h"
namespace mojito_nvt {
constexpr unsigned fwBytes=253952;
constexpr uint32_t events=0x130900u;
enum Result {Ready=0,InvalidFirmware,Transfer,Chip,CopyTimeout,StateTimeout,Format};
struct Block {uint32_t file,ram,bytes;};
inline uint32_t le(const uint8_t *p) {
    return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);
}
constexpr Block imageLayout[]={{0x250,0,128000},{0x22000,0x100000,89320},{0,0x115ce8,256},{256,0x115de8,256}};
inline bool shape(const uint8_t *im,size_t n) {
    if(!im||n!=fwBytes||im[n-3]!='N'||im[n-2]!='V'||im[n-1]!='T'||
        im[n-4096]!=0x11||im[n-4095]!=0xee||im[32]!=3||im[40]!=0) return false;
    for(unsigned i=0;i<4;++i) {
        const Block &b=imageLayout[i];
        const uint8_t *p=im+(i<2?12*i:(i==2?0xf0:0x1f0));
        if(le(p+(i<2?0:8))!=b.file || le(p+(i<2?4:0))!=b.ram ||
           le(p+(i<2?8:4))!=b.bytes-1 || b.file+b.bytes>fwBytes) return false;
    }
    for(unsigned i=0x30;i<0xf0;i+=16) if(le(im+i+4))return false;
    return true;
}
// The register widths are protocol bytes. No general register interface is
// published by the kernel service.
template<class Link> inline bool writeField(Link &bus,uint32_t where,uint32_t value,unsigned bytes){
    uint8_t data[4]={};
    if(!bytes||bytes>4)return false;
    for(unsigned i=0;i<bytes;++i)data[i]=uint8_t(value>>(i*8));
    return bus.put(where,data,bytes);
}
template<class Link>
Result configure(Link &bus,const uint8_t *image,size_t size,mojito_irq::Gate &gate) {
    if(!shape(image,size)||gate.ready||gate.lastSerial)return InvalidFirmware;
    if(!writeField(bus,0x7fff80,0x5a,1))return Transfer;
    bus.wait(10);
    if(!writeField(bus,0x1fb43e,0x69,1))return Transfer;
    bus.wait(5);
    // A single boot-mode entry, followed by two independent identity reads.
    // No host image bytes are transferred until both match.
    uint8_t trim[6]={},check[6]={};
    if(!bus.read(0x1fb104,trim,6)||!bus.read(0x1fb104,check,6))return Transfer;
    if(!mojito_nvt_trim_matches(trim,6))return Chip;
    for(unsigned i=0;i<6;++i)if(trim[i]!=check[i])return Chip;
    for(unsigned i=0;i<2;++i){
        const uint32_t base=0x1fcc30+16*i;
        if(!writeField(bus,base,imageLayout[i].ram,3) ||
           !writeField(bus,base+4,imageLayout[i].bytes-1,3) ||
           !writeField(bus,base+8,le(image+24+4*i),4))return Transfer;
    }
    if(!writeField(bus,0x1fc825,0x56,1))return Transfer;
    uint8_t val=0xff;
    if(!bus.read(0x1fc825,&val,1))return Transfer;
    for(const auto &part:imageLayout) {
        for(unsigned offset=0;offset<part.bytes;offset+=1024){
            const unsigned n=part.bytes-offset<1024?part.bytes-offset:1024;
            if(!bus.put(part.ram+offset,image+part.file+offset,n))return Transfer;
            if((offset&8191u)==7168u)bus.wait(1);
        }
    }
    for(unsigned i=0;i<200;++i){
        if(!bus.read(0x1fc825,&val,1))return Transfer;
        if(!val)break;
        bus.wait(1);
    }
    if(val)return CopyTimeout;
    const uint8_t clear[6]={},enable[2]={0xae,0};
    if(!bus.put(events+0x60,clear,sizeof(clear))||!bus.put(events+0x50,enable,sizeof(enable))||
       !writeField(bus,0x1fb50d,1,1))return Transfer;
    bus.wait(5);
    for(unsigned i=0;i<10;++i){
        bus.wait(10);
        if(!bus.read(events+0x60,&val,1))return Transfer;
        if(val<0xa0||val>0xaf)continue;
        uint8_t info[14]={};
        if(!bus.read(events+0x78,info,sizeof(info))||!bus.page(events))return Transfer;
        return gate.start(trim,6,info,sizeof(info),0x11)?Ready:Format;
    }
    return StateTimeout;
}
} // namespace mojito_nvt
