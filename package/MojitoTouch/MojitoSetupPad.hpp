// SPDX-License-Identifier: BSD-2-Clause-Patent
// Local accessibility controls. Only fixed, intentional touch actions
// are supported. No transport other than this tablet's internal HID provider.
#pragma once
#include <IOKit/IOBufferMemoryDescriptor.h>
#include "Tb322fcHidDevice.h"
#include "MojitoSetupGesture.hpp"
namespace mojito_setup {
struct Pad {
    IOService *handle=nullptr;
    IOBufferMemoryDescriptor *buffer=nullptr;
    bool stopped=false;
    unsigned sent=0,failed=0;
    // Generic Desktop / Keyboard. Eight bytes, no LEDs, IDs, or output endpoints.
    static constexpr uint8_t descriptor[]={
        0x05,1,0x09,6,0xa1,1,0x05,7,0x19,0xe0,0x29,0xe7,
        0x15,0,0x25,1,0x75,1,0x95,8,0x81,2,
        0x75,8,0x95,1,0x81,1,0x19,0,0x29,0x65,
        0x15,0,0x25,0x65,0x75,8,0x95,6,0x81,0,0xc0};
    void close(){
        stopped=true;
        if(handle){
            if(!handle->isInactive())(void)handle->terminate(kIOServiceRequired);
            handle->release();handle=nullptr;
        }
        if(buffer){buffer->release();buffer=nullptr;}
    }
    bool opened(){
        if(stopped)return false;
        if(handle)return !handle->isInactive();
        IOService *p=IOService::getPlatform();
        if(!p||!tb322fc_hid_ensure_ready())return false;
        buffer=IOBufferMemoryDescriptor::withCapacity(8,kIODirectionOut,false);
        if(!buffer||!buffer->getBytesNoCopy())return false;
        buffer->setLength(8);
        Tb322fcHidConfig cfg{};
        cfg.transport="Virtual";cfg.manufacturer="Mojito";
        cfg.product="Mojito Setup Controls";
        cfg.vendorId=0x1af4;cfg.productId=0x5953;cfg.locationId=0x594e5354;
        cfg.primaryUsagePage=1;cfg.primaryUsage=6;
        cfg.reportDescriptor=descriptor;cfg.reportDescriptorLen=sizeof(descriptor);
        handle=tb322fc_hid_create_device(p,&cfg);
        return handle!=nullptr;
    }
    bool report(Key k){
        if(!handle||!buffer||buffer->getLength()!=8)return false;
        auto *p=static_cast<uint8_t *>(buffer->getBytesNoCopy());
        if(!p)return false;
        for(unsigned i=0;i<8;i++)p[i]=0;
        if(k==Key::NextField)p[2]=0x2b; // Tab moves focus, never submits a form.
        if(k==Key::Accessibility){p[0]=0x0c;p[2]=0x3e;} // left Option + Command + F5
        if(k==Key::Bigger || k==Key::Smaller){
            p[0]=0x08;p[2]=uint8_t(k==Key::Bigger?0x2e:0x2d);
        }
        return tb322fc_hid_handle_report(handle,buffer,0,0)==kIOReturnSuccess;
    }
    template<class Status> void apply(Key k,Status session){
        if(stopped||k==Key::None)return;
        auto permit=[&](unsigned bits){
            if(k==Key::Bigger||k==Key::Smaller)return bits==7u||bits==15u;
            return (k==Key::NextField||k==Key::Accessibility)&&Gesture::permitted(bits);
        };
        if(!permit(session()))return;
        if(!opened() || !permit(session())){++failed;close();return;}
        bool down=report(k);
        // A failed return may still mean the report reached the consumer.
        // Send a neutral report even then. Never retry the press.
        bool up=report(Key::None);
        if(!up)(void)report(Key::None);
        if(!down||!up){++failed;close();}else ++sent;
    }
};
} // namespace mojito_setup
