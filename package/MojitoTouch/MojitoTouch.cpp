// SPDX-License-Identifier: BSD-2-Clause-Patent
// TB522FU-only physical touch. A single serialized worker owns the five
// lines, the volatile firmware and the pointing device for this trial.
// Entry requires the board profile, exact firmware, an enabled test option
// AND an exclusive open on the board service and idle GPIO inputs.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/IONotifier.h>
#include <IOKit/IOLocks.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/clock.h>
#include <libkern/c++/OSData.h>
#include <libkern/crypto/sha2.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>
#include "Tb322fcHidDevice.h"
#include "MojitoController.hpp"
#include "MojitoPins.hpp"
#include "MojitoSession.hpp"
#include "MojitoLifetime.hpp"

#include "MojitoDisplayGate.hpp"
#include "MojitoSetupPad.hpp"
#include "MojitoProgress.hpp"

extern "C" volatile uint32_t native_legacy_swapstat[16];
extern "C" void tb522fu_touch_phase(unsigned int);
extern "C" unsigned int tb522fu_desktop_running(void);
extern "C" void tb522fu_touch_note(unsigned int);
namespace {
static inline void phase(unsigned n){tb522fu_touch_phase(n);}
static unsigned waitForDisplay(){
    mojito_display::Gate gate{};
    IOSleep(15000);
    for(unsigned tick=15;tick<480;tick+=2){
        const auto copies=__atomic_load_n(&native_legacy_swapstat[7],__ATOMIC_RELAXED);
        const auto flips=__atomic_load_n(&native_legacy_swapstat[9],__ATOMIC_RELAXED);
        const unsigned desktop=tb522fu_desktop_running();
        if(gate.update(tick,copies,flips,desktop))return gate.session;
        if(tick==15||tick==45||tick==105||tick==205)
            mojito_progress::publish(0,0,0,0);
        IOSleep(2000);
    }
    return 0;
}
static void reportStop(unsigned code){
    phase(1000u+code);
    // Bounded, noninteractive, no access to the pins or a user process.
    for(unsigned n=0;n<400;++n){tb522fu_touch_note(code);IOSleep(150);}
}
constexpr uint64_t ioBase=0x01000000ULL;
constexpr uint64_t pinRanges[4]={0x0e130000,0x4000,0x0e1a2000,0x1000};
constexpr uint64_t busRanges[3]={0,ioBase,0x16000000};
constexpr uint32_t boardProfile[6]={1,3840,2560,162,110,0x11};
constexpr uint8_t expectedDigest[32]={
    0x8a,0x45,0x9f,0x54,0x59,0xbb,0x73,0x57,0x98,0x3c,0x22,0x65,0x15,0x56,0xa2,0xa4,
    0x04,0xb2,0x38,0xd2,0xa6,0xa9,0x25,0x7d,0x65,0x8a,0xfe,0xe8,0xd3,0x91,0xfd,0x82};
constexpr char board[]="lenovo,tb522fu-nt36536e";
static_assert(ioBase+pinRanges[0]==0xf130000 && ioBase+pinRanges[2]==0xf1a2000,"TLMM windows");

bool matchBytes(IORegistryEntry *node,const char *key, const void *value,unsigned size) {
    if(!node)return false;
    OSData *p=OSDynamicCast(OSData,node->getProperty(key));
    return p && p->getLength()==size && p->getBytesNoCopy() && !memcmp(p->getBytesNoCopy(),value,size);
}
bool readImage(IOService *node,uint8_t *dest){
    IORegistryEntry *bus=IORegistryEntry::fromPath("/arm-io",gIODTPlane);
    bool ok=matchBytes(bus,"ranges",busRanges,sizeof(busRanges)) &&
        matchBytes(node,"compatible",board,sizeof(board)) &&
        matchBytes(node,"reg",pinRanges,sizeof(pinRanges)) &&
        matchBytes(node,"mojito-profile",boardProfile,sizeof(boardProfile));
    if(ok){
        OSData *data=OSDynamicCast(OSData,node->getProperty("novatek-image"));
        ok=data && data->getLength()==mojito_nvt::fwBytes && data->getBytesNoCopy();
        if(ok){
            data->setSerializable(false);
            memcpy(dest,data->getBytesNoCopy(),mojito_nvt::fwBytes);
        }
    }
    if(bus)bus->release();
    if(!ok || !mojito_nvt::shape(dest,mojito_nvt::fwBytes))return false;
    SHA256_CTX ctx;
    uint8_t hash[32]={};
    SHA256_Init(&ctx);SHA256_Update(&ctx,dest,mojito_nvt::fwBytes);SHA256_Final(hash,&ctx);
    return !memcmp(hash,expectedDigest,sizeof(hash));
}
struct Port {
    IOMemoryMap *maps[2]{};
    uintptr_t start[2]{};
    bool acquire(IOService *node){
        if(!node || node->isInactive() || !node->getProvider())return false;
        if(node->getResources()!=kIOReturnSuccess || node->getDeviceMemoryCount()!=2)return false;
        for(unsigned k=0;k<2;++k){
            const uint64_t pa=ioBase+pinRanges[2*k];
            const uint64_t len=pinRanges[2*k+1];
            IODeviceMemory *mem=node->getDeviceMemoryWithIndex(k);
            if(!mem || mem->getLength()!=len || mem->getPhysicalAddress()!=pa)return false;
            maps[k]=node->mapDeviceMemoryWithIndex(k,kIOMapAnywhere|kIOMapInhibitCache);
            if(!maps[k] || maps[k]->getLength()!=len || maps[k]->getPhysicalAddress()!=pa)return false;
            start[k]=uintptr_t(maps[k]->getVirtualAddress());
            if(!start[k] || (start[k]&4095u))return false;
        }
        return true;
    }
    void cleanup(){
        for(unsigned k=0;k<2;++k){
            if(maps[k])maps[k]->release();
            maps[k]=nullptr;start[k]=0;
        }
    }
    volatile uint32_t *reg(unsigned p,unsigned offset)const{
        if(p>4 || offset>12 || (offset&3) || !start[0] || !start[1])return nullptr;
        return reinterpret_cast<volatile uint32_t *>((p==4?start[1]:start[0]+(p<<12))+offset);
    }
    uint32_t read(unsigned p,unsigned offset)const{
        auto *v=reg(p,offset);if(!v)return ~0u;
        const uint32_t value=*v;
        __asm__ volatile("dmb oshld" ::: "memory");
        return value;
    }
    void write(unsigned p,unsigned offset,uint32_t value)const{
        if(offset && ((p==4 && offset!=8 && offset!=12) ||
            (p<4 && (p==0 || offset!=4))))return;
        auto *v=reg(p,offset);if(!v)return;
        *v=value;
        __asm__ volatile("dsb oshst" ::: "memory");
    }
    void pace() const {
        for(volatile unsigned n=0;n<24;n=n+1)__asm__ volatile("nop" ::: "memory");
    }
    void wait(unsigned ms)const{IOSleep(ms);}
};
struct BusLock {
    IOLock *value=nullptr;
    void enter(){IOLockLock(value);}
    void leave(){IOLockUnlock(value);}
};
using Lines=mojito_link::Pins<Port>;
using Link=mojito_link::Lease<Lines,BusLock>;
// One worker per boot. Preserve only the first notification code, not
// the payload. A callback can coincide with a failed IRQ read.
uint32_t firstNotice=0;
IOReturn notification(void *target,void *,UInt32 what,IOService *,void *,vm_size_t){
    Link *link=static_cast<Link *>(target);
    unsigned code=0,none=0;
    switch(what){
    case kIOMessageServiceIsTerminated: code=401;break;
    case kIOMessageSystemWillSleep: code=402;break;
    case kIOMessageSystemWillPowerOff: code=403;break;
    case kIOMessageSystemWillRestart: code=404;break;
    case kIOMessageDeviceWillPowerOff: code=405;break;
    case kIOMessageServiceIsRequestingClose: code=406;break;
    default:return kIOReturnUnsupported;
    }
    (void)__atomic_compare_exchange_n(&firstNotice,&none,code,false,__ATOMIC_RELEASE,__ATOMIC_RELAXED);
    link->stop(what==kIOMessageServiceIsTerminated);
    return kIOReturnSuccess;
}
struct Board {
    IOService *node=nullptr,*client=nullptr;
    IONotifier *removal=nullptr,*power=nullptr;
    bool attached=false,opened=false;
    bool find(){
        for(unsigned i=0;i<60;++i){
            IORegistryEntry *entry=IORegistryEntry::fromPath("/arm-io/mojito-touch",gIODTPlane);
            if(entry){
                node=OSDynamicCast(IOService,entry);
                if(node && !node->isInactive() && node->getProvider() &&
                    IOService::getPMRootDomain() && IOService::getPlatform())return true;
                entry->release();node=nullptr;
            }
            IOSleep(250);
        }
        return false;
    }
    bool own(Link &link){
        if(!node || node->isInactive() || node->isOpen())return false;
        client=new IOService;
        if(!client||!client->init())return false;
        attached=client->attach(node);
        if(!attached)return false;
        opened=node->open(client);
        if(!opened||!node->isOpen(client))return false;
        removal=node->registerInterest(gIOGeneralInterest,notification,&link,nullptr);
        if(!removal)return false;
        power=registerPrioritySleepWakeInterest(notification,&link,nullptr);
        return power && !node->isInactive() && link.running();
    }
    void unnotify(){
        if(power){IONotifier *p=power;power=nullptr;p->remove();}
        if(removal){IONotifier *r=removal;removal=nullptr;r->remove();}
    }
    void cleanup(){
        IOService *n=node,*c=client;
        bool wasOpened=opened,wasAttached=attached;
        opened=false;attached=false;client=nullptr;node=nullptr;
        if(wasOpened && n && c)n->close(c);
        if(wasAttached && c && n)c->detach(n);
        if(c)c->release();
        if(n)n->release();
    }
};
struct Output {
    IOService *adapter=nullptr;
    IOBufferMemoryDescriptor *buffer=nullptr;
    bool prepare(){
        auto *platform=IOService::getPlatform();
        if(!platform || !tb322fc_hid_ensure_ready())return false;
        buffer=IOBufferMemoryDescriptor::withCapacity(7,kIODirectionOut,false);
        if(!buffer || !buffer->getBytesNoCopy())return false;
        buffer->setLength(7);
        static constexpr auto descriptor=pianotouch::kTouchDescriptorDefault;
        Tb322fcHidConfig cfg{};
        cfg.transport="SPI";cfg.manufacturer="Novatek";cfg.product="Mojito Touch Pointer";
        cfg.vendorId=pianotouch::kVendorId;cfg.productId=pianotouch::kProductId;
        cfg.locationId=0x594e5654;cfg.primaryUsagePage=1;cfg.primaryUsage=2;
        cfg.reportDescriptor=descriptor.bytes;
        cfg.reportDescriptorLen=descriptor.length;
        cfg.digitizer=false;
        phase(7);
        adapter=tb322fc_hid_create_device(platform,&cfg);
        return adapter!=nullptr;
    }
    uint64_t now() const {
        uint64_t ns=0;
        absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
        return ns/1000000ull;
    }
    bool send(const uint8_t *r){
        if(!adapter||!r||!buffer||buffer->getLength()!=7 || !buffer->getBytesNoCopy())return false;
        memcpy(buffer->getBytesNoCopy(),r,7);
        return tb322fc_hid_handle_report(adapter,buffer,0,0)==kIOReturnSuccess;
    }
    void cleanup(){
        if(adapter){
            IOService *dev=adapter;
            adapter=nullptr;
            (void)dev->terminate();
            dev->release();
        }
        if(buffer){
            IOBufferMemoryDescriptor *buf=buffer;
            buffer=nullptr;
            buf->release();
        }
    }
};
void work(void *){
    phase(1);
    const unsigned route=waitForDisplay();
    mojito_progress::publish(route,0,0,0);
    if(!route){
        reportStop(20);
        printf("Y9 NVT no display progress, skip input\n");
        IOExitThread();
        return;
    }
    printf("Y9 NVT display gate passed path=%u\n",route);
    phase(3);
    Port port{};
    Output out{};
    mojito_setup::Gesture gesture{};
    mojito_setup::Pad assist{};
    Board device{};
    BusLock mutex{IOLockAlloc()};
    Lines pins{port};
    Link bus{pins,mutex};
    mojito_session::Worker input{};
    uint8_t *image=static_cast<uint8_t *>(IOMallocData(mojito_nvt::fwBytes));
    bool guard=false;
    int reason=1;
    do {
        if(!mutex.value || !image || !device.find() || !readImage(device.node,image))break;
        phase(4);reason=2;if(!device.own(bus))break;
        phase(5);reason=5;if(!port.acquire(device.node))break;
        phase(8);reason=21;
        if(!device.node->isOpen(device.client)||device.node->isInactive())break;
        if(!bus.claim()){reason=bus.running()?(pins.issue?int(pins.issue):23):22;break;}
        phase(9);
        auto status=mojito_nvt::configure(bus,image,mojito_nvt::fwBytes,input.gate);
        IOFreeData(image,mojito_nvt::fwBytes);image=nullptr;
        if(status!=mojito_nvt::Ready){reason=10+int(status);break;}
        phase(10);reason=6;if(!bus.armInput(guard))break;
        // Do not publish a transient HID while the controller is absent.
        reason=24;
        if(!bus.running()||device.node->isInactive()||!device.node->isOpen(device.client))break;
        phase(6);reason=4;if(!out.prepare())break;
        phase(10);reason=7;
        if(!bus.running() || !device.node->isOpen(device.client))break;
        // Discard stale startup edges again after HID registration. Keep
        // previously observed contact suppression through a genuine lift.
        bool held=false;if(!bus.armInput(held))break;
        input.reset(guard||held);phase(11);
        unsigned aid=1;
        if(!PE_parse_boot_argn("y9k",&aid,sizeof(aid))||aid==1)
            input.observeSetup(&gesture,guard||held);
        printf("Y9 NVT ready IRQ=162 reports=110 hold=%u\n",unsigned(guard));
        bool seenIrq=false,seenContact=false;
        uint64_t nextNote=0;unsigned lastState=0;
        while(input.step(bus,out)){
            if(input.requested!=mojito_setup::Key::None)
                assist.apply(input.requested,tb522fu_desktop_running);
            if(!seenIrq && input.serial){phase(12);printf("Y9 NVT first edge rc=%d\n",input.last);seenIrq=true;}
            if(!seenContact && input.stream.state.live){
                phase(13);printf("Y9 NVT first contact reported\n");seenContact=true;
            }
            const unsigned state=seenContact?3u:(seenIrq?2u:1u);
            const uint64_t now=out.now();
            if(state!=lastState||now>=nextNote){
                mojito_progress::publish(route,state,assist.sent,assist.failed);
                lastState=state;nextNote=now+15000;
            }
            IOSleep(input.stream.state.live?4:8);
        }
        reason=100+input.last;
        if(reason==90){
            unsigned notice=__atomic_load_n(&firstNotice,__ATOMIC_ACQUIRE);
            if(notice)reason=int(notice);
        }
    } while(false);
    phase(reason>=401 && reason<=406 ? 1000u+unsigned(reason) : 14u);
    if(mutex.value)bus.stop(false);
    input.close(out);
    assist.close();
    mojito_progress::publish(route,4,assist.sent,assist.failed);
    device.unnotify();port.cleanup();device.cleanup();out.cleanup();
    if(mutex.value)IOLockFree(mutex.value);
    if(image)IOFreeData(image,mojito_nvt::fwBytes);
    reportStop(unsigned(reason));
    printf("Y9 NVT stopped rc=%d\n",reason);
    IOExitThread();
}
uint32_t started=0;
} // namespace
extern "C" void mojito_touch_start(void){
    uint32_t enabled=0;
    if(!PE_parse_boot_argn("y9p",&enabled,sizeof(enabled))||enabled!=2)return;
    if(__atomic_exchange_n(&started,1u,__ATOMIC_ACQ_REL))return;
    phase(15);
    if(!IOCreateThread(work,nullptr)){phase(16);printf("Y9 NVT worker unavailable\n");}
}
