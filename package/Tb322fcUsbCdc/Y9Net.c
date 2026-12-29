/* SPDX-License-Identifier: BSD-2-Clause-Patent
 * TB522FU, Ethernet over a dedicated CDC-NCM gadget. See XNU's
 * bsd/net/kpi_interface.h and bsd/net/if_fake.c for the BSD callbacks.
 * No socket, management service, routing policy or login runs here.
 * USB functions are called only by the polled worker. No stack calls in
 * the USB critical section. The BSD start thread is the sole TX producer.
 */
#ifndef Y9_HOST_TEST
#include <sys/param.h>
#include <sys/kernel.h>
#include <sys/errno.h>
#include <sys/mbuf.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/systm.h>
#include <sys/kpi_mbuf.h>
#include <net/if.h>
#include <net/if_types.h>
#include <net/kpi_interface.h>
#include <net/if_ether.h>
#include <net/ethernet.h>
#include <stdbool.h>
#include <stdint.h>
#endif

void tb522fu_ncm_link(bool);
bool tb522fu_ncm_rx(const uint8_t *, unsigned);
unsigned tb522fu_ncm_next(uint8_t *, unsigned);
void tb522fu_ncm_service(bool);
void tb522fu_ncm_report(unsigned);
#define Y9_MAX 1514u
#define Y9_TX 64u
#define Y9_RX 32u
#define GET(v) __atomic_load_n(&(v), __ATOMIC_ACQUIRE)
#define PUT(v,x) __atomic_store_n(&(v),(x),__ATOMIC_RELEASE)
#define INC(v) ((void)__atomic_fetch_add(&(v),1u,__ATOMIC_RELAXED))
struct y9pkt { uint32_t epoch, len; uint8_t bytes[Y9_MAX]; };
static struct y9pkt ytx[Y9_TX], yrx[Y9_RX];
static uint32_t tw, tr, rw, rr, online, attached, session, stalled;
static uint32_t rxgood, txgood, rybad, tybad, stalls, resets;
static unsigned run, last_epoch;
static int attach_rc;
static ifnet_t yif;
static const uint8_t localmac[6] = {2,0x59,0x39,0x4e,0x43,1};
static const uint8_t bc[6] = {255,255,255,255,255,255};

void tb522fu_ncm_link(bool on)
{
    if ((unsigned)on == GET(online)) return;
    if (!on) {
        PUT(online,0u);
        INC(session);
        INC(resets);
        /* In-flight producer commits are tagged with their old generation. */
        PUT(tr,GET(tw));
        rr=rw;
    } else {
        PUT(online,1u);
    }
}

static void y9_start(ifnet_t ifp)
{
    /* ifnet_start_func is single-threaded. Leave queued mbufs with BSD
     * when full. After servicing a USB transfer the worker restarts it. */
    for (unsigned k=0;k<128;k++) {
        uint32_t e=GET(session), w=GET(tw);
        if (w-GET(tr)>=Y9_TX) {
            PUT(stalled,1u);
            if (w-GET(tr)>=Y9_TX) { INC(stalls); return; }
            PUT(stalled,0u);
        }
        mbuf_t m=NULL;
        if (ifnet_dequeue(ifp,&m) || !m) return;
        size_t n=mbuf_pkthdr_len(m);
        struct y9pkt *p=&ytx[w%Y9_TX];
        bool ok=GET(online) && GET(attached) && n>=14 && n<=Y9_MAX &&
            !mbuf_copydata(m,0,n,p->bytes);
        mbuf_freem(m);
        if (!ok || !GET(online) || e!=GET(session)) {
            INC(tybad);
            (void)ifnet_stat_increment_out(ifp,0,0,1);
            continue;
        }
        if (n<60) memset(p->bytes+n,0,60-n);
        p->len=(uint32_t)(n<60?60:n);
        p->epoch=e;
        PUT(tw,w+1);
        (void)ifnet_stat_increment_out(ifp,1,(uint32_t)n,0);
    }
    PUT(stalled,1u);
}

unsigned tb522fu_ncm_next(uint8_t *dst, unsigned room)
{
    if (!dst || !GET(online) || !GET(attached)) return 0;
    for (unsigned k=0;k<Y9_TX;k++) {
        uint32_t r=GET(tr);
        if (r==GET(tw)) return 0;
        const struct y9pkt *p=&ytx[r%Y9_TX];
        if (p->epoch==GET(session) && p->len>=14 && p->len<=Y9_MAX) {
            unsigned n=p->len;
            if (room<n) return 0;
            memcpy(dst,p->bytes,n);
            PUT(tr,r+1);
            INC(txgood);
            return n;
        }
        PUT(tr,r+1);
    }
    return 0;
}

bool tb522fu_ncm_rx(const uint8_t *s, unsigned n)
{
    if (!s || n<14 || n>Y9_MAX || !GET(online) || !GET(attached) ||
        rw-rr>=Y9_RX || (!(s[0]&1u) && memcmp(s,localmac,6))) {
        INC(rybad); return false;
    }
    struct y9pkt *p=&yrx[rw%Y9_RX];
    memcpy(p->bytes,s,n); p->len=n; p->epoch=GET(session); rw++;
    return true;
}

static errno_t y9_ioctl(ifnet_t ifp, unsigned long cmd, void *arg)
{
    struct ifreq *r=(struct ifreq *)arg;
    switch(cmd) {
    case SIOCSIFADDR: return ifnet_set_flags(ifp,IFF_UP,IFF_UP);
    case SIOCSIFFLAGS:
        return ifnet_set_flags(ifp,GET(online)&&(ifnet_flags(ifp)&IFF_UP)?IFF_RUNNING:0,IFF_RUNNING);
    case SIOCSIFMTU:
        return r && r->ifr_mtu>=1280 && r->ifr_mtu<=1500 ?
            ifnet_set_mtu(ifp,(uint32_t)r->ifr_mtu):EINVAL;
    case SIOCADDMULTI: case SIOCDELMULTI: return 0;
    default: return EOPNOTSUPP;
    }
}

static int y9_attach(bool *can_retry)
{
    *can_retry=false;
    struct ifnet_init_eparams a;
    memset(&a,0,sizeof(a));
    a.ver=IFNET_INIT_CURRENT_VERSION; a.len=sizeof(a);
    a.flags=IFNET_INIT_NX_NOAUTO; a.name="yusb"; a.unit=0;
    a.uniqueid=localmac; a.uniqueid_len=sizeof(localmac);
    a.family=IFNET_FAMILY_ETHERNET; a.type=IFT_ETHER; a.sndq_maxlen=256;
    a.demux=ether_demux; a.add_proto=ether_add_proto; a.del_proto=ether_del_proto;
    a.check_multi=ether_check_multi; a.framer_extended=ether_frameout_extended;
    a.start=y9_start; a.ioctl=y9_ioctl;
    a.broadcast_addr=bc; a.broadcast_len=sizeof(bc);
    ifnet_t p=NULL;
    int rc=ifnet_allocate_extended(&a,&p);
    if (rc) {
        /* Never reuse an interface that might still be detaching. */
        *can_retry=(p==NULL);
        return rc;
    }
    if (!p) return EINVAL;
    if ((rc=ifnet_set_addrlen(p,6)) || (rc=ifnet_set_hdrlen(p,14)) ||
        (rc=ifnet_set_mtu(p,1500)) ||
        (rc=ifnet_set_flags(p,IFF_BROADCAST|IFF_MULTICAST|IFF_SIMPLEX,0xffff)) ||
        (rc=ifnet_attach(p,NULL))) {
        (void)ifnet_release(p); return rc;
    }
    rc=ifnet_set_lladdr(p,localmac,sizeof(localmac));
    if (rc) { (void)ifnet_detach(p); (void)ifnet_release(p); return rc; }
    yif=p;
    PUT(attached,1u);
    return 0;
}

static void y9_deliver(const struct y9pkt *p)
{
    mbuf_t m=NULL;
    unsigned chunks=1, n=p->len;
    if (n<14 || n>Y9_MAX || p->epoch!=GET(session) ||
        mbuf_allocpacket(MBUF_DONTWAIT,n+2,&chunks,&m)!=0 || !m) {
        INC(rybad); return;
    }
    if (chunks!=1 || mbuf_maxlen(m)<n+2 || mbuf_pkthdr_setrcvif(m,yif)) {
        mbuf_freem(m); INC(rybad); return;
    }
    uint8_t *base=(uint8_t *)mbuf_data(m);
    base[0]=base[1]=0;
    memcpy(base+2,p->bytes,n);
    mbuf_setlen(m,n+2); mbuf_pkthdr_setlen(m,n+2);
    mbuf_pkthdr_setheader(m,base+2);
    mbuf_adj(m,16); /* keep layer 3 aligned, keep the Ethernet header for demux */
    struct ifnet_stat_increment_param stats;
    memset(&stats,0,sizeof(stats)); stats.packets_in=1; stats.bytes_in=n;
    if (ifnet_input(yif,m,&stats)) { INC(rybad); } else { INC(rxgood); }
}

void tb522fu_ncm_service(bool bsd_ready)
{
    /* Only this worker creates the BSD interface. After an allocation
     * failure with no object, permit one new try on a later link epoch.
     * No retry in the 1 ms poll loop, after attach, or beyond three tries. */
    static bool can_retry=true;
    static unsigned attempts;
    static uint32_t tried_epoch;
    if (!GET(attached) && bsd_ready && GET(online) && can_retry && attempts<3 &&
        (!attempts || tried_epoch!=GET(session))) {
        tried_epoch=GET(session);
        ++attempts;
        attach_rc=y9_attach(&can_retry);
    }
    if (!GET(attached)) return;
    unsigned up=GET(online);
    if (run!=up || last_epoch!=GET(session)) {
        if (run) (void)ifnet_set_flags(yif,0,IFF_RUNNING|IFF_UP);
        run=0; last_epoch=GET(session);
        if (up) {
            attach_rc=ifnet_set_flags(yif,IFF_UP|IFF_RUNNING,IFF_RUNNING|IFF_UP);
            if (!attach_rc) run=1;
        }
    }
    if (!run) return;
    for (unsigned k=0;rr!=rw && k<16;k++,rr++) y9_deliver(&yrx[rr%Y9_RX]);
    if (GET(stalled) && GET(tw)-GET(tr)<Y9_TX &&
        __atomic_exchange_n(&stalled,0u,__ATOMIC_ACQ_REL)) ifnet_start(yif);
}

void tb522fu_ncm_report(unsigned t)
{
    printf("Y9NCM t=%u alt=%u if=%u up=%u rc=%d rx=%u tx=%u rdrop=%u tdrop=%u stall=%u reset=%u\n",
        t,GET(online),GET(attached),run,attach_rc,GET(rxgood),GET(txgood),
        GET(rybad),GET(tybad),GET(stalls),GET(resets));
}
