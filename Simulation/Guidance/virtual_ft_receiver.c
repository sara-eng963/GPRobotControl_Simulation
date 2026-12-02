#define _GNU_SOURCE
#include "virtual_ft_receiver.h"

#include "FreeRTOS.h"
#include "task.h"
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>

bool virtual_ft_receiver_init(VirtualFtReceiver *r,
                                 const VirtualFtLimits *limits)
{
    if (r == NULL || limits == NULL) return false;
    memset(r, 0, sizeof(*r));
    r->fd = -1;
    r->limits = *limits;
    r->fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (r->fd < 0) { perror("[VFT] socket"); return false; }
    struct sockaddr_in address = {0};
    address.sin_family = AF_INET;
    address.sin_port = htons(VIRTUAL_FT_PORT);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    r->last_empty_us=virtual_ft_monotonic_us();
    if (!r->last_empty_us ||
        bind(r->fd, (struct sockaddr *)&address, sizeof(address)) != 0 ||
        fcntl(r->fd, F_SETFL, O_NONBLOCK) != 0) {
        perror("[VFT] bind/nonblocking");
        virtual_ft_receiver_close(r);
        return false;
    }
    fprintf(stderr, "[VFT] interactive base/TCP wrench UDP listening on "
                    "127.0.0.1:%u; watchdog=%u us\n",
            (unsigned)VIRTUAL_FT_PORT,(unsigned)r->limits.timeout_us);
    return true;
}

static void capture(VirtualFtReceiver *r, const VirtualFtState *before,
                    VirtualFtFault reason, uint64_t now, uint32_t cycle)
{
    if (r->first_failure.captured) return;
    r->first_failure=(VirtualFtFirstFailure){.captured=true,.before=*before,
        .reason=reason,.check_mono_us=now,.cycle_us=cycle,
        .age_us=before->connected && now>=r->accepted_arrival_bound_us ?
            now-r->accepted_arrival_bound_us : 0,.rx=r->diagnostics};
}

void virtual_ft_receiver_poll(VirtualFtReceiver *r)
{
    if (r==NULL || r->fd<0) return;
    const uint64_t poll=virtual_ft_monotonic_us();
    taskENTER_CRITICAL();
    VirtualFtRxDiagnostics *d=&r->diagnostics;
    const bool poll_time_ok=poll!=0 && (!d->last_poll_us || poll>=d->last_poll_us);
    const uint64_t gap=poll_time_ok && d->last_poll_us ? poll-d->last_poll_us : 0;
    if (gap>d->max_poll_gap_us) d->max_poll_gap_us=gap;
    d->last_poll_us=poll; ++d->polls;d->last_batch=0;
    taskEXIT_CRITICAL();
    for (unsigned i=0;i<16U;++i) {
        uint8_t packet[VIRTUAL_FT_PACKET_SIZE+1U];
        struct sockaddr_in peer={0};
        socklen_t peer_size=sizeof(peer);
        const uint64_t before_receive=virtual_ft_monotonic_us();
        const ssize_t got=recvfrom(r->fd,packet,sizeof(packet),MSG_DONTWAIT,
            (struct sockaddr *)&peer,&peer_size);
        const int socket_error=got<0 ? errno : 0;
        const uint64_t now=virtual_ft_monotonic_us();
        taskENTER_CRITICAL();
        const VirtualFtState before=r->state;
        const bool time_ok=poll_time_ok && before_receive>=poll && now>=before_receive &&
            r->last_empty_us!=0 && before_receive>=r->last_empty_us;
        if (got<0 && (socket_error==EAGAIN || socket_error==EWOULDBLOCK) && time_ok) {
            /* The sample BEFORE the empty receive is a conservative lower
             * bound: newly queued packets cannot have arrived before it.
             * Never reset a queued packet's freshness at dequeue time. */
            r->last_empty_us=before_receive;
            taskEXIT_CRITICAL();
            break;
        }
        if (got<0 && socket_error==EINTR && time_ok) {
            taskEXIT_CRITICAL();break;
        }
        ++d->last_batch;
        d->last_arrival_age_bound_us=time_ok ? now-r->last_empty_us : 0;
        if (got>=12) d->last_packet_sequence=((uint32_t)packet[8]<<24)|((uint32_t)packet[9]<<16)|((uint32_t)packet[10]<<8)|packet[11];
        const bool local=peer.sin_family==AF_INET && peer.sin_addr.s_addr==htonl(INADDR_LOOPBACK);
        bool accepted=false;
        if (!time_ok && !r->state.fault_latched) {
            r->state.fault_latched=true;r->state.fault_reason=VIRTUAL_FT_FAULT_CLOCK;
            r->state.enabled=false;memset(r->state.wrench_base_tcp,0,sizeof(r->state.wrench_base_tcp));
        } else if (time_ok) {
            if (got<0) d->last_socket_error=socket_error;
            /* No CLOCK_REALTIME or kernel realtime ancillary timestamps.
             * Actual arrival >= last_empty_us, so this timestamp can only
             * make age OLDER. Backlogs/service outages cannot appear fresh. */
            accepted=virtual_ft_accept(&r->state,&r->limits,local && got>=0 ? packet : NULL,
                got>=0 ? (size_t)got : 0,(uint32_t)r->last_empty_us);
        }
        if (accepted) {
            r->accepted_arrival_bound_us=r->last_empty_us;
            const uint64_t accept_gap=d->last_accept_us ? now-d->last_accept_us : 0;
            if (accept_gap>d->max_accept_gap_us) d->max_accept_gap_us=accept_gap;
            d->last_accept_us=now;++d->accepted;
        } else {
            ++d->rejected;
            capture(r,&before,r->state.fault_reason,now,0);
        }
        const bool latched=r->state.fault_latched;
        const VirtualFtFault reason=r->state.fault_reason;
        taskEXIT_CRITICAL();
        if (latched && !r->rejected_reported) {
            fprintf(stderr,"[VFT] input fault latched (%s); restart simulation to rearm\n",virtual_ft_fault_name(reason));
            r->rejected_reported=true;
        }
        if (got<0) break;
    }
}

bool virtual_ft_receiver_read(VirtualFtReceiver *r,uint32_t cycle_us,double wrench[6])
{
    if (!wrench) return false;
    memset(wrench,0,6U*sizeof(double));
    if (!r || r->fd<0) return false;
    taskENTER_CRITICAL();
    const VirtualFtState before=r->state;
    /* Capture now together with state. The cycle timestamp can precede an
     * input-task preemption/acceptance and must not create a wrapped age. */
    const uint64_t now=virtual_ft_monotonic_us();
    if (!r->state.fault_latched && r->state.connected && r->state.enabled &&
        (!now || !r->accepted_arrival_bound_us || now<r->accepted_arrival_bound_us ||
         now-r->accepted_arrival_bound_us>r->limits.timeout_us)) {
        r->state.fault_reason=(!now || !r->accepted_arrival_bound_us || now<r->accepted_arrival_bound_us)
            ? VIRTUAL_FT_FAULT_CLOCK : VIRTUAL_FT_FAULT_TIMEOUT;
        r->state.fault_latched=true;r->state.enabled=false;
        memset(r->state.wrench_base_tcp,0,sizeof(r->state.wrench_base_tcp));
    }
    const bool ok=virtual_ft_read(&r->state,&r->limits,(uint32_t)now,wrench);
    if (!ok) capture(r,&before,r->state.fault_reason,now,cycle_us);
    taskEXIT_CRITICAL();
    return ok;
}

bool virtual_ft_receiver_ready(VirtualFtReceiver *r)
{
    if (!r || r->fd<0) return false;
    taskENTER_CRITICAL();
    const uint64_t now=virtual_ft_monotonic_us();
    bool ready=r->state.connected && r->state.enabled && !r->state.fault_latched &&
        r->accepted_arrival_bound_us!=0 && now>=r->accepted_arrival_bound_us &&
        now-r->accepted_arrival_bound_us<=r->limits.timeout_us;
    for (unsigned i=0;i<6;i++) if (r->state.wrench_base_tcp[i]!=0.0) ready=false;
    taskEXIT_CRITICAL();
    return ready;
}
void virtual_ft_receiver_diagnostics(VirtualFtReceiver *r,
    VirtualFtRxDiagnostics *rx,VirtualFtFirstFailure *first)
{
    taskENTER_CRITICAL();
    if (rx) *rx=r->diagnostics;
    if (first) *first=r->first_failure;
    taskEXIT_CRITICAL();
}

void virtual_ft_receiver_close(VirtualFtReceiver *r)
{
    if (r == NULL) return;
    if (r->fd >= 0) close(r->fd);
    r->fd=-1;
}
