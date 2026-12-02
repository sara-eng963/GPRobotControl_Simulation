#define _POSIX_C_SOURCE 200809L
#include "../Guidance/virtual_ft_receiver.h"
#include "../Guidance/virtual_ft_client.h"
#include <stdio.h>
#include <assert.h>
#include <errno.h>
#include <time.h>
#include <string.h>
#include <sys/socket.h>
static uint64_t mono=1000000;
static unsigned wall_calls;
void p03_enter_critical(void) {}
void p03_exit_critical(void) {}
int __wrap_clock_gettime(clockid_t id,struct timespec *t)
{
    if(id==CLOCK_MONOTONIC) {t->tv_sec=mono/1000000;t->tv_nsec=(mono%1000000)*1000;return 0;}
    ++wall_calls;errno=EINVAL;return -1;
}
int main(void)
{
    VirtualFtReceiver r;
    const VirtualFtLimits limits={5,1,150000};
    assert(virtual_ft_receiver_init(&r,&limits));
    virtual_ft_receiver_poll(&r); /* Observe an empty queue. */
    VirtualFtClient client;assert(virtual_ft_client_open(&client));
    assert(virtual_ft_client_send(&client,(const double[6]){0}));
    mono+=4000;
    virtual_ft_receiver_poll(&r);
    printf("valid_monotonic_packet enabled=%u latched=%u reason=%s wall_clock_calls=%u\n",
        r.state.enabled,r.state.fault_latched,virtual_ft_fault_name(r.state.fault_reason),wall_calls);fflush(stdout);
    assert(virtual_ft_receiver_ready(&r));
    assert(wall_calls==0);
    double w[6];
    for(unsigned i=0;i<250;i++) {
        mono+=4000;
        if(i%5==0)assert(virtual_ft_client_send(&client,(const double[6]){0}));
        virtual_ft_receiver_poll(&r);
        assert(virtual_ft_receiver_read(&r,7,w) && w[0]==0);
    }
    assert(virtual_ft_client_send(&client,(const double[6]){.5}));
    mono+=4000;virtual_ft_receiver_poll(&r);
    assert(virtual_ft_receiver_read(&r,7,w) && w[0]==.5);
    assert(virtual_ft_client_send(&client,(const double[6]){0}));
    mono+=4000;virtual_ft_receiver_poll(&r);
    assert(virtual_ft_receiver_read(&r,7,w) && w[0]==0);
    /* A packet queued during a processing outage must not be freshened. */
    assert(virtual_ft_client_send(&client,(const double[6]){.5}));
    mono+=150001;virtual_ft_receiver_poll(&r);
    assert(!virtual_ft_receiver_read(&r,7,w) && w[0]==0);
    assert(r.state.fault_reason==VIRTUAL_FT_FAULT_TIMEOUT && r.first_failure.before.enabled);
    assert(virtual_ft_client_send(&client,(const double[6]){0}));
    virtual_ft_receiver_poll(&r);
    assert(r.state.fault_latched && !virtual_ft_receiver_read(&r,7,w));
    virtual_ft_client_close(&client);virtual_ft_receiver_close(&r);
    /* Actual sender shutdown still expires at the unchanged 150 ms bound. */
    assert(virtual_ft_receiver_init(&r,&limits));assert(virtual_ft_client_open(&client));
    assert(virtual_ft_client_send(&client,(const double[6]){0}));
    mono+=4000;virtual_ft_receiver_poll(&r);assert(virtual_ft_receiver_read(&r,7,w));
    virtual_ft_client_close(&client);virtual_ft_receiver_poll(&r);mono+=150001;
    assert(!virtual_ft_receiver_read(&r,7,w) && r.state.fault_reason==VIRTUAL_FT_FAULT_TIMEOUT);
    virtual_ft_receiver_close(&r);
    /* Duplicates, reordering, malformed/oversized payloads and bad ranges
     * still latch their actual protocol error rather than a clock error. */
    for(unsigned test=0;test<5;test++) {
        assert(virtual_ft_receiver_init(&r,&limits));assert(virtual_ft_client_open(&client));
        assert(virtual_ft_client_send(&client,(const double[6]){0}));
        mono+=4000;virtual_ft_receiver_poll(&r);assert(virtual_ft_receiver_read(&r,7,w));
        uint8_t packet[VIRTUAL_FT_PACKET_SIZE+1]={0};size_t len=VIRTUAL_FT_PACKET_SIZE;
        if(test<2)assert(virtual_ft_encode(test==0 ? r.state.sequence : r.state.sequence-1,true,(const double[6]){0},packet));
        else if(test==2)len=3;
        else if(test==3)len=sizeof(packet);
        else assert(virtual_ft_encode(client.next_sequence,true,(const double[6]){6},packet));
        assert(sendto(client.socket_fd,packet,len,0,(struct sockaddr*)&client.destination,sizeof(client.destination))==(ssize_t)len);
        virtual_ft_receiver_poll(&r);
        assert(r.state.fault_latched && !virtual_ft_receiver_read(&r,7,w));
        assert(r.state.fault_reason==(test<2 ? VIRTUAL_FT_FAULT_SEQUENCE : VIRTUAL_FT_FAULT_INVALID_PACKET));
        virtual_ft_client_close(&client);virtual_ft_receiver_close(&r);
    }
    mono=UINT32_MAX-500U;
    assert(virtual_ft_receiver_init(&r,&limits));assert(virtual_ft_client_open(&client));
    assert(virtual_ft_client_send(&client,(const double[6]){0}));mono+=1000;
    virtual_ft_receiver_poll(&r);assert(virtual_ft_receiver_read(&r,7,w)); /* age wraps safely */
    mono+=UINT64_C(0x100000000);
    assert(!virtual_ft_receiver_read(&r,7,w) && r.state.fault_reason==VIRTUAL_FT_FAULT_TIMEOUT);
    virtual_ft_client_close(&client);virtual_ft_receiver_close(&r);
    assert(virtual_ft_receiver_init(&r,&limits));assert(virtual_ft_client_open(&client));
    assert(virtual_ft_client_send(&client,(const double[6]){0}));mono+=1000;
    virtual_ft_receiver_poll(&r);assert(virtual_ft_receiver_read(&r,7,w));
    mono-=5000;virtual_ft_receiver_poll(&r);
    assert(r.state.fault_latched && r.state.fault_reason==VIRTUAL_FT_FAULT_CLOCK);
    virtual_ft_client_close(&client);virtual_ft_receiver_close(&r);
    assert(wall_calls==0);
    puts("PASS: realtime-independent 50 Hz acquisition, release, timeout, stale backlog, shutdown, latching, malformed/replayed packets and clock wrap/reversal");
    return 0;
}
