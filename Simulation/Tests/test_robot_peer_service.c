/* Exact host CM4 IPC service + unchanged production peer validator. */
#include "../../Firmware/STM32H745/Common/Inc/runtime_evidence.h"
#include <stdio.h>
#include <assert.h>
#include <string.h>
static IpcShared robot_ipc;
static uint32_t robot_session=42;
static IpcMessage input[32],output[32];
static unsigned head,tail,count;
static bool full;
static uint32_t now_ms=20;
static uint32_t sim_now_ms(void) {return now_ms;}
bool ipc_m4_receive(IpcShared *s,IpcMessage *out)
{ (void)s;if(tail==head)return false;*out=input[tail++];return true; }
bool ipc_m4_send(IpcShared *s,const IpcMessage *m)
{(void)s;if(full)return false;assert(count<32);output[count++]=*m;return true;}
#include "../Robot/robot_peer_service.inc"
static void status(uint32_t challenge)
{
    assert(head<32);
    input[head++]=(IpcMessage){.type=IPC_CONTROLLER_STATUS,
        .data={[7]=42,[8]=RUNTIME_PEER_PROTOCOL_VERSION,[9]=challenge}};
}
int main(void)
{
    RuntimePeerEvidence peer={.expected_session=42};
    robot_peer_step(); /* Send genuine application HELLO first. */
    assert(count==1 && runtime_peer_on_hello(&peer,&output[0]));count=0;
    uint32_t challenge;
    assert(runtime_peer_challenge(&peer,now_ms,&challenge));
    for(unsigned i=0;i<3;i++) input[head++]=(IpcMessage){.type=IPC_CONTROLLER_STATUS,.sequence=i+1,.data={0}};
    for(unsigned i=0;i<head;i++) input[i].data[9]=challenge;
    for(unsigned i=0;i<head;i++) {
        input[i].data[7]=robot_session;
        input[i].data[8]=RUNTIME_PEER_PROTOCOL_VERSION;
    }
    robot_peer_step();
    printf("same_challenge_statuses=3 progress_responses=%u\n",count);fflush(stdout);
    assert(count==1); /* Old host emits 3; second response faults E018. */
    assert(runtime_peer_accept(&peer,&output[0],now_ms));
    count=0;head=tail=0;status(challenge);robot_peer_step();
    assert(count==0); /* Retransmission after completion never repeats a reply. */
    ++now_ms;assert(runtime_peer_challenge(&peer,now_ms,&challenge));
    head=tail=0;status(challenge);full=true;
    robot_peer_step();assert(count==0 && robot_peer_service.pending_challenge==challenge);
    full=false;robot_peer_step();assert(count==1);
    assert(runtime_peer_accept(&peer,&output[0],now_ms));
    assert(robot_peer_service.pending_challenge==0);
    ++now_ms;assert(runtime_peer_challenge(&peer,now_ms,&challenge));
    count=0;head=tail=0;status(challenge);input[0].data[7]=999;
    robot_peer_step();assert(count==0);
    head=tail=0;status(challenge);input[0].data[8]=999;
    robot_peer_step();assert(count==0);
    head=tail=0;status(challenge);robot_peer_step();assert(count==1);
    assert(runtime_peer_accept(&peer,&output[0],now_ms));
    IpcMessage replay=output[0];
    assert(!runtime_peer_accept(&peer,&replay,now_ms));
    count=0;head=tail=0;
    for(unsigned i=0;i<20;i++)status(challenge);
    robot_peer_step();assert(tail==8 && count==0);
    robot_peer_step();assert(tail==16 && count==0);
    robot_peer_step();assert(tail==20 && count==0);
    ++now_ms;assert(runtime_peer_challenge(&peer,now_ms,&challenge));
    now_ms+=RUNTIME_CHALLENGE_MAX_RTT_MS+1;
    assert(!runtime_peer_fresh(&peer,now_ms)); /* Stopped IPC service stays unsafe. */
    replay.sequence=peer.last_sequence+1;replay.data[6]=challenge;
    assert(!runtime_peer_accept(&peer,&replay,now_ms));
    IpcMessage hello={.type=IPC_CM4_HELLO,.sequence=1,.data={42,RUNTIME_PEER_PROTOCOL_VERSION,1}};
    assert(!runtime_peer_on_hello(&peer,&hello) && peer.compromised);
    puts("PASS: single replies, bounded work, send retry, identity, real RTT expiry, replay and restart rejection");
    return 0;
}
