/* Host model of CM4's IPC service. Like the physical CM4 application, this
 * service is separate from the lower-priority flash/trajectory worker. */
typedef struct {
    bool hello_sent;
    uint32_t sequence, last_seen_challenge, pending_challenge, last_sent_challenge;
    uint32_t last_service_ms, last_reply_ms;
    uint64_t completed_services, statuses, repeated_challenges, send_failures;
} RobotPeerService;
static RobotPeerService robot_peer_service={.sequence=1U};
static void robot_peer_step(void)
{
    RobotPeerService *s=&robot_peer_service;
    if (!s->hello_sent) {
        IpcMessage hello={.type=IPC_CM4_HELLO,.sequence=1U,
            .data={0,RUNTIME_PEER_PROTOCOL_VERSION,1U}};
        hello.data[0]=robot_session;
        s->hello_sent=ipc_m4_send(&robot_ipc,&hello);
        if (!s->hello_sent) {++s->send_failures;return;}
    }
    /* Bound acquisition; repeated telemetry retransmits the SAME challenge.
     * Record the newest request, then answer once after this IPC work ends. */
    for (unsigned i=0;i<8U;i++) {
        IpcMessage status;
        if (!ipc_m4_receive(&robot_ipc,&status)) break;
        if (status.type!=IPC_CONTROLLER_STATUS ||
            status.data[7]!=robot_session ||
            status.data[8]!=RUNTIME_PEER_PROTOCOL_VERSION || !status.data[9]) continue;
        ++s->statuses;
        const uint32_t challenge=status.data[9];
        if (s->last_seen_challenge && !runtime_forward(challenge,s->last_seen_challenge)) {
            if (challenge==s->last_seen_challenge) ++s->repeated_challenges;
            continue;
        }
        s->last_seen_challenge=challenge;
        s->pending_challenge=challenge;
    }
    s->last_service_ms=sim_now_ms();
    ++s->completed_services;
    if (!s->pending_challenge || s->pending_challenge==s->last_sent_challenge) return;
    IpcMessage progress={.type=IPC_CM4_PROGRESS,.sequence=s->sequence+1U,
        .timestamp_ms=s->last_service_ms,
        .data={0,RUNTIME_PEER_PROTOCOL_VERSION,3U,1U,1U,1U,0}};
    progress.data[0]=robot_session;
    progress.data[6]=s->pending_challenge;
    if (ipc_m4_send(&robot_ipc,&progress)) {
        s->sequence=progress.sequence;
        s->last_sent_challenge=s->pending_challenge;
        s->pending_challenge=0;
        s->last_reply_ms=s->last_service_ms;
    } else ++s->send_failures; /* Retain exactly one pending reply for retry. */
}
