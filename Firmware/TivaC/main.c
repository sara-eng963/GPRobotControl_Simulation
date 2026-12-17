/* J6 read-only CAN controller comparison. No motion or configuration writes. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "driverlib/timer.h"
#include "driverlib/can.h"

#define CLOCK_HZ 16000000u
#define BASE CAN0_BASE
#define TX_OBJ 1u
#define SDO_OBJ 2u
#define HB_OBJ 3u
#define NODE 6u
#define TICKS_US 16u
#define RESPONSE_US 50000u
#define HB_TIMEOUT_US 2500000u
static uint32_t attempts, confirmed, valid, rx_count, last_hb;
static uint32_t last_status, last_lec, tec, rec, heartbeat_state;
static bool heartbeat_seen, fault;
static const char *reason = "NONE";
typedef struct { uint8_t t1,t2,sjw,dlc,retry; uint32_t gap; } Profile;
static const Profile profiles[] = {
    {12,3,1,8,0,100000}, {9,6,1,8,0,100000}, {10,5,1,8,0,100000},
    {11,4,1,8,0,100000}, {13,2,1,8,0,100000},
    {12,3,2,8,0,100000}, {12,3,3,8,0,100000}, {11,4,4,8,0,100000},
    {12,3,1,8,0,20000}, {12,3,1,8,0,5000},
    {12,3,1,8,1,100000}, {12,3,1,4,0,100000}
};
static const Profile *p;
static uint32_t ack_events,recovered,peak_tec,peak_rec,min_reply,max_reply;
static uint32_t last_tx,min_gap,max_gap;
static bool tx_seen,cancel;
static void poll_cancel(void) {
    while (UARTCharsAvail(UART0_BASE))
        if (UARTCharGetNonBlocking(UART0_BASE)=='!') cancel=true;
}

static void out(const char *s) {
    while (*s) UARTCharPut(UART0_BASE, *s++);
}
static uint32_t now(void) { return TimerValueGet(TIMER0_BASE, TIMER_A); }
static bool elapsed(uint32_t start, uint32_t us) {
    return (uint32_t)(now() - start) >= us * TICKS_US;
}
static void enable(uint32_t p) {
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p)) {}
}
static void setup_console(void) {
    SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
    enable(SYSCTL_PERIPH_GPIOA);
    enable(SYSCTL_PERIPH_UART0);
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    enable(SYSCTL_PERIPH_TIMER0);
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC_UP);
    TimerLoadSet(TIMER0_BASE, TIMER_A, UINT32_MAX);
    TimerEnable(TIMER0_BASE, TIMER_A);
}
static void mark_fault(const char *why) {
    if (!fault) reason = why;
    fault = true;
}
static void read_status(bool *tx_ok) {
    poll_cancel();
    if (cancel) mark_fault("CANCELLED");
    uint32_t s = CANStatusGet(BASE, CAN_STS_CONTROL);
    uint32_t lec = s & CAN_STATUS_LEC_MSK;
    if (s & CAN_STATUS_TXOK) {
        if (tx_ok) *tx_ok = true;
    }
    if (lec >= 1u && lec <= 6u) {
        last_lec = lec;
        last_status = s;
        if (lec == CAN_STATUS_LEC_ACK) {
            ++ack_events;
            if (!p->retry || !tx_ok) mark_fault("ACK");
        } else mark_fault("CAN_ERROR");
    }
    CANErrCntrGet(BASE, &rec, &tec);
    if (s & (CAN_STATUS_BUS_OFF | CAN_STATUS_EPASS | CAN_STATUS_EWARN)) {
        last_status = s;
        mark_fault("CAN_STATE");
    }
    if (tec > peak_tec) peak_tec=tec;
    if (rec > peak_rec) peak_rec=rec;
    if (rec || (!p->retry && tec)) mark_fault("ERROR_COUNTER");
    if (p->retry && tec>=24u) mark_fault("RETRY_LIMIT");
}
static void rx_setup(uint32_t obj, uint32_t id, uint32_t len) {
    tCANMsgObject msg = {0};
    msg.ui32MsgID = id;
    msg.ui32MsgIDMask = 0x7ff;
    msg.ui32Flags = MSG_OBJ_USE_ID_FILTER | MSG_OBJ_USE_EXT_FILTER | MSG_OBJ_USE_DIR_FILTER;
    msg.ui32MsgLen = len;
    CANMessageSet(BASE, obj, &msg, MSG_OBJ_TYPE_RX);
}
static bool get_rx(uint32_t obj, uint32_t id, tCANMsgObject *msg, uint8_t data[8]) {
    if (!(CANStatusGet(BASE, CAN_STS_NEWDAT) & (1u << (obj-1u)))) return false;
    memset(msg, 0, sizeof(*msg));
    msg->pui8MsgData = data;
    CANMessageGet(BASE, obj, msg, true);
    if (!(msg->ui32Flags & MSG_OBJ_NEW_DATA)) return false;
    ++rx_count;
    if ((msg->ui32Flags & (MSG_OBJ_DATA_LOST | MSG_OBJ_EXTENDED_ID | MSG_OBJ_REMOTE_FRAME)) ||
        msg->ui32MsgID != id) {
        mark_fault("RX_INVALID_OR_LOST");
        return false;
    }
    return true;
}
static void poll_hb(void) {
    tCANMsgObject m;
    uint8_t d[8];
    if (get_rx(HB_OBJ, 0x700u+NODE, &m, d)) {
        if (m.ui32MsgLen != 1u) { mark_fault("HB_LENGTH"); return; }
        heartbeat_state = d[0];
        last_hb = now();
        heartbeat_seen = true;
        if (d[0] != 5u && d[0] != 127u) mark_fault("HEARTBEAT_STATE");
    }
    if (heartbeat_seen && elapsed(last_hb, HB_TIMEOUT_US)) mark_fault("HEARTBEAT_TIMEOUT");
}
static bool unexpected_sdo(void) {
    tCANMsgObject m;
    uint8_t d[8];
    if (get_rx(SDO_OBJ, 0x580u+NODE, &m, d)) {
        mark_fault("UNEXPECTED_SDO");
        return true;
    }
    return false;
}
static bool poll_idle(uint32_t us) {
    uint32_t t = now();
    do {
        read_status(NULL);
        poll_hb();
        unexpected_sdo();
        if (fault) return false;
    } while (!elapsed(t, us));
    return true;
}
static void can_setup(void) {
    enable(SYSCTL_PERIPH_GPIOB);
    enable(SYSCTL_PERIPH_CAN0);
    GPIOPinConfigure(GPIO_PB4_CAN0RX);
    GPIOPinConfigure(GPIO_PB5_CAN0TX);
    GPIOPinTypeCAN(GPIO_PORTB_BASE, GPIO_PIN_4 | GPIO_PIN_5);
    SysCtlPeripheralReset(SYSCTL_PERIPH_CAN0);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_CAN0)) {}
    CANInit(BASE);
    /* 16 MHz crystal, 16 tq/bit, 1 Mbps, 81.25% sample point, SJW 1 tq. */
    tCANBitClkParms timing = {
        .ui32SyncPropPhase1Seg = p->t1,
        .ui32Phase2Seg = p->t2,
        .ui32SJW = p->sjw,
        .ui32QuantumPrescaler = 1
    };
    CANBitTimingSet(BASE, &timing);
    CANRetrySet(BASE, p->retry != 0);
    rx_setup(SDO_OBJ, 0x580u+NODE, 8);
    rx_setup(HB_OBJ, 0x700u+NODE, 1);
    CANBitTimingGet(BASE, &timing);
    char line[180];
    snprintf(line, sizeof(line), "TIMING,clock=%lu,prescaler=%lu,tseg1=%lu,tseg2=%lu,sjw=%lu,retry=%u\r\n",
        (unsigned long)CLOCK_HZ, (unsigned long)timing.ui32QuantumPrescaler,
        (unsigned long)timing.ui32SyncPropPhase1Seg, (unsigned long)timing.ui32Phase2Seg,
        (unsigned long)timing.ui32SJW, (unsigned)CANRetryGet(BASE));
    out(line);
    if (timing.ui32QuantumPrescaler != 1 || timing.ui32SyncPropPhase1Seg != p->t1 ||
        timing.ui32Phase2Seg != p->t2 || timing.ui32SJW != p->sjw || CANRetryGet(BASE) != (p->retry != 0)) {
        mark_fault("CONFIG_READBACK");
        return;
    }
    (void)CANStatusGet(BASE, CAN_STS_CONTROL);
    CANEnable(BASE);
}
static bool read_sdo(uint16_t index, uint8_t sub, uint8_t expected_cs) {
    if (!poll_idle(0)) return false;
    uint8_t data[8] = {0x40, (uint8_t)index, (uint8_t)(index>>8), sub, 0,0,0,0};
    tCANMsgObject tx = {0};
    tx.ui32MsgID = 0x600u+NODE;
    tx.ui32MsgLen = p->dlc;
    tx.pui8MsgData = data;
    bool tx_ok = false, matched = false;
    uint32_t value = 0, reply_us = 0;
    uint32_t start = now();
    if (tx_seen) {
        uint32_t gap=(start-last_tx)/TICKS_US;
        if (gap<min_gap) min_gap=gap;
        if (gap>max_gap) max_gap=gap;
    }
    last_tx=start; tx_seen=true;
    uint32_t ack_before=ack_events;
    ++attempts;
    CANMessageSet(BASE, TX_OBJ, &tx, MSG_OBJ_TYPE_TX);
    while (!elapsed(start, RESPONSE_US)) {
        read_status(&tx_ok);
        if (p->retry && !tx_ok && (ack_events-ack_before>=3u || elapsed(start,5000u)))
            mark_fault("RETRY_LIMIT");
        if (fault) { CANDisable(BASE); break; }
        poll_hb();
        tCANMsgObject m;
        uint8_t d[8];
        if (get_rx(SDO_OBJ, 0x580u+NODE, &m, d)) {
            if (matched || m.ui32MsgLen != 8 || d[1] != data[1] ||
                d[2] != data[2] || d[3] != sub || d[0] != expected_cs) {
                mark_fault("SDO_INVALID_OR_ABORT");
            } else {
                value = (uint32_t)d[4] | ((uint32_t)d[5]<<8) |
                        ((uint32_t)d[6]<<16) | ((uint32_t)d[7]<<24);
                if (expected_cs == 0x4b) value &= 0xffffu;
                reply_us = (now()-start)/TICKS_US;
                matched = true;
            }
        }
        if (fault || (tx_ok && matched &&
            !(CANStatusGet(BASE,CAN_STS_TXREQUEST)&1u))) break;
    }
    if (fault) CANDisable(BASE);
    read_status(&tx_ok);
    bool done = !(CANStatusGet(BASE,CAN_STS_TXREQUEST)&1u);
    if (tx_ok && done) ++confirmed;
    if (!fault && (!tx_ok || !matched || !done)) mark_fault("TX_OR_REPLY_TIMEOUT");
    if (fault) CANDisable(BASE);
    bool ok = !fault && tx_ok && matched && done;
    if (ok) {
        ++valid;
        if (ack_events!=ack_before) ++recovered;
        if (reply_us<min_reply) min_reply=reply_us;
        if (reply_us>max_reply) max_reply=reply_us;
    }
    if (ok && attempts!=1u && attempts%25u!=0u && ack_events==ack_before) return true;
    char line[250];
    snprintf(line, sizeof(line),
        "READ,seq=%lu,id=606,dlc=%u,index=%04X,sub=%u,tx_done=%u,tx_ok=%u,matched=%u,value=%08lX,observed_reply_us=%lu,ok=%u\r\n",
        (unsigned long)attempts,(unsigned)p->dlc,(unsigned)index,(unsigned)sub,(unsigned)done,
        (unsigned)tx_ok,(unsigned)matched,(unsigned long)value,(unsigned long)reply_us,(unsigned)ok);
    out(line);
    return ok;
}
static void campaign(unsigned id,unsigned count) {
    p=&profiles[id];
    attempts=confirmed=valid=rx_count=last_hb=0;
    last_status=last_lec=tec=rec=heartbeat_state=0;
    ack_events=recovered=peak_tec=peak_rec=max_reply=max_gap=0;
    min_reply=min_gap=UINT32_MAX;
    heartbeat_seen=fault=cancel=tx_seen=false;
    reason="NONE";
    char line[480];
    snprintf(line,sizeof(line),"START,profile=%u,count=%u,dlc=%u,gap_us=%lu,retry=%u\r\n",
        id,count,(unsigned)p->dlc,(unsigned long)p->gap,(unsigned)p->retry);
    out(line);
    can_setup();
    uint32_t start=now();
    while (!fault && !heartbeat_seen && !elapsed(start,3000000u)) {
        read_status(NULL); poll_hb(); unexpected_sdo();
    }
    if (!heartbeat_seen) mark_fault("ENTRY_HEARTBEAT_OR_BUS");
    snprintf(line,sizeof(line),"ENTRY,heartbeat=%u,state=%lu\r\n",
        (unsigned)heartbeat_seen,(unsigned long)heartbeat_state);
    out(line);
    if (!fault && read_sdo(0x6041,0,0x4b)) {
        for (unsigned i=0;i<count && !fault;++i) {
            while (!fault && !elapsed(last_tx,p->gap)) poll_idle(0);
            if (fault || !read_sdo(0x1016,1,0x43)) break;
        }
    }
    CANDisable(BASE);
    CANErrCntrGet(BASE,&rec,&tec);
    snprintf(line,sizeof(line),
        "END,profile=%u,result=%s,reason=%s,planned=%u,test_valid=%lu,attempted=%lu,confirmed=%lu,ack_events=%lu,recovered=%lu,lec=%lu,tec=%lu,rec=%lu,peak_tec=%lu,peak_rec=%lu,min_reply_us=%lu,max_reply_us=%lu,min_gap_us=%lu,max_gap_us=%lu\r\n",
        id,(!fault && valid==count+1u)?"PASS":"STOPPED",reason,count,
        (unsigned long)(valid?valid-1u:0u),(unsigned long)attempts,
        (unsigned long)confirmed,(unsigned long)ack_events,(unsigned long)recovered,
        (unsigned long)last_lec,(unsigned long)tec,(unsigned long)rec,
        (unsigned long)peak_tec,(unsigned long)peak_rec,
        (unsigned long)(min_reply==UINT32_MAX?0:min_reply),(unsigned long)max_reply,
        (unsigned long)(min_gap==UINT32_MAX?0:min_gap),(unsigned long)max_gap);
    out(line);
    out("READY,V=2,CAN_DISABLED\r\n");
}
int main(void) {
    setup_console();
    out("\r\nREADY,V=2,CAN_DISABLED\r\n");
    char command[40];
    unsigned n=0;
    bool overflow=false;
    for (;;) {
        int c=UARTCharGet(UART0_BASE);
        if (c=='\r') continue;
        if (c=='!') { n=0; overflow=false; continue; }
        if (c=='\n') {
            command[n]=0;
            unsigned id,count;
            char extra;
            if (!overflow && strcmp(command,"?")==0) out("READY,V=2,CAN_DISABLED\r\n");
            else if (!overflow && sscanf(command,"R,%u,%u%c",&id,&count,&extra)==2 &&
                     id<sizeof(profiles)/sizeof(profiles[0]) && count>=1u && count<=222u)
                campaign(id,count);
            else out("ERR,COMMAND\r\n");
            n=0; overflow=false;
        } else if (n<sizeof(command)-1u && !overflow) command[n++]=(char)c;
        else overflow=true;
    }
}
