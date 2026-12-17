/* J6 read-only CAN controller comparison. No motion or configuration writes. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_can.h"
#include "inc/hw_gpio.h"
#include "inc/hw_sysctl.h"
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
    {12,3,1,8,1,100000}, {12,3,1,4,0,100000},
    {12,3,1,8,0,100000}, {12,3,1,8,0,100000}, {12,3,1,8,0,100000}
};
static const Profile *p;
static uint32_t ack_events,recovered,peak_tec,peak_rec,min_reply,max_reply;
static uint32_t last_tx,min_gap,max_gap;
static bool tx_seen,cancel;
static bool basic,loopback;
static uint32_t sysclk=16000000u, ticks_us=16u, prescale=1u;
#define R(off) HWREG(BASE+(off))
#define G(off) HWREG(GPIO_PORTB_BASE+(off))
static uint32_t first[17], previous_err;
static bool first_seen;
static void capture_first(uint32_t sts,uint32_t err) {
    if (first_seen) return;
    first_seen=true;
    first[0]=TimerValueGet(TIMER0_BASE,TIMER_A);
    first[1]=attempts; first[2]=sts; first[3]=err;
    first[4]=R(CAN_O_CTL); first[5]=R(CAN_O_TST);
    first[6]=R(CAN_O_TXRQ1); first[7]=R(CAN_O_NWDA1);
    first[8]=R(CAN_O_IF1CRQ); first[9]=R(CAN_O_IF2CRQ);
    first[10]=R(CAN_O_IF1ARB1); first[11]=R(CAN_O_IF1ARB2);
    first[12]=R(CAN_O_IF1MCTL);
    first[13]=R(CAN_O_IF1DA1); first[14]=R(CAN_O_IF1DA2);
    first[15]=R(CAN_O_IF1DB1); first[16]=R(CAN_O_IF1DB2);
}
static void poll_cancel(void) {
    while (UARTCharsAvail(UART0_BASE))
        if (UARTCharGetNonBlocking(UART0_BASE)=='!') cancel=true;
}

static void out(const char *s) {
    while (*s) UARTCharPut(UART0_BASE, *s++);
}
static uint32_t now(void) { return TimerValueGet(TIMER0_BASE, TIMER_A); }
static bool elapsed(uint32_t start, uint32_t us) {
    return (uint32_t)(now() - start) >= us * ticks_us;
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
static void audit(void) {
    char line[320];
    snprintf(line,sizeof(line),"AUDIT,sysclk_config=%lu,DID0=%08lX,DID1=%08lX,RCC=%08lX,RCC2=%08lX,CTL=%08lX,BIT=%08lX,BRPE=%08lX,TST=%08lX\r\n",
        (unsigned long)SysCtlClockGet(),(unsigned long)HWREG(SYSCTL_DID0),(unsigned long)HWREG(SYSCTL_DID1),
        (unsigned long)HWREG(SYSCTL_RCC),(unsigned long)HWREG(SYSCTL_RCC2),(unsigned long)R(CAN_O_CTL),
        (unsigned long)R(CAN_O_BIT),(unsigned long)R(CAN_O_BRPE),(unsigned long)R(CAN_O_TST));
    out(line);
    snprintf(line,sizeof(line),"GPIO,AFSEL=%08lX,PCTL=%08lX,DEN=%08lX,AMSEL=%08lX,DIR=%08lX,DR2R=%08lX,DR4R=%08lX,DR8R=%08lX,PUR=%08lX,PDR=%08lX\r\n",
        (unsigned long)G(GPIO_O_AFSEL),(unsigned long)G(GPIO_O_PCTL),(unsigned long)G(GPIO_O_DEN),
        (unsigned long)G(GPIO_O_AMSEL),(unsigned long)G(GPIO_O_DIR),(unsigned long)G(GPIO_O_DR2R),
        (unsigned long)G(GPIO_O_DR4R),(unsigned long)G(GPIO_O_DR8R),(unsigned long)G(GPIO_O_PUR),(unsigned long)G(GPIO_O_PDR));
    out(line);
}
static void report_first(void) {
    if (!first_seen) {out("FIRST_ERROR,none_observed=1\r\n");return;}
    const char *keys[]={"tick","seq","STS","ERR","CTL","TST","TXRQ1","NWDA1","IF1CRQ","IF2CRQ","IF1ARB1","IF1ARB2","IF1MCTL","DA1","DA2","DB1","DB2"};
    char line[64];
    out("FIRST_ERROR");
    for (unsigned i=0;i<17;i++) {
        snprintf(line,sizeof(line),",%s=0x%08lX",keys[i],(unsigned long)first[i]);out(line);
    }
    out("\r\n");
}
static void mark_fault(const char *why) {
    if (!fault) reason = why;
    fault = true;
}
static void read_status(bool *tx_ok) {
    poll_cancel();
    if (cancel) mark_fault("CANCELLED");
    uint32_t s=R(CAN_O_STS);
    uint32_t e=R(CAN_O_ERR);
    uint32_t lec=s&CAN_STATUS_LEC_MSK;
    if ((lec>=1u&&lec<=6u)||e!=previous_err||(s&0xe0u)) capture_first(s,e);
    previous_err=e;
    R(CAN_O_STS)=7u;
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
        .ui32QuantumPrescaler = prescale
    };
    CANBitTimingSet(BASE, &timing);
    CANRetrySet(BASE, p->retry != 0);
    if (loopback) {
        R(CAN_O_CTL)|=CAN_CTL_TEST;
        uint32_t mode=CAN_TST_SILENT|CAN_TST_LBACK|(basic?CAN_TST_BASIC:0u);
        R(CAN_O_TST)=mode;
        if ((R(CAN_O_TST)&0x7cu)!=mode) {mark_fault("TEST_MODE_READBACK");return;}
    }
    if (!basic) {
        rx_setup(SDO_OBJ,loopback?0x600u+NODE:0x580u+NODE,8);
        if (!loopback) rx_setup(HB_OBJ,0x700u+NODE,1);
    }
    CANBitTimingGet(BASE, &timing);
    char line[180];
    snprintf(line, sizeof(line), "TIMING,clock=%lu,prescaler=%lu,tseg1=%lu,tseg2=%lu,sjw=%lu,retry=%u\r\n",
        (unsigned long)sysclk, (unsigned long)timing.ui32QuantumPrescaler,
        (unsigned long)timing.ui32SyncPropPhase1Seg, (unsigned long)timing.ui32Phase2Seg,
        (unsigned long)timing.ui32SJW, (unsigned)CANRetryGet(BASE));
    out(line);
    if (SysCtlClockGet()!=sysclk || timing.ui32QuantumPrescaler != prescale || timing.ui32SyncPropPhase1Seg != p->t1 ||
        timing.ui32Phase2Seg != p->t2 || timing.ui32SJW != p->sjw || CANRetryGet(BASE) != (p->retry != 0)) {
        mark_fault("CONFIG_READBACK");
        return;
    }
    audit();
    R(CAN_O_STS)=7u;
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
        uint32_t gap=(start-last_tx)/ticks_us;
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
                reply_us = (now()-start)/ticks_us;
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
/* Basic Mode is restricted to silent loopback in this revision.
 * Check mode and exact payload before each direct IF1 submission. */
static void self_test(unsigned count) {
    for (unsigned i=0;i<count&&!fault;i++) {
        uint8_t bytes[8]={0x40,0x16,0x10,1,0,0,0,0};
        if (i%2u==0) {bytes[1]=0x41;bytes[2]=0x60;bytes[3]=0;}
        uint32_t mode=CAN_TST_SILENT|CAN_TST_LBACK|(basic?CAN_TST_BASIC:0u);
        if ((R(CAN_O_TST)&0x7cu)!=mode || !(R(CAN_O_CTL)&CAN_CTL_TEST)) {
            mark_fault("TEST_MODE_READBACK");break;
        }
        tCANMsgObject tx={0};
        tx.ui32MsgID=0x600u+NODE;tx.ui32MsgLen=8;tx.pui8MsgData=bytes;
        bool ok=false,matched=false;
        uint32_t start=now();
        ++attempts;
        if (basic) {
            if (R(CAN_O_IF1CRQ)&0x8000u) {mark_fault("IF1_BUSY");break;}
            R(CAN_O_IF1ARB1)=0;
            R(CAN_O_IF1ARB2)=0x2000u|(tx.ui32MsgID<<2);
            R(CAN_O_IF1MCTL)=8u;
            for(unsigned k=0;k<4;k++) R(CAN_O_IF1DA1+k*4)=bytes[k*2]|((uint32_t)bytes[k*2+1]<<8);
            if (R(CAN_O_IF1ARB2)!=(0x2000u|(tx.ui32MsgID<<2))||(R(CAN_O_IF1MCTL)&15u)!=8u) {
                mark_fault("IF1_READBACK");break;
            }
            R(CAN_O_IF1CRQ)=0x8000u;
        } else CANMessageSet(BASE,TX_OBJ,&tx,MSG_OBJ_TYPE_TX);
        while (!fault&&!elapsed(start,50000u)) {
            read_status(&ok);
            uint8_t d[8]; tCANMsgObject rx;
            if (basic) {
                uint32_t mc=R(CAN_O_IF2MCTL);
                if (mc&0x8000u) {
                    uint32_t arb=R(CAN_O_IF2ARB2);
                    for(unsigned k=0;k<4;k++) {
                        uint32_t w=R(CAN_O_IF2DA1+k*4);
                        d[k*2]=(uint8_t)w;d[k*2+1]=(uint8_t)(w>>8);
                    }
                    if ((mc&0x4000u)||(mc&15u)!=8u||(arb&0x4000u)||((arb>>2)&0x7ffu)!=tx.ui32MsgID||memcmp(d,bytes,8))
                        mark_fault("BASIC_PAYLOAD");
                    else matched=true;
                    R(CAN_O_IF2MCTL)=mc&~0xc000u;
                }
            } else if (get_rx(SDO_OBJ,tx.ui32MsgID,&rx,d)) {
                if (rx.ui32MsgLen!=8||memcmp(d,bytes,8)) mark_fault("LOOPBACK_PAYLOAD");
                else matched=true;
            }
            bool pending=basic?(R(CAN_O_IF1CRQ)&0x8000u)!=0:(CANStatusGet(BASE,CAN_STS_TXREQUEST)&1u)!=0;
            if (ok&&matched&&!pending) break;
        }
        bool pending=basic?(R(CAN_O_IF1CRQ)&0x8000u)!=0:(CANStatusGet(BASE,CAN_STS_TXREQUEST)&1u)!=0;
        if (!fault&&(!ok||!matched||pending)) mark_fault("LOOPBACK_TIMEOUT");
        if (fault) break;
        ++confirmed;++valid;
        uint32_t dt=(now()-start)/ticks_us;
        if(dt<min_reply)min_reply=dt;
        if(dt>max_reply)max_reply=dt;
    }
    if (basic) R(CAN_O_IF1CRQ)=0;
    CANDisable(BASE);
    if (!fault&&valid==count) out("SELFTEST,exact_payloads=PASS,silent=1\r\n");
}
static void change_clock(bool pll) {
    SysCtlClockSet((pll?(SYSCTL_SYSDIV_2_5|SYSCTL_USE_PLL):(SYSCTL_SYSDIV_1|SYSCTL_USE_OSC))|
                    SYSCTL_OSC_MAIN|SYSCTL_XTAL_16MHZ);
    sysclk=pll?80000000u:16000000u; ticks_us=sysclk/1000000u; prescale=pll?5u:1u;
    UARTConfigSetExpClk(UART0_BASE,sysclk,115200,
                        UART_CONFIG_WLEN_8|UART_CONFIG_STOP_ONE|UART_CONFIG_PAR_NONE);
}
static void campaign(unsigned id,unsigned count) {
    p=&profiles[id];
    basic=id==13u; loopback=id==12u||basic;
    first_seen=false; previous_err=0;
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
    while(UARTBusy(UART0_BASE)){}
    if ((id==14u)!=(sysclk==80000000u)) change_clock(id==14u);
    can_setup();
    if (loopback) { if (!fault) self_test(count); }
    else {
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
    }
    CANDisable(BASE);
    CANErrCntrGet(BASE,&rec,&tec);
    report_first();
    snprintf(line,sizeof(line),
        "END,profile=%u,result=%s,reason=%s,planned=%u,test_valid=%lu,attempted=%lu,confirmed=%lu,ack_events=%lu,recovered=%lu,lec=%lu,tec=%lu,rec=%lu,peak_tec=%lu,peak_rec=%lu,min_reply_us=%lu,max_reply_us=%lu,min_gap_us=%lu,max_gap_us=%lu\r\n",
        id,(!fault && valid==count+(loopback?0u:1u))?"PASS":"STOPPED",reason,count,
        (unsigned long)(loopback?valid:(valid?valid-1u:0u)),(unsigned long)attempts,
        (unsigned long)confirmed,(unsigned long)ack_events,(unsigned long)recovered,
        (unsigned long)last_lec,(unsigned long)tec,(unsigned long)rec,
        (unsigned long)peak_tec,(unsigned long)peak_rec,
        (unsigned long)(min_reply==UINT32_MAX?0:min_reply),(unsigned long)max_reply,
        (unsigned long)(min_gap==UINT32_MAX?0:min_gap),(unsigned long)max_gap);
    out(line);
    out("READY,V=3,CAN_DISABLED\r\n");
}
int main(void) {
    setup_console();
    out("\r\nREADY,V=3,CAN_DISABLED\r\n");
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
            if (!overflow && strcmp(command,"?")==0) out("READY,V=3,CAN_DISABLED\r\n");
            else if (!overflow && sscanf(command,"R,%u,%u%c",&id,&count,&extra)==2 &&
                     id<sizeof(profiles)/sizeof(profiles[0]) && count>=1u && count<=222u)
                campaign(id,count);
            else out("ERR,COMMAND\r\n");
            n=0; overflow=false;
        } else if (n<sizeof(command)-1u && !overflow) command[n++]=(char)c;
        else overflow=true;
    }
}
