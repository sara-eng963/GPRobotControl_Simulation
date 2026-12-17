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
#define TEST_COUNT 222u
#define TICKS_US 16u
#define RESPONSE_US 50000u
#define GAP_US 100000u
#define HB_TIMEOUT_US 2500000u
static uint32_t attempts, confirmed, valid, rx_count, last_hb;
static uint32_t last_status, last_lec, tec, rec, heartbeat_state;
static bool heartbeat_seen, fault;
static const char *reason = "NONE";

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
    uint32_t s = CANStatusGet(BASE, CAN_STS_CONTROL);
    uint32_t lec = s & CAN_STATUS_LEC_MSK;
    if (s & CAN_STATUS_TXOK) {
        if (tx_ok) *tx_ok = true;
    }
    if (lec >= 1u && lec <= 6u) {
        last_lec = lec;
        last_status = s;
        mark_fault(lec == CAN_STATUS_LEC_ACK ? "ACK" : "CAN_ERROR");
    }
    CANErrCntrGet(BASE, &rec, &tec);
    if (s & (CAN_STATUS_BUS_OFF | CAN_STATUS_EPASS | CAN_STATUS_EWARN)) {
        last_status = s;
        mark_fault("CAN_STATE");
    }
    if (tec || rec) mark_fault("ERROR_COUNTER");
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
    CANInit(BASE);
    /* 16 MHz crystal, 16 tq/bit, 1 Mbps, 81.25% sample point, SJW 1 tq. */
    tCANBitClkParms timing = {
        .ui32SyncPropPhase1Seg = 12,
        .ui32Phase2Seg = 3,
        .ui32SJW = 1,
        .ui32QuantumPrescaler = 1
    };
    CANBitTimingSet(BASE, &timing);
    CANRetrySet(BASE, false);
    rx_setup(SDO_OBJ, 0x580u+NODE, 8);
    rx_setup(HB_OBJ, 0x700u+NODE, 1);
    CANBitTimingGet(BASE, &timing);
    char line[180];
    snprintf(line, sizeof(line), "TIMING,clock=%lu,prescaler=%lu,tseg1=%lu,tseg2=%lu,sjw=%lu,retry=%u\r\n",
        (unsigned long)CLOCK_HZ, (unsigned long)timing.ui32QuantumPrescaler,
        (unsigned long)timing.ui32SyncPropPhase1Seg, (unsigned long)timing.ui32Phase2Seg,
        (unsigned long)timing.ui32SJW, (unsigned)CANRetryGet(BASE));
    out(line);
    if (timing.ui32QuantumPrescaler != 1 || timing.ui32SyncPropPhase1Seg != 12 ||
        timing.ui32Phase2Seg != 3 || timing.ui32SJW != 1 || CANRetryGet(BASE)) {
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
    tx.ui32MsgLen = 8;
    tx.pui8MsgData = data;
    bool tx_ok = false, matched = false;
    uint32_t value = 0, reply_us = 0;
    uint32_t start = now();
    ++attempts;
    CANMessageSet(BASE, TX_OBJ, &tx, MSG_OBJ_TYPE_TX);
    while (!elapsed(start, RESPONSE_US)) {
        read_status(&tx_ok);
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
    read_status(&tx_ok);
    bool done = !(CANStatusGet(BASE,CAN_STS_TXREQUEST)&1u);
    if (tx_ok && done) ++confirmed;
    if (!fault && (!tx_ok || !matched || !done)) mark_fault("TX_OR_REPLY_TIMEOUT");
    if (fault) CANDisable(BASE);
    bool ok = !fault && tx_ok && matched && done;
    if (ok) ++valid;
    char line[250];
    snprintf(line, sizeof(line),
        "READ,seq=%lu,id=606,dlc=8,index=%04X,sub=%u,tx_done=%u,tx_ok=%u,matched=%u,value=%08lX,observed_reply_us=%lu,ok=%u\r\n",
        (unsigned long)attempts,(unsigned)index,(unsigned)sub,(unsigned)done,
        (unsigned)tx_ok,(unsigned)matched,(unsigned long)value,(unsigned long)reply_us,(unsigned)ok);
    out(line);
    return ok;
}
int main(void) {
    setup_console();
    out("\r\nTIVA_CAN_READY,node=6,can=CAN0,rx=PB4,tx=PB5,bitrate=1000000,single_shot=1\r\n");
    out("READ ONLY. Sole active controller; independent motor torque inhibition required. r=one test, reset to repeat.\r\n");
    /* No CAN initialization or transmission before explicit authorization. */
    while (UARTCharGet(UART0_BASE) != 'r') {}
    can_setup();
    uint32_t start = now();
    while (!fault && !heartbeat_seen && !elapsed(start, 3000000u)) {
        read_status(NULL); poll_hb(); unexpected_sdo();
    }
    if (!heartbeat_seen) mark_fault("ENTRY_HEARTBEAT_OR_BUS");
    char line[240];
    snprintf(line,sizeof(line),"ENTRY,heartbeat=%u,state=%lu\r\n",
        (unsigned)heartbeat_seen,(unsigned long)heartbeat_state);
    out(line);
    if (!fault && read_sdo(0x6041, 0, 0x4b)) {
        for (uint32_t i=0; i<TEST_COUNT && !fault; ++i) {
            if (!poll_idle(GAP_US) || !read_sdo(0x1016, 1, 0x43)) break;
        }
    }
    CANDisable(BASE);
    CANErrCntrGet(BASE,&rec,&tec);
    snprintf(line,sizeof(line),
        "END,driver=tiva, result=%s,reason=%s,test_valid=%lu,planned=222,attempted_including_entry=%lu,confirmed=%lu,valid_including_entry=%lu,rx_filtered=%lu\r\n",
        (!fault && valid==TEST_COUNT+1u)?"PASS":"STOPPED",reason,
        (unsigned long)(valid?valid-1u:0u),(unsigned long)attempts,
        (unsigned long)confirmed,(unsigned long)valid,(unsigned long)rx_count);
    out(line);
    snprintf(line,sizeof(line),"STATUS,lec=%lu,status=0x%08lX,tec=%lu,rec=%lu\r\n",
        (unsigned long)last_lec,(unsigned long)last_status,(unsigned long)tec,(unsigned long)rec);
    out(line);
    out("CAN disabled. No more transmissions. No motion authorization. Reset only with independent inhibition.\r\n");
    for (;;) {}
}
