/* TM4C123GH6PM CAN0 evidence recorder. Fixed CANopen uploads only.
 * TI SPMS376E ch.17. One owner per interface, no interrupts or retries. */
#include <stdbool.h>
#include <stdint.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "inc/hw_can.h"
#include "inc/hw_gpio.h"
#include "inc/hw_sysctl.h"
#include "inc/hw_timer.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "driverlib/timer.h"
#include "driverlib/can.h"

#define C(reg) HWREG(CAN0_BASE + CAN_O_##reg)
#define G(reg) HWREG(GPIO_PORTB_BASE + GPIO_O_##reg)
#define S(reg) HWREG(SYSCTL_##reg)
#define RX GPIO_PIN_4
#define TX GPIO_PIN_5
#define PINS (RX | TX)
#define TX_LATCH HWREG(GPIO_PORTB_BASE + (TX << 2))
#define READY "READY,V=4,CAN_DISABLED"
#define OBJ(n) (1u << ((n)-1))
#define EXACT (CAN_IF1MSK2_MXTD | CAN_IF1MSK2_MDIR | (0x7ffu << 2))
#define ALL_FIELDS (CAN_IF1CMSK_MASK | CAN_IF1CMSK_ARB | CAN_IF1CMSK_CONTROL | CAN_IF1CMSK_DATAA | CAN_IF1CMSK_DATAB)
enum { SDO=1, HB, PDO1, PDO3, REQUEST, SEND };
enum { SDK_LOOP, RAW_LOOP, BASIC_LOOP, PLL_LOOP, ACK_ONLY, RAW8, SDK8, RAW4,
       TRACE8, TRACE4, SLEW8, MONITOR, HOLD8, STATUS8, PLL8, QUIET8, FEEDBACK, PROFILE_COUNT };
typedef struct {
    unsigned id, node, count, dlc, ctl, mode;
    bool loop, basic, sdk, scope, passive;
    unsigned attempts, confirmed, valid, peak_tec, peak_rec, rx[7], last_hb, last_pdo;
    unsigned state, value, min_reply, max_reply, min_gap, max_gap, last_start;
    unsigned last_sts, last_err, tx_seen, hb_age, pdo_age, uploads4, uploads8;
    unsigned pdo_tick[2], max_interval[2], raw[2][2];
    const char *fault;
} Run;
static Run r;
static unsigned mhz = 16;
static const uint8_t status_req[8]={0x40,0x41,0x60,0,0,0,0,0};
static const uint8_t test_req[8]={0x40,0x16,0x10,1,0,0,0,0};

static void print(const char *fmt, ...) __attribute__((format(printf,1,2)));
static void print(const char *fmt, ...) {
    char line[400];
    va_list ap;
    va_start(ap,fmt);
    int n=vsnprintf(line,sizeof line,fmt,ap);
    va_end(ap);
    const char *s=(n<0 || (unsigned)n>=sizeof line)?"ERR,LOG_SIZE":line;
    while (*s) UARTCharPut(UART0_BASE,*s++);
    UARTCharPut(UART0_BASE,'\r');
    UARTCharPut(UART0_BASE,'\n');
}
static inline unsigned now(void) { return HWREG(TIMER0_BASE+TIMER_O_TAV); }
static bool elapsed(unsigned start,unsigned us) { return now()-start >= us*mhz; }
static bool fail(const char *why) {
    if (!r.fault) r.fault=why;
    return false;
}
static bool ready(uint32_t peripheral) {
    for (unsigned i=0;i<100000;i++)
        if (SysCtlPeripheralReady(peripheral)) return true;
    return fail("PERIPHERAL_TIMEOUT");
}
static bool enable(uint32_t peripheral) {
    SysCtlPeripheralEnable(peripheral);
    return ready(peripheral);
}
static void park(void) {
    /* Preload high before switching ownership. Never drive the CAN test override. */
    TX_LATCH=TX;
    G(DIR)|=TX;
    G(AFSEL)&=~TX;
    G(DEN)|=TX;
    TX_LATCH=TX;
}
static void clock_set(unsigned target) {
    SysCtlClockSet(SYSCTL_OSC_MAIN|SYSCTL_XTAL_16MHZ|
        (target==80 ? (SYSCTL_SYSDIV_2_5|SYSCTL_USE_PLL) : (SYSCTL_SYSDIV_1|SYSCTL_USE_OSC)));
    mhz=target;
    UARTConfigSetExpClk(UART0_BASE,mhz*1000000u,115200,
        UART_CONFIG_WLEN_8|UART_CONFIG_STOP_ONE|UART_CONFIG_PAR_NONE);
}
static bool clock_ok(void) {
    unsigned a=S(RCC),b=S(RCC2);
    if (SysCtlClockGet()!=mhz*1000000u ||
        (a&(SYSCTL_RCC_XTAL_M|SYSCTL_RCC_MOSCDIS))!=SYSCTL_RCC_XTAL_16MHZ) return false;
    if (mhz==16) return !(b&SYSCTL_RCC2_USERCC2) &&
        (a&(SYSCTL_RCC_BYPASS|SYSCTL_RCC_OSCSRC_M|SYSCTL_RCC_USESYSDIV))==SYSCTL_RCC_BYPASS;
    return (S(PLLSTAT)&SYSCTL_PLLSTAT_LOCK) && (a&SYSCTL_RCC_USESYSDIV) &&
        (b&(SYSCTL_RCC2_USERCC2|SYSCTL_RCC2_DIV400|SYSCTL_RCC2_SYSDIV2_M|
            SYSCTL_RCC2_SYSDIV2LSB|SYSCTL_RCC2_PWRDN2|SYSCTL_RCC2_BYPASS2|
            SYSCTL_RCC2_OSCSRC2_M))==(SYSCTL_RCC2_USERCC2|SYSCTL_RCC2_DIV400|(4u<<22));
}
static bool boot(void) {
    if (!enable(SYSCTL_PERIPH_GPIOB)) return false;
    park();
    if (!enable(SYSCTL_PERIPH_GPIOA)||!enable(SYSCTL_PERIPH_UART0)) return false;
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE,GPIO_PIN_0|GPIO_PIN_1);
    clock_set(16);
    if (!enable(SYSCTL_PERIPH_TIMER0)||!enable(SYSCTL_PERIPH_CAN0)) return false;
    TimerConfigure(TIMER0_BASE,TIMER_CFG_PERIODIC_UP);
    TimerLoadSet(TIMER0_BASE,TIMER_A,UINT32_MAX);
    TimerEnable(TIMER0_BASE,TIMER_A);
    C(CTL)=CAN_CTL_INIT|CAN_CTL_DAR;
    return (C(CTL)&CAN_CTL_INIT) && TX_LATCH==TX;
}

/* IF1 writes, IF2 reads. Never use a message number as a Basic mode command. */
static bool idle_if(unsigned offset) {
    unsigned t=now();
    while (HWREG(CAN0_BASE+offset)&CAN_IF1CRQ_BUSY)
        if (elapsed(t,100)) return fail(offset==CAN_O_IF1CRQ?"IF1_BUSY":"IF2_BUSY");
    return true;
}
static bool fetch(unsigned obj,bool consume) {
    if (!idle_if(CAN_O_IF2CRQ)) return false;
    C(IF2CMSK)=ALL_FIELDS|(consume?(CAN_IF1CMSK_NEWDAT|CAN_IF1CMSK_CLRINTPND):0);
    C(IF2CRQ)=obj;
    return idle_if(CAN_O_IF2CRQ);
}
static void data_put(const uint8_t *d) {
    for (unsigned i=0;i<4;i++)
        HWREG(CAN0_BASE+CAN_O_IF1DA1+4*i)=d[2*i]|((unsigned)d[2*i+1]<<8);
}
static bool clear_ram(void) {
    if (!idle_if(CAN_O_IF1CRQ)) return false;
    C(IF1CMSK)=CAN_IF1CMSK_WRNRD|ALL_FIELDS|CAN_IF1CMSK_CLRINTPND;
    C(IF1MSK1)=0; C(IF1MSK2)=0; C(IF1ARB1)=0; C(IF1ARB2)=0; C(IF1MCTL)=0;
    data_put((const uint8_t[8]){0});
    for (unsigned i=1;i<=32;i++) {
        C(IF1CRQ)=i;
        if (!idle_if(CAN_O_IF1CRQ)) return false;
    }
    return !(C(MSG1VAL)|C(MSG2VAL)|C(TXRQ1)|C(TXRQ2)|C(NWDA1)|C(NWDA2)|
             C(MSG1INT)|C(MSG2INT)) || fail("RAM_CLEAR");
}
static unsigned ident(unsigned obj) {
    static const unsigned ids[]={0,0x580,0x700,0x180,0x380,0x600,0x600};
    return (r.loop?0x600:ids[obj])+r.node;
}
static bool filter(unsigned obj) {
    unsigned id=ident(obj),len=obj==HB?1:8;
    if (!idle_if(CAN_O_IF1CRQ)) return false;
    if (r.sdk) {
        tCANMsgObject m={.ui32MsgID=id,.ui32MsgIDMask=0x7ff,.ui32MsgLen=len,
            .ui32Flags=MSG_OBJ_USE_ID_FILTER|MSG_OBJ_USE_EXT_FILTER|MSG_OBJ_USE_DIR_FILTER};
        CANMessageSet(CAN0_BASE,obj,&m,MSG_OBJ_TYPE_RX);
    } else {
        C(IF1MSK1)=0; C(IF1MSK2)=EXACT;
        C(IF1ARB1)=0; C(IF1ARB2)=CAN_IF1ARB2_MSGVAL|(id<<2);
        C(IF1MCTL)=CAN_IF1MCTL_UMASK|CAN_IF1MCTL_EOB|len;
        C(IF1CMSK)=CAN_IF1CMSK_WRNRD|ALL_FIELDS;
        C(IF1CRQ)=obj;
    }
    if (!idle_if(CAN_O_IF1CRQ)||!fetch(obj,false)) return false;
    print("FILTER,obj=%u,MSK=%04lX%04lX,ARB=%04lX%04lX,MCTL=%04lX",
        obj,C(IF2MSK2),C(IF2MSK1),C(IF2ARB2),C(IF2ARB1),C(IF2MCTL));
    /* MSK2[13] is reserved (reset one). Low 18 ID bits are unused for SFF. */
    return ((C(IF2ARB2)&0xfffc)==(CAN_IF1ARB2_MSGVAL|(id<<2)) &&
            (C(IF2MSK2)&EXACT)==EXACT &&
            (C(IF2MCTL)&0xff8f)==(CAN_IF1MCTL_UMASK|CAN_IF1MCTL_EOB|len)) || fail("FILTER_READBACK");
}
static bool mode_ok(void) {
    return ((C(CTL)&0xffu)==r.ctl && (!(r.ctl&CAN_CTL_TEST) ||
            (C(TST)&0x7cu)==r.mode)) || fail("MODE_CHANGED");
}
static bool setup(void) {
    park();
    SysCtlPeripheralReset(SYSCTL_PERIPH_CAN0);
    if (!ready(SYSCTL_PERIPH_CAN0)) return false;
    if (!(C(CTL)&CAN_CTL_INIT)) return fail("RESET_INIT");
    /* CANBitTimingSet in 2.2.0.295 drops INIT on return. Do not use here. */
    r.mode=r.loop?(CAN_TST_SILENT|CAN_TST_LBACK|(r.basic?CAN_TST_BASIC:0)):
           r.passive?CAN_TST_SILENT:0;
    r.ctl=CAN_CTL_DAR|((r.mode||r.scope)?CAN_CTL_TEST:0);
    unsigned bit=(11u<<8)|(2u<<12)|(mhz/16-1);
    C(CTL)=r.ctl|CAN_CTL_INIT|CAN_CTL_CCE;
    C(BIT)=bit; C(BRPE)=0;
    C(CTL)=r.ctl|CAN_CTL_INIT;
    if (!clear_ram()) return false;
    if (!r.basic) {
        unsigned objects=r.loop?1:REQUEST;
        for (unsigned i=1;i<=objects;i++) if (!filter(i)) return false;
        if (C(MSG1VAL)!=(1u<<objects)-1u) return fail("VALID_MAP");
    }
    if (r.ctl&CAN_CTL_TEST) C(TST)=r.mode;
    bool parked=r.loop||r.passive;
    GPIOPinConfigure(GPIO_PB4_CAN0RX);
    GPIOPinConfigure(GPIO_PB5_CAN0TX);
    G(AMSEL)&=~PINS;
    GPIOPinTypeCAN(GPIO_PORTB_BASE,parked?RX:PINS);
    if (r.id==SLEW8)
        GPIOPadConfigSet(GPIO_PORTB_BASE,TX,GPIO_STRENGTH_8MA_SC,GPIO_PIN_TYPE_STD);
    print("AUDIT,hz_config=%lu,DID0=%08lX,DID1=%08lX,RCC=%08lX,RCC2=%08lX,PLLSTAT=%lX,RCGCCAN=%lX,PRCAN=%lX,CTL=%lX,BIT=%lX,BRPE=%lX,TST=%lX,VAL=%lX",
        (unsigned long)SysCtlClockGet(),S(DID0),S(DID1),S(RCC),S(RCC2),S(PLLSTAT),S(RCGCCAN),S(PRCAN),
        C(CTL),C(BIT),C(BRPE),C(TST),C(MSG1VAL));
    print("GPIO,AFSEL=%lX,PCTL=%lX,DEN=%lX,AMSEL=%lX,DIR=%lX,DR2R=%lX,DR4R=%lX,DR8R=%lX,SLR=%lX,ODR=%lX,PUR=%lX,PDR=%lX",
        G(AFSEL),G(PCTL),G(DEN),G(AMSEL),G(DIR),G(DR2R),G(DR4R),G(DR8R),G(SLR),G(ODR),G(PUR),G(PDR));
    unsigned mux=parked?RX:PINS;
    if ((G(AFSEL)&PINS)!=mux || (G(PCTL)&0xff0000u)!=0x880000u ||
        (G(DEN)&PINS)!=PINS || ((G(AMSEL)|G(ODR)|G(PUR)|G(PDR))&PINS) ||
        (G(DR8R)&mux)!=mux || (G(SLR)&mux)!=(r.id==SLEW8?TX:0) ||
        (parked && (!(G(DIR)&TX)||TX_LATCH!=TX))) return fail("PADS");
    if (!clock_ok() || C(BIT)!=bit || C(BRPE)!=0 || (C(CTL)&255)!=(r.ctl|CAN_CTL_INIT) ||
        ((r.ctl&CAN_CTL_TEST) && (C(TST)&0x7c)!=r.mode)) return fail("CONFIG_READBACK");
    C(STS)=CAN_STS_LEC_NOEVENT;
    C(CTL)=r.ctl;
    return mode_ok();
}

/* Read STS once per sample. TXOK stays sticky until the next submission.
 * Reading STS acknowledges status IRQ, never use a debugger watch on it. */
static struct { unsigned tick,sts,err,ctl,tst,rq,nw,val,pnd,if1[11],if2[11]; } first;
static bool status(void) {
    unsigned s=C(STS),e=C(ERR),lec=s&CAN_STS_LEC_M;
    unsigned tec=e&255u,rec=(e>>8)&127u;
    r.last_sts=s; r.last_err=e;
    if (s&CAN_STS_TXOK) r.tx_seen=1;
    if (tec>r.peak_tec) r.peak_tec=tec;
    if (rec>r.peak_rec) r.peak_rec=rec;
    if ((lec && lec!=7)||e||(s&0xe0)) {
        first.tick=now(); first.sts=s; first.err=e;
        first.ctl=C(CTL); first.tst=C(TST); first.rq=C(TXRQ1); first.nw=C(NWDA1);
        first.val=C(MSG1VAL); first.pnd=C(MSG1INT);
        for (unsigned i=0;i<11;i++) {
            first.if1[i]=HWREG(CAN0_BASE+CAN_O_IF1CRQ+4*i);
            first.if2[i]=HWREG(CAN0_BASE+CAN_O_IF2CRQ+4*i);
        }
        return fail((s&0xe0)||(e&CAN_ERR_RP)?"CAN_STATE":
            lec==3?"ACK":lec==4?"BIT1":lec==5?"BIT0":(lec&&lec!=7)?"CAN_ERROR":"COUNTER");
    }
    if (UARTCharsAvail(UART0_BASE)) {
        (void)UARTCharGetNonBlocking(UART0_BASE);
        return fail("SERIAL_STOP");
    }
    return true;
}
static bool receive(unsigned obj,uint8_t *d,unsigned *len) {
    if (!r.basic) {
        if (!(C(NWDA1)&OBJ(obj))) return false;
        if (!fetch(obj,true)) return false;
    }
    unsigned mc=C(IF2MCTL);
    if (!(mc&CAN_IF1MCTL_NEWDAT)) return r.basic?false:fail("RX_STALE");
    unsigned arb=C(IF2ARB2);
    *len=mc&15;
    if ((mc&CAN_IF1MCTL_MSGLST)||*len>8||(arb&CAN_IF1ARB2_XTD)||
        ((arb>>2)&0x7ff)!=ident(obj) ||
        (!r.basic && (!(arb&CAN_IF1ARB2_MSGVAL)||(arb&CAN_IF1ARB2_DIR)||
                      (mc&CAN_IF1MCTL_TXRQST)))) return fail("RX_LOST_OR_INVALID");
    for (unsigned i=0;i<4;i++) {
        unsigned x=HWREG(CAN0_BASE+CAN_O_IF2DA1+4*i);
        d[2*i]=x; d[2*i+1]=x>>8;
    }
    if (r.basic) C(IF2MCTL)=mc&~(CAN_IF1MCTL_NEWDAT|CAN_IF1MCTL_MSGLST);
    r.rx[obj]++;
    return true;
}
static unsigned le32(const uint8_t *d) {
    return d[0]|((unsigned)d[1]<<8)|((unsigned)d[2]<<16)|((unsigned)d[3]<<24);
}
static bool background(bool waiting) {
    if (!status()) return false;
    if (r.loop) return true;
    unsigned map=C(NWDA1);
    uint8_t d[8]; unsigned len;
    for (unsigned obj=waiting?HB:SDO;obj<=REQUEST;obj++) {
        if (!(map&OBJ(obj))) continue;
        if (!receive(obj,d,&len)) return false;
        if (obj==HB) {
            if (len!=1 || (d[0]!=5 && d[0]!=127)) return fail("HEARTBEAT_STATE");
            r.last_hb=now(); r.state=d[0];
        } else if (obj==PDO1||obj==PDO3) {
            r.last_pdo=now();
            if (r.id!=FEEDBACK) continue;
            if (len!=(obj==PDO1?6u:8u)) return fail("PDO_DLC");
            unsigned i=obj-PDO1;
            unsigned interval=(r.last_pdo-r.pdo_tick[i])/mhz;
            if (r.rx[obj]>1 && interval>r.max_interval[i]) r.max_interval[i]=interval;
            r.pdo_tick[i]=r.last_pdo;
            r.raw[i][0]=le32(d);
            r.raw[i][1]=obj==PDO1?(d[4]|((unsigned)d[5]<<8)):le32(d+4);
            if (obj==PDO1 && r.raw[i][1]!=0x0434) return fail("PDO_STATUS_CHANGED");
        }
        else if (!r.passive) return fail(obj==REQUEST?"OTHER_MASTER":"UNEXPECTED_SDO");
        else if (obj==REQUEST && len>=4 && d[0]==0x40) {
            r.uploads4+=len==4; r.uploads8+=len==8;
        }
    }
    if (!r.passive && r.rx[HB] && elapsed(r.last_hb,2500000)) return fail("HEARTBEAT_TIMEOUT");
    return true;
}

/* Local pin observation only. Group timing brackets the reads, not a calibrated
 * sampler. Preserve one reference and the last window without UART stalls. */
typedef struct { unsigned start,end; uint8_t level[8]; } Block;
typedef struct { unsigned seq,index,n; Block blocks[400]; } Window;
static Window windows[2];
static void sample_rx(Window *w,const uint8_t *req) {
    w->seq=r.attempts; w->index=req[1]|(req[2]<<8);
    unsigned t=now();
    for (w->n=0;w->n<400 && !elapsed(t,160);w->n++) {
        Block *b=&w->blocks[w->n];
        b->start=now();
        for (unsigned k=0;k<8;k++) b->level[k]=C(TST);
        b->end=now();
    }
}
static void dump_window(const Window *w) {
    if (!w->n) return;
    print("WINDOW,seq=%u,index=%04X,dlc=%u,blocks=%u,ticks_us=%u",w->seq,w->index,r.dlc,w->n,mhz);
    for (unsigned j=0;j<w->n;j++) {
        const Block *b=&w->blocks[j];
        unsigned v=0;
        for (unsigned k=0;k<8;k++) v=v*2+((b->level[k]>>7)&1u);
        print("PIN,%u,%u,%02X",b->start-w->blocks[0].start,b->end-b->start,v);
    }
}
static bool submit(const uint8_t *req) {
    if (!mode_ok() || !idle_if(CAN_O_IF1CRQ)) return false;
    if (!r.basic && (C(TXRQ1)||C(TXRQ2))) return fail("PENDING");
    unsigned id=ident(SEND);
    if (!r.sdk) {
        unsigned arb=(id<<2)|CAN_IF1ARB2_DIR|(r.basic?0:CAN_IF1ARB2_MSGVAL);
        C(IF1ARB1)=0; C(IF1ARB2)=arb;
        C(IF1MCTL)=r.dlc|(r.basic?0:CAN_IF1MCTL_EOB);
        data_put(req);
        if (C(IF1ARB2)!=arb || (C(IF1MCTL)&15)!=r.dlc ||
            C(IF1DA1)!=(req[0]|((unsigned)req[1]<<8)) ||
            C(IF1DA2)!=(req[2]|((unsigned)req[3]<<8)) || C(IF1DB1)||C(IF1DB2))
            return fail("STAGING");
        if (!r.basic) C(IF1CMSK)=CAN_IF1CMSK_WRNRD|CAN_IF1CMSK_ARB|
            CAN_IF1CMSK_CONTROL|CAN_IF1CMSK_TXRQST|CAN_IF1CMSK_DATAA|CAN_IF1CMSK_DATAB;
    }
    if (!status()) return false;
    C(STS)=CAN_STS_LEC_NOEVENT;
    r.tx_seen=0;
    unsigned t=now(),gap=(t-r.last_start)/mhz;
    if (r.attempts && gap<r.min_gap) r.min_gap=gap;
    if (r.attempts && gap>r.max_gap) r.max_gap=gap;
    r.last_start=t;
    r.hb_age=r.rx[HB]?(t-r.last_hb)/mhz:UINT32_MAX;
    r.pdo_age=(r.rx[PDO1]+r.rx[PDO3])?(t-r.last_pdo)/mhz:UINT32_MAX;
    r.attempts++;
    if (r.sdk) {
        tCANMsgObject m={.ui32MsgID=id,.ui32MsgLen=r.dlc,.pui8MsgData=(uint8_t *)req};
        CANMessageSet(CAN0_BASE,SEND,&m,MSG_OBJ_TYPE_TX);
    } else C(IF1CRQ)=r.basic?CAN_IF1CRQ_BUSY:SEND;
    if (r.scope) sample_rx(&windows[r.attempts>2],req);
    return r.basic||idle_if(CAN_O_IF1CRQ);
}

static bool transaction(const uint8_t *req) {
    if (!background(false)||!submit(req)) return false;
    bool matched=false;
    unsigned dt=0;
    do {
        if (!background(true)) return false;
        unsigned len;
        uint8_t d[8];
        if (receive(SDO,d,&len)) {
            if (matched || (len!=r.dlc && r.loop)) return fail("RX_LENGTH_OR_DUPLICATE");
            if (r.loop) {
                if (memcmp(req,d,len)) return fail("LOOP_DATA");
            } else {
                if (len!=8 || memcmp(d+1,req+1,3)) return fail("SDO_MISMATCH");
                r.value=le32(d+4);
                if (d[0]==0x80) return fail("SDO_ABORT");
                if (req==status_req) {
                    r.value&=0xffff;
                    /* Match the recorded AVATAR baseline. Not a safety interlock. */
                    if (d[0]!=0x4b || r.value!=0x0434) return fail("STATUSWORD");
                } else if (d[0]!=0x43) return fail("SDO_COMMAND");
                else if (r.node==6 && r.value!=0x007f03e8) return fail("VALUE_CHANGED");
            }
            dt=(now()-r.last_start)/mhz;
            matched=true;
        }
        if (r.fault) return false;
        if (r.tx_seen && matched &&
            !(r.basic?(C(IF1CRQ)&CAN_IF1CRQ_BUSY):(C(TXRQ1)&OBJ(SEND)))) {
            if (!status()) return false;
            r.confirmed++;
            if (dt<r.min_reply) r.min_reply=dt;
            if (dt>r.max_reply) r.max_reply=dt;
            return true;
        }
    } while (!elapsed(r.last_start,50000));
    return fail(r.tx_seen?"NO_REPLY":matched?"NO_TXOK":"NO_TX_CONFIRM");
}
static bool phase_gate(void) {
    if (r.id!=QUIET8) return true;
    unsigned t=now();
    while (!(r.rx[PDO1]+r.rx[PDO3]) || !elapsed(r.last_pdo,10000) || elapsed(r.last_pdo,30000)) {
        if (!background(false)) return false;
        if (elapsed(t,250000)) return fail("NO_PDO_WINDOW");
    }
    return true;
}
/* No application TX. Normal protocol participation so the motor has an ACK peer.
 * Monitor each stream separately; their latest payloads are not a synchronized pair. */
static void feedback(void) {
    unsigned start=now();
    r.pdo_tick[0]=r.pdo_tick[1]=start;
    for (unsigned i=1;i<=60;i++) {
        while (!elapsed(start,i*1000000u)) {
            if (!background(false)) return;
            if ((!r.rx[HB] && elapsed(start,2500000)) ||
                elapsed(r.pdo_tick[0],150000)||elapsed(r.pdo_tick[1],150000)||
                r.max_interval[0]>150000||r.max_interval[1]>150000) {
                fail("FEEDBACK_GAP"); return;
            }
            if (r.tx_seen || C(TXRQ1) || C(TXRQ2)) { fail("UNEXPECTED_TX"); return; }
        }
        print("PDO,s=%u,hb=%u,n1=%u,n3=%u,first1=%08X,sw=%04X,first3=%08X,last3=%08X,max1_us=%u,max3_us=%u",
              i,r.rx[HB],r.rx[PDO1],r.rx[PDO3],r.raw[0][0],r.raw[0][1],r.raw[1][0],r.raw[1][1],
              r.max_interval[0],r.max_interval[1]);
    }
    background(false);
}
static void run_tests(void) {
    if (r.id==FEEDBACK) { feedback(); return; }
    if (r.passive || r.id==ACK_ONLY) {
        unsigned t=now();
        while (!elapsed(t,5000000)) if (!background(false)) return;
        if (r.passive ? !r.rx[REQUEST] : !r.rx[HB]) fail("NO_TARGET_TRAFFIC");
        return;
    }
    if (!r.loop) {
        unsigned t=now();
        while (!r.rx[HB] || (r.id==HOLD8 && !elapsed(t,5000000))) {
            if (!background(false)) return;
            if (!r.rx[HB] && elapsed(t,3000000)) { fail("NO_HEARTBEAT"); return; }
        }
        if (!phase_gate() || !transaction(status_req)) return;
        print("ENTRY,state=%u,status=%04X,hb_age_us=%u",r.state,r.value,r.hb_age);
    }
    for (unsigned i=0;i<r.count;i++) {
        if (!r.loop) while (!elapsed(r.last_start,100000)) if (!background(false)) return;
        if (!phase_gate() || !transaction((r.loop && !(i&1)) || r.id==STATUS8?status_req:test_req)) return;
        r.valid++;
        if (!r.loop && (!i || r.valid%50==0))
            print("READ,seq=%u,value=%08X,hb_age_us=%u,pdo_age_us=%u",r.attempts,r.value,r.hb_age,r.pdo_age);
    }
    if (!r.loop) {
        unsigned t=now();
        while (!elapsed(t,50000)) if (!background(false)) return;
    }
}
static void dump_if(unsigned n,const unsigned *v) {
    print("IF%u,CRQ=%X,CMSK=%X,MSK=%04X%04X,ARB=%04X%04X,MCTL=%X,DA1=%04X,DA2=%04X,DB1=%04X,DB2=%04X",
          n,v[0],v[1],v[3],v[2],v[5],v[4],v[6],v[7],v[8],v[9],v[10]);
}
static void report(void) {
    if (first.tick || first.err || first.sts) {
        print("FIRST_ERROR,tick=%u,seq=%u,STS=%X,ERR=%X,CTL=%X,TST=%X,TXRQ=%X,NWDA=%X,VAL=%X,INTPND=%X",
            first.tick,r.attempts,first.sts,first.err,first.ctl,first.tst,first.rq,first.nw,first.val,first.pnd);
        dump_if(1,first.if1); dump_if(2,first.if2);
    }
    print("STOP,CTL=%lX,STS_last=%X,ERR_last=%X,ERR_stop=%lX,TXRQ=%lX,NWDA=%lX,txok_last=%u,hb_age_us=%u,pdo_age_us=%u,value_last=%08X",
        C(CTL),r.last_sts,r.last_err,C(ERR),C(TXRQ1),C(NWDA1),r.tx_seen,r.hb_age,r.pdo_age,r.value);
    if (!r.basic && r.attempts && fetch(SEND,false)) {
        print("TX_RAM,MSK=%04lX%04lX,ARB=%04lX%04lX,MCTL=%lX,DA1=%04lX,DA2=%04lX,DB1=%04lX,DB2=%04lX",
            C(IF2MSK2),C(IF2MSK1),C(IF2ARB2),C(IF2ARB1),C(IF2MCTL),
            C(IF2DA1),C(IF2DA2),C(IF2DB1),C(IF2DB2));
    }
    print("RX,hb=%u,sdo=%u,pdo1=%u,pdo3=%u,requests=%u,uploads4=%u,uploads8=%u",
        r.rx[HB],r.rx[SDO],r.rx[PDO1],r.rx[PDO3],r.rx[REQUEST],r.uploads4,r.uploads8);
    if (r.scope) { dump_window(&windows[0]); dump_window(&windows[1]); }
    print("END,profile=%u,node=%u,result=%s,reason=%s,planned=%u,test_valid=%u,attempted=%u,confirmed_pairs=%u,lec=%u,peak_tec=%u,peak_rec=%u,min_reply_us=%u,max_reply_us=%u,min_gap_us=%u,max_gap_us=%u",
        r.id,r.node,r.fault?"STOPPED":"PASS",r.fault?r.fault:"NONE",r.count,r.valid,r.attempts,r.confirmed,
        r.last_sts&7,r.peak_tec,r.peak_rec,r.min_reply==UINT32_MAX?0:r.min_reply,r.max_reply,
        r.min_gap==UINT32_MAX?0:r.min_gap,r.max_gap);
}
static bool disabled(void) {
    return (C(CTL)&CAN_CTL_INIT) && !(G(AFSEL)&TX) && (G(DIR)&TX) && TX_LATCH==TX;
}
static void ready_line(void) { print("%s",disabled()?READY:"ERR,DISABLE_UNVERIFIED"); }
static void campaign(unsigned id,unsigned node,unsigned count) {
    memset(&r,0,sizeof r); memset(&first,0,sizeof first);
    windows[0].n=windows[1].n=0;
    r.id=id; r.node=node; r.count=(id==ACK_ONLY||id==MONITOR||id==FEEDBACK)?0:count;
    r.min_gap=r.min_reply=UINT32_MAX;
    r.dlc=(id==RAW4||id==TRACE4)?4:8;
    r.loop=id<=PLL_LOOP; r.basic=id==BASIC_LOOP; r.sdk=id==SDK_LOOP||id==SDK8;
    r.passive=id==MONITOR; r.scope=id==TRACE8||id==TRACE4;
    unsigned target=(id==PLL_LOOP||id==PLL8||r.scope)?80:16;
    print("START,profile=%u,node=%u,count=%u,dlc=%u,retry=0",id,node,r.count,r.dlc);
    while (UARTBusy(UART0_BASE)) {}
    if (mhz!=target) clock_set(target);
    if (setup()) run_tests();
    if (!(S(PRCAN)&1)) { park(); print("ERR,CAN_NOT_READY"); for (;;) {} }
    C(CTL)|=CAN_CTL_INIT;
    park();
    if (!disabled()) fail("DISABLE_UNVERIFIED");
    report();
    ready_line();
}
int main(void) {
    if (!boot()) for (;;) {}
    ready_line();
    char cmd[24];
    unsigned n=0;
    for (;;) {
        int c=UARTCharGet(UART0_BASE);
        if (c=='!') { n=0; continue; }
        if (c=='\r') continue;
        if (c!='\n') {
            if (c<32 || c>126 || n>=sizeof(cmd)-1) n=sizeof(cmd);
            else cmd[n++]=(char)c;
            continue;
        }
        if (n>=sizeof cmd) { n=0; print("ERR,COMMAND"); continue; }
        cmd[n]=0; n=0;
        unsigned id,node,count;
        char tail;
        if (!strcmp(cmd,"?")) ready_line();
        else if (!strcmp(cmd,"T")) print("TIME,tick=%u,mhz=%u",now(),mhz);
        else if (sscanf(cmd,"V4,%2u,%1u,%3u%c",&id,&node,&count,&tail)==3 &&
                 id<PROFILE_COUNT && node>=1 && node<=6 && count && count<=222 && disabled())
            campaign(id,node,count);
        else print("ERR,COMMAND");
    }
}
