/* DINIT: upload-only J1/J3 comparison, AVATAR CANopen v1.6 pp.12-15
 * and limit example p.8. Live readbacks, not a dump of hidden flash.
 * Sole connected actuator, independent physical torque isolation.
 * No NMT, heartbeat, SYNC, PDO, SDO downloads, save, or enable. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "esp_timer.h"
#include "test_console.h"
#ifdef DMODBUS_IMAGE
#include "drive_init.h"
#endif
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#define NODE ((uint8_t)TEST_NODE)
typedef struct { uint16_t idx; uint8_t sub; const char *group,*name; } Item;
#ifndef DMODBUS_IMAGE
static const Item items[]={
 {0x2615,0,"identity","node"},{0x1000,0,"identity","device_type"},
 {0x1018,0,"identity","identity_count"},{0x1018,1,"identity","vendor"},
 {0x1018,2,"identity","product"},{0x1018,3,"identity","version"},
 {0x1018,4,"identity","serial"},
 {0x60F9,1,"tuning","velocity_Kp"},{0x60F9,2,"tuning","velocity_integral_ms"},
 {0x60FB,1,"tuning","position_Kp"},{0x60FB,2,"tuning","velocity_feedforward"},
 {0x2604,0,"internal","weak_magnetic_angle"},
 {0x2618,0,"config","stationary_max_output"},{0x2619,0,"config","poweron_mode_selection"},
 {0x2609,0,"config","DIR_polarity"},{0x260A,0,"config","gear_numerator"},
 {0x260B,0,"config","gear_denominator"},{0x2600,0,"config","modbus_enable"},
 {0x261F,0,"config","position_limit_min"},
 /* 2620:00 timed out on J3; omit on both nodes for comparable core audit. */
 {0x6098,0,"config","homing_method"},
 {0x1005,0,"communication","SYNC_ID"},{0x1016,0,"communication","consumer_count"},
 {0x1016,1,"communication","consumer"},{0x1017,0,"communication","producer"},
 {0x6081,0,"runtime_or_saved","profile_speed"},{0x6083,0,"runtime_or_saved","profile_accel"},
 {0x261D,0,"runtime_or_saved","current_limit"},{0x2601,0,"runtime","drive_output_enable"},
 {0x2614,0,"runtime","save_flag"},{0x6040,0,"runtime","controlword"},
 {0x6041,0,"runtime","statusword"},{0x6060,0,"runtime","mode"},
 {0x261C,0,"runtime","SYNC_control"},{0x607A,0,"runtime","target_position"},
 {0x60FF,0,"runtime","target_velocity"},{0x260E,0,"runtime","alarm"},
 {0x2613,0,"runtime","PWM"},{0x6078,0,"runtime","current"},
 {0x6079,0,"runtime","voltage"},{0x2612,0,"runtime","temperature"},
 {0x6063,0,"runtime","position_6063"},{0x6064,0,"runtime","position_6064"},
 {0x606C,0,"runtime","actual_velocity"}
};
#endif
static const char *why="NONE";
static int64_t deadline,last_hb;
static unsigned hb,tx,reads,aborts;
static uint8_t nmt;
static int64_t now(void){return esp_timer_get_time();}
static bool fail(const char *s){if(!strcmp(why,"NONE"))why=s;return false;}
static bool clean(void){
 D2dBusInfo b={0};
 return (now()<deadline&&d2d_transport_ok()&&d2d_no_error_events()&&d2d_info(&b)&&
 b.state==0&&!b.tec&&!b.rec&&!b.errors&&!b.drops)||fail("TRANSPORT");
}
static bool observe(const D2dRx *r){
 const CanFrame *f=&r->frame;
 if(f->id==0x700U+NODE){
  if(f->dlc!=1U||(f->data[0]!=4U&&f->data[0]!=5U&&f->data[0]!=0x7FU))return fail("HEARTBEAT_STATE");
  if(hb&&nmt!=f->data[0])return fail("HEARTBEAT_CHANGED");
  nmt=f->data[0];last_hb=r->us;++hb;return true;
 }
 if(f->id==0x180U+NODE||f->id==0x280U+NODE||f->id==0x380U+NODE||f->id==0x480U+NODE)return true;
 printf("DINIT_UNEXPECTED_RX,id=%03" PRIX32 ",dlc=%u\n",(uint32_t)f->id,(unsigned)f->dlc);
 return fail("UNEXPECTED_RX");
}
static bool drain(void){
 D2dRx r;
 for(unsigned k=0;k<128U;++k){if(!d2d_pop(&r))return clean();if(!observe(&r))return false;}
 return fail("RX_BACKLOG");
}
static bool fresh(void){return (hb&&now()-last_hb<=1500000LL)||fail("HEARTBEAT_STALE");}
/* Optional unsupported object/subindex abort is data, never a retry.
 * All other errors terminate. The sole TX call uses an upload builder. */
static bool upload(Item item,uint32_t *out,unsigned *width,bool *present){
 CanFrame f={0};int64_t sent=0;
 *present=false;*width=0;*out=0;
 if(!drain()||!fresh())return false;
 if(!canopen_sdo_build_read(NODE,item.idx,item.sub,&f)||
    f.id!=0x600U+NODE||f.dlc!=8U||f.data[0]!=0x40U)return fail("UPLOAD_BUILD");
 const int64_t end=now()+50000LL;
 ++tx;
 if(!d2d_send(&f,end,&sent))return fail("SDO_TX");
 while(now()<end){
  D2dRx r;
  if(!clean())return false;
  if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
  if(r.frame.id!=0x580U+NODE){if(!observe(&r))return false;continue;}
  const CanFrame *q=&r.frame;
  if(r.us<=sent||q->dlc!=8U||q->data[1]!=(uint8_t)item.idx||
     q->data[2]!=(uint8_t)(item.idx>>8)||q->data[3]!=item.sub)return fail("SDO_CORRELATION");
  uint32_t x=(uint32_t)q->data[4]|((uint32_t)q->data[5]<<8)|((uint32_t)q->data[6]<<16)|((uint32_t)q->data[7]<<24);
  if(q->data[0]==0x80U){
   ++aborts;
   printf("DINIT_ABORT,joint=%u,index=%04X,sub=%u,name=%s,code=%08" PRIX32 "\n",(unsigned)TEST_JOINT,(unsigned)item.idx,(unsigned)item.sub,item.name,x);
   if(x!=0x06020000U&&x!=0x06090011U)return fail("SDO_ABORT");
   return drain()&&fresh();
  }
  switch(q->data[0]){
   case 0x4FU:*width=1U;x&=0xffU;break;
   case 0x4BU:*width=2U;x&=0xffffU;break;
   case 0x47U:*width=3U;x&=0xffffffU;break;
   case 0x43U:*width=4U;break;
   default:return fail("SDO_RESPONSE_TYPE");
  }
  *out=x;*present=true;++reads;
  if(strcmp(item.group,"sample"))printf("DINIT_OD,joint=%u,index=%04X,sub=%u,bytes=%u,group=%s,name=%s,hex=%08" PRIX32 ",unsigned=%" PRIu32 "\n",
   (unsigned)TEST_JOINT,(unsigned)item.idx,(unsigned)item.sub,*width,item.group,item.name,x,x);
  return drain()&&fresh();
 }
 printf("DINIT_TIMEOUT,index=%04X,sub=%u\n",(unsigned)item.idx,(unsigned)item.sub);
 return fail("SDO_TIMEOUT");
}
#ifndef DMODBUS_IMAGE
static bool record(uint16_t idx,uint8_t sub,const char *group,const char *name){
 uint32_t v;unsigned w;bool present;
 return upload((Item){idx,sub,group,name},&v,&w,&present);
}
static bool pdo(void){
 for(unsigned k=0;k<4U;++k){
  uint16_t rp=(uint16_t)(0x1400U+k),tp=(uint16_t)(0x1800U+k);
  if(!record(rp,1,"PDO","RPDO_COB_ID")||!record(rp,2,"PDO","RPDO_type")||
     !record(tp,1,"PDO","TPDO_COB_ID")||!record(tp,2,"PDO","TPDO_type")||
     !record(tp,3,"PDO","TPDO_inhibit"))return false;
  for(unsigned side=0;side<2U;++side){
   uint16_t idx=(uint16_t)((side?0x1A00U:0x1600U)+k);
   uint32_t count;unsigned w;bool present;
   if(!upload((Item){idx,0,"PDO","map_count"},&count,&w,&present))return false;
   if(!present)continue;
   if(w!=1U||count>8U)return fail("MAP_COUNT");
   for(uint32_t j=1;j<=count;++j)if(!record(idx,(uint8_t)j,"PDO","map_entry"))return false;
  }
 }
 return true;
}
static bool samples(void){
 for(unsigned k=0;k<20U;++k){
  uint32_t p,v;unsigned pw,vw;bool pp,vp;
  if(!upload((Item){0x6064,0,"sample","position"},&p,&pw,&pp)||
     !upload((Item){0x606C,0,"sample","velocity"},&v,&vw,&vp))return false;
  if(!pp||!vp||pw!=4U||vw!=2U)return fail("SAMPLE_WIDTH");
  int32_t pos;memcpy(&pos,&p,sizeof pos);
  int32_t vel=(v&0x8000U)?(int32_t)v-65536:(int32_t)v;
  printf("DINIT_SAMPLE,joint=%u,k=%u,t_us=%" PRId64 ",position=%" PRId32 ",velocity_raw=%" PRId32 "\n",(unsigned)TEST_JOINT,k,now(),pos,vel);
  vTaskDelay(pdMS_TO_TICKS(20)+1U);
 }
 return true;
}
#endif
static int choice(void){
 unsigned n=0;int first=0;
 for(;;){
  int c=getchar();
  if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
  if(c=='\r'||c=='\n'){if(n)return n==1U?first:0;continue;}
  if(!n)first=c;
  if(n<2U)++n;
 }
}
#ifdef DMODBUS_IMAGE
/* Configuration-only A/B preparation. No heartbeat, NMT, PDO, SYNC,
 * save, reset, enable, target or generic download. */
static unsigned disable_attempts,modbus_attempts;
static bool exact_read(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *v){
 unsigned w;bool present;
 return (upload((Item){idx,sub,"sample","config_check"},v,&w,&present)&&present&&w==width)||fail("REQUIRED_READ");
}
static bool write_once(uint16_t idx,uint16_t value){
 CanFrame f={0};int64_t sent=0;
 if(TEST_JOINT!=3U||NODE!=3U||nmt!=5U||value!=0U||
    (idx!=0x6040U&&idx!=0x2600U)||!drain()||!fresh())return fail("WRITE_GUARD");
 if(idx==0x6040U){if(disable_attempts||modbus_attempts)return fail("WRITE_REPEAT");}
 else if(modbus_attempts)return fail("WRITE_REPEAT");
 if(!canopen_sdo_build_write_u16(NODE,idx,0,value,&f)||
    f.id!=0x603U||f.dlc!=8U||f.data[0]!=0x2BU||
    f.data[1]!=(uint8_t)idx||f.data[2]!=(uint8_t)(idx>>8)||f.data[3]!=0U||
    f.data[4]!=0U||f.data[5]!=0U||f.data[6]!=0U||f.data[7]!=0U)return fail("WRITE_BUILD");
 if(idx==0x6040U)++disable_attempts;else ++modbus_attempts;
 const int64_t end=now()+50000LL;
 ++tx;
 if(!d2d_send(&f,end,&sent))return fail("WRITE_TX");
 while(now()<end){
  D2dRx rx;
  if(!clean())return false;
  if(!d2d_pop(&rx)){(void)d2d_wait(end);continue;}
  if(rx.frame.id!=0x583U){if(!observe(&rx))return false;continue;}
  const CanFrame *q=&rx.frame;
  if(rx.us<=sent||q->dlc!=8U||q->data[0]!=0x60U||
     q->data[1]!=(uint8_t)idx||q->data[2]!=(uint8_t)(idx>>8)||q->data[3]!=0U)
    return fail("WRITE_REPLY");
  printf("DMODBUS_WRITE_ACK,index=%04X,value=0\n",(unsigned)idx);
  return drain()&&fresh();
 }
 return fail("WRITE_TIMEOUT");
}
static bool cold_profile(const DriveInitSnapshot *s,const DriveInitProfile *p){
 return (nmt==5U&&drive_init_classify(nmt,s,p,NODE)!=DRIVE_INIT_BLOCKED&&
 s->mode==1U&&s->sync==0U&&s->cache==0U&&s->velocity_target==0U&&
 p->producer==1000U&&p->consumer==0x007F03E8U&&p->current_limit==7003U)
 ||fail("COLD_PROFILE");
}
static bool baseline(DriveInitSnapshot *s,DriveInitProfile *p){
 return drive_init_read_entry(exact_read,s,p)&&cold_profile(s,p);
}
static bool stable_disabled(int32_t anchor){
 for(unsigned k=0;k<3U;++k){
  DriveInitSnapshot s={0};DriveInitProfile p={0};
  if(!baseline(&s,&p)||!drive_init_disabled(nmt,&s))return fail("DISABLED_BASELINE");
  int32_t pos;memcpy(&pos,&s.position,sizeof pos);
  int64_t delta=(int64_t)pos-anchor;
  if(delta< -32LL||delta>32LL)return fail("STATIONARY_POSITION");
  vTaskDelay(pdMS_TO_TICKS(20)+1U);
 }
 return true;
}
/* Stable OD fields compared before/after the Modbus write. Dynamic
 * feedback and CW/PWM are separately checked; 2620 is known unresponsive. */
typedef struct {uint16_t idx;uint8_t sub,width;} Field;
static const Field fields[]={
 {0x2615,0,2},{0x1000,0,4},{0x1018,1,4},{0x1018,2,4},{0x1018,3,4},{0x1018,4,4},
 {0x60F9,1,2},{0x60F9,2,2},{0x60FB,1,2},{0x60FB,2,2},
 {0x2604,0,2},{0x2618,0,2},{0x2619,0,2},{0x2609,0,2},{0x260A,0,2},{0x260B,0,2},
 {0x261F,0,4},{0x6098,0,1},{0x1005,0,4},{0x1016,0,1},{0x1016,1,4},{0x1017,0,2},
 {0x6081,0,4},{0x6083,0,4},{0x261D,0,2},{0x2614,0,2},{0x6060,0,1},
 {0x261C,0,2},{0x607A,0,4},{0x60FF,0,4}
};
typedef struct {uint32_t values[sizeof(fields)/sizeof(fields[0])];uint32_t pdo[100];unsigned count;} Config;
static bool snap(Config *c){
 for(unsigned k=0;k<sizeof(fields)/sizeof(fields[0]);++k)
  if(!exact_read(fields[k].idx,fields[k].sub,fields[k].width,&c->values[k]))return false;
 c->count=0;
 for(unsigned k=0;k<4U;++k){
  const uint16_t rp=(uint16_t)(0x1400U+k),tp=(uint16_t)(0x1800U+k);
  if(!exact_read(rp,1,4,&c->pdo[c->count++])||!exact_read(rp,2,1,&c->pdo[c->count++])||
     !exact_read(tp,1,4,&c->pdo[c->count++])||!exact_read(tp,2,1,&c->pdo[c->count++])||
     !exact_read(tp,3,2,&c->pdo[c->count++]))return false;
  for(unsigned side=0;side<2U;++side){
   uint16_t idx=(uint16_t)((side?0x1A00U:0x1600U)+k);
   uint32_t count;
   if(!exact_read(idx,0,1,&count)||count>8U)return fail("MAP_COUNT");
   c->pdo[c->count++]=count;
   for(unsigned j=1;j<=count;++j)if(!exact_read(idx,(uint8_t)j,4,&c->pdo[c->count++]))return false;
  }
 }
 return true;
}
static bool compare(const Config *a,const Config *b){
 for(unsigned k=0;k<sizeof(fields)/sizeof(fields[0]);++k){
  if(a->values[k]!=b->values[k]){
   printf("DMODBUS_CONFIG_CHANGED,index=%04X,sub=%u,before=%08" PRIX32 ",after=%08" PRIX32 "\n",(unsigned)fields[k].idx,(unsigned)fields[k].sub,a->values[k],b->values[k]);
   return fail("CONFIG_CHANGED");
  }
 }
 if(a->count!=b->count||memcmp(a->pdo,b->pdo,a->count*sizeof(uint32_t)))return fail("PDO_CHANGED");
 printf("DMODBUS_CONFIG_UNCHANGED,fields=%u,pdo_fields=%u\n",(unsigned)(sizeof(fields)/sizeof(fields[0])),a->count);
 return true;
}
static bool modbus_run(bool change){
 DriveInitSnapshot s={0};DriveInitProfile p={0};uint32_t flag;
 if(!drive_init_read_entry(exact_read,&s,&p))return false;
 printf("DMODBUS_BOOT,nmt=%02X,node=%" PRIu32 ",mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",pwm=%04" PRIX32 ",alarm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%08" PRIX32 ",velocity_target=%" PRIu32 ",velocity_raw=%04" PRIX32 ",producer=%" PRIu32 ",consumer=%08" PRIX32 ",limit=%" PRIu32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",(unsigned)nmt,p.node,s.mode,s.cw,s.sw,s.pwm,s.alarm,s.sync,s.cache,s.velocity_target,s.velocity,p.producer,p.consumer,p.current_limit,s.current,p.voltage);
 if(!exact_read(0x2600,0,2,&flag))return false;
 printf("DMODBUS_FLAG,2600=%" PRIu32 "\n",flag);
 if(!change)return true;
 if(!cold_profile(&s,&p)||flag>1U)return fail("MODBUS_BASELINE");
 if(flag==0U)return true;
 int32_t anchor;memcpy(&anchor,&s.position,sizeof anchor);
 /* CW0 is a temporary preparation only, not a saved parameter change. */
 if(s.cw==2U&&!write_once(0x6040,0U))return false;
 Config before={0},after={0};
 if(!stable_disabled(anchor)||!snap(&before)||!stable_disabled(anchor)||
    !exact_read(0x2600,0,2,&flag)||flag!=1U)return fail("PREWRITE");
 if(!write_once(0x2600,0U))return false;
 if(!exact_read(0x2600,0,2,&flag)||flag!=0U)return fail("MODBUS_READBACK");
 printf("DMODBUS_READBACK,2600=0\n");
 if(!stable_disabled(anchor)||!snap(&after)||!compare(&before,&after)||
    !stable_disabled(anchor)||!exact_read(0x2600,0,2,&flag)||flag!=0U)return fail("POSTWRITE");
 puts("DMODBUS_VOLATILE_CHANGE_VERIFIED,no_save=1");
 return true;
}
void app_main(void){
 setvbuf(stdin,NULL,_IONBF,0);
 puts("DMODBUS_READY,J3/node3 only; a=read-only cold check, r=one isolated configuration change if flag1, 0=cancel. Qualified cold entry and independently established pending-target clearance; continuous independent physical torque isolation with logic powered; sole actuator/controller, rated supply. No motion, save, reset or enable.");
 if(TEST_JOINT!=3U||NODE!=3U){puts("DMODBUS_END,BLOCKED");return;}
 const int cmd=choice();
 if(cmd!='a'&&cmd!='r'){puts("DMODBUS_END,CANCELLED");return;}
 if(!d2d_bus_init()){puts("DMODBUS_END,BUS_INIT_FAIL");return;}
 deadline=now()+20000000LL;
 const int64_t end=now()+3500000LL;
 bool ok=true;
 while(!hb&&now()<end&&ok){ok=drain();if(ok&&!hb&&now()<end)(void)d2d_wait(end);}
 ok=ok&&fresh()&&modbus_run(cmd=='r');
 D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
 ok=ok&&info&&quiet&&b.state==0&&!b.tec&&!b.rec&&!b.errors&&!b.drops&&d2d_no_error_events();
 d2d_print_errors();d2d_print_arbitration();
 printf("DMODBUS_END,%s,tx=%u,reads=%u,disable_attempts=%u,modbus_attempts=%u,save_attempts=0,errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
 ok?(modbus_attempts?"COMPLETE_VOLATILE_CHANGE":"COMPLETE_NO_CHANGE"):"INCOMPLETE",tx,reads,disable_attempts,modbus_attempts,b.errors,b.drops,(unsigned)quiet,why);
 puts("Maintain independent isolation. No motion authorization or restart clearance. On ambiguity do not repeat a download.");
}
#else
void app_main(void){
 setvbuf(stdin,NULL,_IONBF,0);
 printf("DINIT_READY,joint=%u,node=%u; a = SDO upload-only audit; 0 cancels. Sole selected actuator, continuous independent physical torque isolation, no writes or motion.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
 if(!((TEST_JOINT==1U&&NODE==1U)||(TEST_JOINT==3U&&NODE==3U))||choice()!='a'){puts("DINIT_END,CANCELLED");return;}
 if(!d2d_bus_init()){puts("DINIT_END,BUS_INIT_FAIL");return;}
 deadline=now()+20000000LL;
 const int64_t end=now()+3500000LL;
 bool ok=true;
 while(!hb&&now()<end&&ok){ok=drain();if(ok&&!hb&&now()<end)(void)d2d_wait(end);}
 ok=ok&&fresh();
 if(ok)printf("DINIT_NMT,joint=%u,state=%02X\n",(unsigned)TEST_JOINT,(unsigned)nmt);
 if(ok)puts("DINIT_SKIPPED,index=2620,sub=0,name=position_limit_max,reason=J3_PRIOR_TIMEOUT");
 for(unsigned k=0;ok&&k<sizeof(items)/sizeof(items[0]);++k){
  uint32_t val;unsigned w;bool present;
  ok=upload(items[k],&val,&w,&present);
  if(ok&&k==0U&&(!present||w!=2U||val!=NODE))ok=fail("NODE_IDENTITY");
 }
 if(ok)ok=pdo()&&samples();
 D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
 ok=ok&&info&&quiet&&b.state==0&&!b.tec&&!b.rec&&!b.errors&&!b.drops&&d2d_no_error_events();
 d2d_print_errors();d2d_print_arbitration();
 printf("DINIT_END,%s,joint=%u,node=%u,nmt=%02X,tx=%u,reads=%u,unsupported=%u,downloads=0,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
 ok?(aborts?"COMPLETE_WITH_UNSUPPORTED":"COMPLETE_READ_ONLY"):"INCOMPLETE",(unsigned)TEST_JOINT,(unsigned)NODE,(unsigned)nmt,tx,reads,aborts,b.tec,b.rec,b.errors,b.drops,(unsigned)quiet,why);
 puts("Maintain isolation. Live readbacks do not establish persistent storage, safe stop or restart clearance.");
}

#endif
