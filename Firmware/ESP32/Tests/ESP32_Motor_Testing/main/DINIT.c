/* DINIT: upload-only J1/J3 comparison, AVATAR CANopen v1.6 pp.12-15
 * and limit example p.8. Live readbacks, not a dump of hidden flash.
 * Sole connected actuator, independent physical torque isolation.
 * No NMT, heartbeat, SYNC, PDO, SDO downloads, save, or enable. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "esp_timer.h"
#include "test_console.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#define NODE ((uint8_t)TEST_NODE)
typedef struct { uint16_t idx; uint8_t sub; const char *group,*name; } Item;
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
