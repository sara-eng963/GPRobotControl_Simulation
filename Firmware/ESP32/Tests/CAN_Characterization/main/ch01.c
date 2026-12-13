#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ch_transport.h"

void app_main(void) {
    puts("CH01: J6/node6 READ-ONLY diagnostic candidate; NO motion authorization.");
    puts("Only 6064:00 and 6041:00 uploads; independent physical torque inhibition and stop required.");
    puts("Isolated J6, correct supply and termination, known operational heartbeat; vendor adapter disconnected.");
    puts("r = confirm safeguards and run 20 reads; any other non-newline key cancels. Reset only after review.");
    if(!ch_init(6)) {ch_summary();return;}
    setvbuf(stdin,NULL,_IONBF,0);
    for(;;) {
        if(!ch_poll_idle()) {ch_summary();return;}
        int c=getchar();
        if(c=='r') break;
        if(c==EOF) clearerr(stdin);
        else if(c!='\r' && c!='\n') {puts("CH_CANCELLED");return;}
        vTaskDelay(1);
    }
    bool ok=true;
    for(unsigned i=0;i<20 && ok;++i) {
        uint32_t value=0;
        ok=ch_read(i%2?0x6041:0x6064,&value,5);
    }
    if(ok) ok=ch_poll_idle();
    ChStats s=ch_stats();
    ch_summary();
    printf("CH01_CHARACTERIZATION=%s\n",ok && s.valid_reads==20?"COMPLETE":"INCOMPLETE");
    printf("CH01_STRICT_COMMUNICATION=%s\n",
           s.ack_errors || s.other_failures?"FAIL":ok && s.valid_reads==20?"PASS (20-read scope only)":"NOT QUALIFIED");
    puts("CH01_MOTION=BLOCKED; no further application transmissions. Review log before any new run.");
}
