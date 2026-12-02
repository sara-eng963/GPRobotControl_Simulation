/* Real POSIX kernel reproducer for the exact old Supervisor fallback.
 * A ten-tick scheduling delay makes DelayUntil repay overdue releases while
 * the real guidance gate observes the same RTOS timestamp twice. */
#include "FreeRTOS.h"
#include "task.h"
#include "../../HandGuiding/guidance_command_gate.h"
#include "../Robot/host_supervisor_release.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>
static unsigned duplicates,accepted,iterations;
static uint64_t rejected_us,previous_us;
static bool legacy;
static RobotHostReleaseStats release_stats;
static void policy_tests(void)
{
    RobotHostRelease s;
    assert(robot_host_release_begin(&s,2000,1000,100000));
    assert(robot_host_release_prepare(&s,100100,10));
    assert(robot_host_release_remaining(&s,101999,11)==1);
    assert(!robot_host_release_accept(&s,101999,11));
    /* Clock progresses while the RTOS timestamp remains identical/reversed. */
    assert(robot_host_release_remaining(&s,102000,10)==1000);
    assert(robot_host_release_remaining(&s,102000,9)==1000);
    assert(!robot_host_release_accept(&s,102000,10));
    assert(robot_host_release_accept(&s,102000,11));
    assert(s.stats.missed_periods==0);
    assert(robot_host_release_prepare(&s,112000,21));
    assert(s.deadline_us==114000);
    for (unsigned i=0;i<8;i++) assert(!robot_host_release_accept(&s,112000,21));
    assert(!robot_host_release_accept(&s,113999,22));
    assert(robot_host_release_accept(&s,114000,23));
    assert(s.stats.releases==3 && s.stats.missed_periods==5 && s.stats.rephases==1);
    /* Overdue absolute wait race: permit ONE real late opportunity, then
     * anchor to its actual time; do not retain any deadline backlog. */
    assert(robot_host_release_prepare(&s,114100,23));
    assert(robot_host_release_accept(&s,120000,30));
    assert(robot_host_release_prepare(&s,120100,30));
    assert(s.deadline_us==122000);
    assert(!robot_host_release_accept(&s,120100,30));
    assert(robot_host_release_remaining(&s,119999,31)==UINT64_MAX);
    assert(robot_host_release_prepare(&s,120100,UINT64_MAX));
    assert(robot_host_release_accept(&s,122000,0)); /* genuine tick rollover */
    assert(robot_host_release_begin(&s,2000,1000,100000));
    for (unsigned i=1;i<=100;i++) {
        const uint64_t now=100000+(uint64_t)i*20000;
        assert(robot_host_release_prepare(&s,now-19900,i*20-19));
        assert(robot_host_release_accept(&s,now,i*20));
    }
    assert(s.stats.sustained_low_service && s.stats.low_service_streak==2);
    assert(s.stats.missed_periods==900);
    for (unsigned i=1;i<=500;i++) {
        const uint64_t now=2100000+(uint64_t)i*2000;
        assert(robot_host_release_prepare(&s,now-1900,2000+i*2-1));
        assert(robot_host_release_accept(&s,now,2000+i*2));
    }
    assert(!s.stats.sustained_low_service && s.stats.low_service_streak==0);
    assert(s.stats.missed_periods==900);
    puts("PASS policy: duplicate/reversed ticks, early wake, overdue/rephase, no catch-up, wrap, jitter/low-service accounting");
}
static void test_task(void *arg)
{
    (void)arg;
    RobotConfig robot;
    robot_config_init_ur5(&robot);
    AvatarMPositionScale scales[ROBOT_DOF];
    HandGuidingCommandGateState gate={0};
    HandGuidingCommandGateConfig limits={.maximum_candidate_age_us=10000};
    for (unsigned i=0;i<ROBOT_DOF;i++) {
        assert(avatar_m_position_scale_default(&scales[i],50));
        limits.max_step_rad[i]=.008;limits.max_target_feedback_error_rad[i]=.1;
        limits.max_quantization_error_rad[i]=.00001;
    }
    TickType_t last_wake=xTaskGetTickCount();
    RobotHostRelease release;
    assert(robot_host_release_init(&release,pdMS_TO_TICKS(2)));
    for (unsigned i=0;i<1000;i++) {
        if (i==4 || i==101 || i==502) vTaskDelay(10); /* deterministic late control opportunity */
        SupervisorGuidanceDryRunCycle cycle={.robot=&robot,.scales=scales,
            .now_us=(uint64_t)xTaskGetTickCount()*1000,.period_s=.002,
            .teaching_active=true,.manual_guidance_requested=true,.motion_permitted=true,
            .robot_homed=true,.drives_ready=true,.communication_healthy=true,.safety_valid=true,.feedback_healthy=true};
        SupervisorGuidanceCandidate candidate={.valid=true,.produced_us=cycle.now_us};
        for (unsigned j=0;j<ROBOT_DOF;j++)
            cycle.feedback[j]=(JointDriveAxisFeedback){.feedback_valid=true,.operation_enabled=true,.timestamp_us=cycle.now_us};
        const uint64_t before=gate.last_produced_us;
        int32_t targets[ROBOT_DOF];
        ++iterations;
        if (!hand_guiding_command_gate_validate(&gate,&limits,&cycle,&candidate,targets)) {
            if (candidate.produced_us==before) {
                ++duplicates;rejected_us=candidate.produced_us;previous_us=before;
            }
            break;
        }
        ++accepted;
        if (legacy) vTaskDelayUntil(&last_wake,pdMS_TO_TICKS(2));
        else assert(robot_host_release_wait(&release));
    }
    release_stats=release.stats;
    vTaskEndScheduler();
}
int main(int argc,char **argv)
{
    legacy=argc>1 && !strcmp(argv[1],"--legacy");
    if (!legacy) policy_tests();
    assert(xTaskCreate(test_task,"release-test",4096,NULL,4,NULL)==pdPASS);
    vTaskStartScheduler();
    printf("iterations=%u accepted=%u duplicate_rejections=%u candidate_us=%llu previous_us=%llu\n",
        iterations,accepted,duplicates,(unsigned long long)rejected_us,(unsigned long long)previous_us);
    /* This is the contract we need the corrected scheduler to satisfy. */
    if (duplicates || accepted!=1000) return 1;
    assert(release_stats.missed_periods>=12 && release_stats.rephases>=3);
    printf("PASS POSIX release: 1000 actual tick timestamps, missed_periods=%llu rephases=%llu max_gap_us=%llu\n",
        (unsigned long long)release_stats.missed_periods,(unsigned long long)release_stats.rephases,
        (unsigned long long)release_stats.max_gap_us);
    return 0;
}
