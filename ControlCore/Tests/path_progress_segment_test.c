#include "path_progress_fit.h"
#include "single_segment_line.h"
#include "single_segment_circular.h"
#include "control_fk.h"
#include "math3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
#define CAPACITY 1024
static real_t nodes[CAPACITY];
static JointVector qnodes[CAPACITY];
static PathProgressCubic coeff[CAPACITY-1];
static PathProgressWork work[CAPACITY];
static bool refine[CAPACITY-1];
static ADLSInfo ik;
static PathProgressFitWorkspace ws={CAPACITY,nodes,qnodes,coeff,work,refine,&ik};

static bool check_samples(const RobotConfig *robot,const PathProgressGeometry *g,
                          const SCurveProfile *timing,const PathProgressFitReport *report)
{
    PathProgressReference ref={nodes,coeff,report->node_count,timing};
    PathProgressReferenceSample p;
    for (size_t k=0;k<report->sample_count;++k) {
        PathProgressGeometrySample target;
        Mat4 actual;
        if (!path_progress_reference_evaluate_index(&ref,k,&p) ||
            !path_progress_geometry_evaluate(g,p.timing.s,&target)) return false;
        control_fk(robot,p.q.q,actual.m);
        if (vec3_norm(vec3_sub(mat4_translation(actual),target.pose.p))>1e-5 ||
            rotation_error(target.pose.R,mat4_rotation(actual))>1e-4) return false;
        for (size_t j=0;j<ROBOT_DOF;++j) {
            if (p.q.q[j]<robot->limits.qMin[j] || p.q.q[j]>robot->limits.qMax[j] ||
                fabs(p.qdot.q[j])>robot->limits.qdMax[j]) return false;
            if ((k==0 || k+1==report->sample_count) &&
                (p.qdot.q[j]!=0 || p.qddot.q[j]!=0)) return false;
        }
    }
    return p.timing.t==timing->info.T && p.timing.s==1;
}

static bool run_case(const char *name,const RobotConfig *robot,
                     const PathProgressGeometry *g,JointVector seed)
{
    const PathProgressMotionLimits limits={.1,.25,1,.002,20000};
    SCurveProfile timing;
    PathProgressFitReport report;
    PathProgressFitStatus status=path_progress_plan_segment(robot,g,seed,true,NULL,
                                                            &limits,&ws,&timing,&report);
    printf("%s: status=%d nodes=%zu passes=%u samples=%zu FK=%.3g m / %.3g rad\n",
           name,(int)status,report.node_count,report.refinement_passes,report.sample_count,
           report.max_position_error,report.max_rotation_error);
    if (status!=PATH_PROGRESS_FIT_OK || report.sample_count<2 ||
        report.sample_count!=timing.sampleCount || report.max_execution_step>.10 ||
        report.max_position_error>1e-5 || report.max_rotation_error>1e-4 ||
        fabs(timing.info.vPeak*g->length-.1)>1e-10) return false;
    printf("  length=%.9f m T=%.9f s peak joint velocities:",g->length,timing.info.T);
    for (size_t j=0;j<ROBOT_DOF;++j) printf(" %.4f",report.peak_joint_velocity[j]);
    puts(" rad/s");
    return check_samples(robot,g,&timing,&report);
}

int main(void)
{
    RobotConfig robot;
    robot_config_init_ur5(&robot);
    SingleLineRequest line=single_line_matlab_reference_request();
    PathProgressGeometry g;
    CHECK(path_progress_geometry_line(line.startPosition,line.endPosition,
                                      line.startOrientation,line.endOrientation,&g));
    CHECK(run_case("Reference line",&robot,&g,line.qSeed));

    SingleCircularRequest arc=single_arc_matlab_reference_request();
    CHECK(path_progress_geometry_arc(arc.point1,arc.point2,arc.point3,
                                      arc.startOrientation,arc.endOrientation,&g));
    CHECK(run_case("Reference arc",&robot,&g,arc.qSeed));

    SingleCircularRequest circle=single_full_circle_matlab_reference_request();
    CHECK(path_progress_geometry_full_circle(circle.point1,circle.point2,circle.point3,
                     circle.direction,circle.startOrientation,circle.endOrientation,&g));
    CHECK(run_case("Reference full circle",&robot,&g,circle.qSeed));
    puts("Line, arc and circle: all execution samples validated: PASS");

    /* Force rejection without changing the nominal geometry or hiding rates. */
    CHECK(path_progress_geometry_line(line.startPosition,line.endPosition,
                                      line.startOrientation,line.endOrientation,&g));
    PathProgressMotionLimits limits={.1,.25,1,.002,20000};
    SCurveProfile timing;
    PathProgressFitReport report;
    robot.limits.qdMax[0]=1e-6;
    CHECK(path_progress_plan_segment(&robot,&g,line.qSeed,true,NULL,&limits,
                      &ws,&timing,&report)==PATH_PROGRESS_FIT_RATE_LIMIT);
    CHECK(report.node_count==0 && report.sample_count==0 && timing.sampleCount==0);
    robot_config_init_ur5(&robot);
    robot.limits.qddMaxDefined=true;
    for (size_t j=0;j<ROBOT_DOF;++j) robot.limits.qddMax[j]=1e-6;
    CHECK(path_progress_plan_segment(&robot,&g,line.qSeed,true,NULL,&limits,
                      &ws,&timing,&report)==PATH_PROGRESS_FIT_RATE_LIMIT);
    CHECK(timing.sampleCount==0);
    robot_config_init_ur5(&robot);
    limits.max_samples=10;
    CHECK(path_progress_plan_segment(&robot,&g,line.qSeed,true,NULL,&limits,
                      &ws,&timing,&report)==PATH_PROGRESS_FIT_TIMING_FAILED);
    CHECK(timing.sampleCount==0);
    limits.max_samples=20000; limits.tcp_speed=NAN;
    CHECK(path_progress_plan_segment(&robot,&g,line.qSeed,true,NULL,&limits,
                      &ws,&timing,&report)==PATH_PROGRESS_FIT_TIMING_FAILED);
    puts("Velocity, acceleration, timing budget and nonfinite rejection: PASS");
    puts("V03.4 COMPLETE SEGMENT VALIDATION: PASS");
    return EXIT_SUCCESS;
}
