#include "path_progress_program.h"
#include "control_fk.h"
#include "math3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
#define CAP 128
#define N 3
static real_t nodes[N][CAP];
static PathProgressCubic coeff[N][CAP-1];
static JointVector qnodes[CAP];
static PathProgressWork work[CAP];
static bool refine[CAP-1];
static ADLSInfo ik;
static PathProgressProgramSegment segments[N];

static bool rest(const PathProgressReferenceSample *p)
{
    for (size_t j=0;j<ROBOT_DOF;++j)
        if (p->qdot.q[j]!=0 || p->qddot.q[j]!=0) return false;
    return true;
}

int main(void)
{
    RobotConfig robot;
    robot_config_init_ur5(&robot);
    JointVector seed={{.52,-.78,1.04,.35,-.52,.78}};
    Mat4 fk;
    control_fk(&robot,seed.q,fk.m);
    Vec3 a=mat4_translation(fk);
    Quat q=rotm_to_quat(mat4_rotation(fk));
    Vec3 b=vec3_add(a,(Vec3){{.025,0,0}});
    Vec3 via=vec3_add(b,(Vec3){{.02/sqrt(2.0),.02*(1-1/sqrt(2.0)),0}});
    Vec3 c=vec3_add(b,(Vec3){{.02,.02,0}});
    Vec3 d=vec3_add(c,(Vec3){{.015,0,0}});
    PathProgressSegmentRequest requests[N]={0};
    CHECK(path_progress_geometry_line(a,b,q,q,&requests[0].geometry));
    CHECK(path_progress_geometry_arc(b,via,c,q,q,&requests[1].geometry));
    CHECK(path_progress_geometry_line(c,d,q,q,&requests[2].geometry));
    for (size_t i=0;i<N;++i)
        requests[i].workspace=(PathProgressFitWorkspace){CAP,nodes[i],qnodes,coeff[i],work,refine,&ik};
    PathProgressMotionLimits limits={.03,.12,.6,.002,10000};
    PathProgressProgram program;
    size_t failed;
    PathProgressFitStatus status=path_progress_plan_program(&robot,requests,N,seed,true,NULL,
                                             &limits,segments,N,&program,&failed);
    printf("Program status=%d failed=%zu segments=%zu samples=%zu T=%.9f s\n",
           (int)status,failed,program.segment_count,program.sample_count,program.duration);
    CHECK(status==PATH_PROGRESS_FIT_OK && failed==SIZE_MAX);
    CHECK(program.segment_count==N);
    size_t sum=0;
    for(size_t i=0;i<N;++i) {
        sum+=segments[i].report.sample_count;
        printf("  Segment %zu: nodes=%zu samples=%zu end=%.9f s\n",i+1,
               segments[i].report.node_count,segments[i].report.sample_count,segments[i].end_time);
    }
    CHECK(program.sample_count==sum-(N-1));
    /* Last line has a mathematical duration of 0.95 s, exactly 475
     * periods. Roundoff must not create a 477th sample. */
    CHECK(fabs(segments[2].timing.info.T-.95)<1e-12);
    CHECK(segments[2].report.sample_count==476);
    CHECK(segments[2].timing.sampleCount==476);
    real_t penultimate;
    CHECK(s_curve_profile_sample_time(&segments[2].timing,474,&penultimate));
    CHECK(fabs(penultimate-.948)<1e-12);
    puts("Near-grid endpoint deduplication: PASS");
    PathProgressProgramSample p,other;
    CHECK(path_progress_program_evaluate(&program,0,&p) && rest(&p.reference));
    CHECK(p.segment_index==0);
    for(size_t j=0;j<ROBOT_DOF;++j) CHECK(p.reference.q.q[j]==seed.q[j]);

    for(size_t i=0;i<N;++i) {
        CHECK(path_progress_program_evaluate(&program,segments[i].end_time,&p));
        CHECK(p.segment_index==i && rest(&p.reference));
        CHECK(p.reference.timing.s==1.0);
        CHECK(path_progress_program_evaluate_index(&program,segments[i].last_index,&other));
        CHECK(other.segment_index==i && other.time==p.time);
        for(size_t j=0;j<ROBOT_DOF;++j)
            CHECK(fabs(other.reference.q.q[j]-p.reference.q.q[j])<1e-12);
        if (i+1<N) {
            CHECK(segments[i+1].start_time==p.time);
            CHECK(segments[i+1].first_index==segments[i].last_index);
            for(size_t j=0;j<ROBOT_DOF;++j)
                CHECK(segments[i+1].coefficients[0].a.q[j]==p.reference.q.q[j]);
            CHECK(path_progress_program_evaluate(&program,nextafter(p.time,INFINITY),&other));
            CHECK(other.segment_index==i+1);
            for(size_t j=0;j<ROBOT_DOF;++j)
                CHECK(fabs(other.reference.q.q[j]-p.reference.q.q[j])<1e-12);
        }
    }
    puts("Waypoint ownership, inherited joint branch and endpoint rest: PASS");
    real_t prev=-1;
    for(size_t i=0;i<program.sample_count;++i) {
        CHECK(path_progress_program_evaluate_index(&program,i,&p));
        if (!(p.time>prev))
            fprintf(stderr,"Non-increasing time at index %zu segment %zu: %.17g <= %.17g\n",
                    i,p.segment_index,p.time,prev);
        CHECK(p.time>prev);
        prev=p.time;
        CHECK(path_progress_program_evaluate(&program,p.time,&other));
        CHECK(other.segment_index==p.segment_index);
        for(size_t j=0;j<ROBOT_DOF;++j) {
            CHECK(fabs(other.reference.q.q[j]-p.reference.q.q[j])<1e-10);
            CHECK(fabs(other.reference.qdot.q[j]-p.reference.qdot.q[j])<1e-9);
        }
    }
    CHECK(prev==program.duration);
    CHECK(!path_progress_program_evaluate_index(&program,program.sample_count,&p));
    CHECK(!path_progress_program_evaluate(&program,NAN,&p));
    CHECK(!path_progress_program_evaluate(&program,-.01,&p));
    CHECK(!path_progress_program_evaluate(&program,program.duration+.01,&p));
    puts("Continuous and indexed multi-segment references: PASS");

    size_t first_count=segments[0].report.sample_count;
    limits.max_samples=first_count;
    CHECK(path_progress_plan_program(&robot,requests,N,seed,true,NULL,&limits,
              segments,N,&program,&failed)==PATH_PROGRESS_FIT_TIMING_FAILED);
    CHECK(failed==1 && program.segment_count==0 && !program.segments);
    limits.max_samples=10000;
    PathProgressSegmentRequest saved=requests[1];
    CHECK(path_progress_geometry_line(a,d,q,q,&requests[1].geometry));
    CHECK(path_progress_plan_program(&robot,requests,N,seed,true,NULL,&limits,
              segments,N,&program,&failed)==PATH_PROGRESS_FIT_INVALID);
    CHECK(failed==1 && program.segment_count==0);
    requests[1]=saved;
    requests[1].workspace.nodes=requests[0].workspace.nodes;
    CHECK(path_progress_plan_program(&robot,requests,N,seed,true,NULL,&limits,
              segments,N,&program,&failed)==PATH_PROGRESS_FIT_INVALID);
    CHECK(failed==1 && program.segment_count==0);
    puts("Program budget, disconnected waypoint and persistent-buffer rejection: PASS");
    puts("V03.5 MULTI-SEGMENT PROGRAM: PASS");
    return EXIT_SUCCESS;
}
