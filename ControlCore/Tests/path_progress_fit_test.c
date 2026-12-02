#include "path_progress_fit.h"
#include "control_fk.h"
#include "math3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
#define CAPACITY 128
static real_t nodes[CAPACITY];
static JointVector qnodes[CAPACITY];
static PathProgressCubic coefficients[CAPACITY-1];
static PathProgressWork work[CAPACITY];
static bool refine[CAPACITY-1];
static ADLSInfo ik;

int main(void)
{
    RobotConfig robot;
    robot_config_init_ur5(&robot);
    const JointVector seed={{.52,-.78,1.04,.35,-.52,.78}};
    Mat4 start;
    control_fk(&robot,seed.q,start.m);
    Vec3 a=mat4_translation(start);
    Quat qa=rotm_to_quat(mat4_rotation(start));
    Vec3 b=vec3_add(a,(Vec3){{.025,0,0}});
    PathProgressGeometry g;
    CHECK(path_progress_geometry_line(a,b,qa,qa,&g));
    PathProgressFitWorkspace ws={CAPACITY,nodes,qnodes,coefficients,work,refine,&ik};
    PathProgressFitReport report;
    PathProgressFitStatus status=path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report);
    printf("Line fit status=%d nodes=%zu refinements=%u FK=%.3g m / %.3g rad\n",
           (int)status,report.node_count,report.refinement_passes,
           report.max_position_error,report.max_rotation_error);
    CHECK(status==PATH_PROGRESS_FIT_OK);
    CHECK(report.node_count>=4 && report.node_count<=CAPACITY);
    CHECK(report.max_position_error<=PATH_PROGRESS_POSITION_TOLERANCE);
    CHECK(report.max_rotation_error<=PATH_PROGRESS_ROTATION_TOLERANCE);
    for(size_t j=0;j<ROBOT_DOF;++j) CHECK(qnodes[0].q[j]==seed.q[j]);
    for(size_t i=0;i<=200;++i) {
        real_t s=i/200.0;
        PathProgressSpatial p;
        PathProgressGeometrySample target;
        Mat4 actual;
        CHECK(path_progress_evaluate(nodes,coefficients,report.node_count,s,&p));
        CHECK(path_progress_geometry_evaluate(&g,s,&target));
        control_fk(&robot,p.q.q,actual.m);
        CHECK(vec3_norm(vec3_sub(mat4_translation(actual),target.pose.p))<=1e-5);
        CHECK(rotation_error(target.pose.R,mat4_rotation(actual))<=1e-4);
    }
    puts("Spatial IK, cubic fit and independent dense FK check: PASS");
    ws.capacity=4;
    CHECK(path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_CAPACITY);
    CHECK(report.node_count==0);
    ws.capacity=CAPACITY;
    JointVector bad=seed; bad.q[0]+=0.1;
    CHECK(path_progress_fit(&robot,&g,bad,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_IK_FAILED);
    CHECK(report.node_count==0);
    bad=seed; bad.q[0]=NAN;
    CHECK(path_progress_fit(&robot,&g,bad,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_INVALID);
    puts("Capacity, inherited-start and nonfinite rejection: PASS");

    /* Short translation with substantial tool-axis rotation: the initial
     * three intervals cannot keep a 0.4 rad wrist change below 0.1 rad per
     * node. Exercise real midpoint refinement and capacity failure. */
    Quat qb=rotm_to_quat(mat3_mul(mat4_rotation(start),eul_zyx(.4,0,0)));
    b=vec3_add(a,(Vec3){{.001,0,0}});
    CHECK(path_progress_geometry_line(a,b,qa,qb,&g));
    ws.capacity=4;
    CHECK(path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_CAPACITY);
    CHECK(report.node_count==0);
    ws.capacity=CAPACITY;
    status=path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report);
    printf("Refinement case: status=%d nodes=%zu passes=%u FK=%.3g m / %.3g rad\n",
           (int)status,report.node_count,report.refinement_passes,
           report.max_position_error,report.max_rotation_error);
    CHECK(status==PATH_PROGRESS_FIT_OK);
    CHECK(report.refinement_passes>0 && report.node_count>4);
    CHECK(nodes[0]==0 && nodes[report.node_count-1]==1);
    for(size_t i=1;i<report.node_count;++i) {
        CHECK(nodes[i]>nodes[i-1]);
        for(size_t j=0;j<ROBOT_DOF;++j)
            CHECK(fabs(qnodes[i].q[j]-qnodes[i-1].q[j])<=PATH_PROGRESS_STEP_TOLERANCE);
    }
    puts("Adaptive refinement and capacity exhaustion: PASS");

    /* Change the supplied DH dimensions, not the planner. This is a
     * synthetic alternate geometry, not a claim about robot_ver2. */
    for(size_t j=0;j<ROBOT_DOF;++j) {
        robot.kinematics.a[j]*=1.2;
        robot.kinematics.d[j]*=1.2;
    }
    control_fk(&robot,seed.q,start.m);
    Vec3 scaled_start=mat4_translation(start);
    CHECK(vec3_norm(vec3_sub(scaled_start,a))>.01);
    qa=rotm_to_quat(mat4_rotation(start));
    b=vec3_add(scaled_start,(Vec3){{.025,0,0}});
    CHECK(path_progress_geometry_line(scaled_start,b,qa,qa,&g));
    CHECK(path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_OK);
    CHECK(report.node_count>=4);
    CHECK(report.max_position_error<=PATH_PROGRESS_POSITION_TOLERANCE);
    CHECK(report.max_rotation_error<=PATH_PROGRESS_ROTATION_TOLERANCE);
    robot.identity.dof=5;
    CHECK(path_progress_fit(&robot,&g,seed,true,NULL,&ws,&report)==PATH_PROGRESS_FIT_INVALID);
    puts("Alternate DH configuration and invalid axis count: PASS");
    puts("V03.3 SPATIAL FIT: PASS");
    return EXIT_SUCCESS;
}
