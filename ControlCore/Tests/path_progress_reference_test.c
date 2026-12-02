#include "path_progress_reference.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); return EXIT_FAILURE; } } while (0)

static bool near(real_t a, real_t b, real_t tolerance)
{
    return isfinite(a) && fabs(a-b) <= tolerance;
}

int main(void)
{
    const real_t nodes[] = {0.0, 0.17, 0.63, 1.0};
    JointVector q[4] = {0};
    PathProgressCubic cubic[3];
    PathProgressWork work[4];
    for (size_t i=0; i<4; ++i)
        for (size_t j=0; j<ROBOT_DOF; ++j) {
            real_t s=nodes[i];
            q[i].q[j]=0.1*j+(j+1)*(s+s*s+s*s*s);
        }
    CHECK(path_progress_build(nodes,q,4,cubic,3,work,4));

    /* v=1, a=2, j=4: four half-second jerk phases, no plateaus.
     * Independent analytic timing fixture with deliberately off-grid T. */
    SCurveProfile profile;
    CHECK(s_curve_profile_init(1.0,2.0,4.0,0.003,&profile));
    CHECK(near(profile.info.T,2.0,1e-12));
    PathProgressReference ref={nodes,cubic,4,&profile};
    const real_t fixtures[][5]={
        {0.0,0.0,0.0,0.0,4.0},
        {0.25,1.0/96.0,0.125,1.0,4.0},
        {0.5,1.0/12.0,0.5,2.0,4.0},
        {1.0,0.5,1.0,0.0,-4.0},
        {1.5,11.0/12.0,0.5,-2.0,-4.0},
        {1.75,95.0/96.0,0.125,-1.0,4.0},
        {2.0,1.0,0.0,0.0,4.0}
    };
    PathProgressReferenceSample sample;
    for (size_t i=0; i<sizeof fixtures/sizeof fixtures[0]; ++i) {
        const real_t s=fixtures[i][1], v=fixtures[i][2], a=fixtures[i][3], jerk=fixtures[i][4];
        CHECK(path_progress_reference_evaluate(&ref,fixtures[i][0],&sample));
        CHECK(near(sample.timing.s,s,1e-12));
        CHECK(near(sample.timing.sDot,v,1e-12));
        CHECK(near(sample.timing.sDDot,a,1e-12));
        CHECK(near(sample.timing.sDDDot,jerk,1e-12));
        for (size_t j=0; j<ROBOT_DOF; ++j) {
            const real_t k=j+1, qs=k*(1+2*s+3*s*s), qss=k*(2+6*s);
            CHECK(near(sample.q.q[j],0.1*j+k*(s+s*s+s*s*s),1e-10));
            CHECK(near(sample.qdot.q[j],qs*v,1e-10));
            CHECK(near(sample.qddot.q[j],qss*v*v+qs*a,1e-10));
            CHECK(near(sample.qjerk.q[j],6*k*v*v*v+3*qss*v*a+qs*jerk,1e-9));
        }
    }
    puts("Analytical S-curve and six-axis reference: PASS");

    /* Independent differentiation away from timing/knot discontinuities. */
    const real_t delta=1e-5;
    const real_t times[]={0.2,0.73,1.12,1.8};
    for (size_t i=0; i<sizeof times/sizeof times[0]; ++i) {
        PathProgressReferenceSample before,after;
        CHECK(path_progress_reference_evaluate(&ref,times[i]-delta,&before));
        CHECK(path_progress_reference_evaluate(&ref,times[i],&sample));
        CHECK(path_progress_reference_evaluate(&ref,times[i]+delta,&after));
        for (size_t j=0; j<ROBOT_DOF; ++j) {
            CHECK(near((after.q.q[j]-before.q.q[j])/(2*delta),sample.qdot.q[j],2e-6));
            CHECK(near((after.qdot.q[j]-before.qdot.q[j])/(2*delta),sample.qddot.q[j],2e-4));
        }
    }
    puts("Time derivative finite-difference comparison: PASS");

    size_t count=s_curve_profile_sample_count(&profile);
    CHECK(count==668);
    real_t previous=-1.0;
    for (size_t i=0; i<count; ++i) {
        CHECK(path_progress_reference_evaluate_index(&ref,i,&sample));
        CHECK(sample.timing.t>previous);
        previous=sample.timing.t;
    }
    CHECK(sample.timing.t==profile.info.T && sample.timing.s==1.0);
    for (size_t j=0; j<ROBOT_DOF; ++j) {
        CHECK(near(sample.q.q[j],q[3].q[j],1e-12));
        CHECK(sample.qdot.q[j]==0.0 && sample.qddot.q[j]==0.0);
    }
    CHECK(path_progress_reference_evaluate_index(&ref,0,&sample));
    for (size_t j=0; j<ROBOT_DOF; ++j) {
        CHECK(near(sample.q.q[j],q[0].q[j],1e-12));
        CHECK(sample.qdot.q[j]==0.0 && sample.qddot.q[j]==0.0);
    }
    puts("Sample grid and exact endpoint rest: PASS");

    CHECK(!path_progress_reference_evaluate(&ref,-0.001,&sample));
    CHECK(!path_progress_reference_evaluate(&ref,2.001,&sample));
    CHECK(!path_progress_reference_evaluate(&ref,NAN,&sample));
    CHECK(!path_progress_reference_evaluate(&ref,INFINITY,&sample));
    CHECK(!path_progress_reference_evaluate_index(&ref,count,&sample));
    CHECK(!path_progress_reference_evaluate(NULL,0,&sample));
    CHECK(!path_progress_reference_evaluate(&ref,0,NULL));
    CHECK(sample.timing.t==0.0);
    puts("Out-of-domain reference rejection: PASS");
    puts("V03.1 TIMED REFERENCE: PASS");
    return EXIT_SUCCESS;
}
