#include "path_progress_fit.h"
#include "../Kinematics/control_fk.h"
#include "../Math/math3d.h"

#include <math.h>

static bool within(const RobotConfig *robot, size_t j, real_t q)
{
    return isfinite(q) && q>=robot->limits.qMin[j] && q<=robot->limits.qMax[j];
}

static bool fk_errors(const RobotConfig *robot, const PathProgressGeometry *g,
                      real_t s, const JointVector *q, real_t *pe, real_t *re)
{
    PathProgressGeometrySample target;
    Mat4 actual;
    if (!path_progress_geometry_evaluate(g,s,&target)) return false;
    for (size_t j=0;j<ROBOT_DOF;++j)
        if (!isfinite(q->q[j])) return false;
    control_fk(robot,q->q,actual.m);
    *pe=vec3_norm(vec3_sub(mat4_translation(actual),target.pose.p));
    Mat3 r=mat3_mul(mat3_transpose(target.pose.R),mat4_rotation(actual));
    Vec3 skew={{r.m[2][1]-r.m[1][2],r.m[0][2]-r.m[2][0],r.m[1][0]-r.m[0][1]}};
    *re=atan2(vec3_norm(skew),r.m[0][0]+r.m[1][1]+r.m[2][2]-1.0);
    return isfinite(*pe) && isfinite(*re);
}

static bool hull_ok(const RobotConfig *robot, const PathProgressCubic *c,
                    real_t h, const JointVector *end)
{
    for (size_t j=0;j<ROBOT_DOF;++j) {
        real_t slope=c->b.q[j]+2*c->c.q[j]*h+3*c->d.q[j]*h*h;
        if (!within(robot,j,c->a.q[j]) ||
            !within(robot,j,c->a.q[j]+c->b.q[j]*h/3) ||
            !within(robot,j,end->q[j]-slope*h/3) ||
            !within(robot,j,end->q[j])) return false;
    }
    return true;
}

static PathProgressFitStatus fit_internal(const RobotConfig *robot,
    const PathProgressGeometry *g, JointVector seed, bool inherit_start,
    const ADLSParameters *parameters, PathProgressFitWorkspace *w,
    const SCurveProfile *timing, PathProgressFitReport *report)
{
    if (!report) return PATH_PROGRESS_FIT_INVALID;
    *report=(PathProgressFitReport){0};
    if (!robot || !g || !w || !w->nodes || !w->q_nodes ||
        !w->coefficients || !w->work || !w->refine || !w->ik ||
        robot->identity.dof!=ROBOT_DOF ||
        !isfinite(g->length) || g->length<=0.0) return PATH_PROGRESS_FIT_INVALID;
    for (size_t j=0;j<ROBOT_DOF;++j)
        if (!isfinite(robot->limits.qMin[j]) || !isfinite(robot->limits.qMax[j]) ||
            !within(robot,j,seed.q[j])) return PATH_PROGRESS_FIT_INVALID;
    size_t capacity=w->capacity;
    if (capacity>PATH_PROGRESS_MAX_NODES) capacity=PATH_PROGRESS_MAX_NODES;
    real_t intervals=ceil(g->length/PATH_PROGRESS_NODE_SPACING);
    if (intervals<3) intervals=3;
    if (capacity<4 || !isfinite(intervals) || intervals>(real_t)(capacity-1))
        return PATH_PROGRESS_FIT_CAPACITY;
    size_t n=(size_t)intervals+1;
    for (size_t i=0;i<n;++i) w->nodes[i]=(real_t)i/(real_t)(n-1);

    for (unsigned pass=0;pass<=PATH_PROGRESS_MAX_REFINEMENTS;++pass) {
        *report=(PathProgressFitReport){0};
        report->refinement_passes=pass;
        JointVector previous=seed;
        for (size_t i=0;i<n;++i) {
            PathProgressGeometrySample pose;
            if (!path_progress_geometry_evaluate(g,w->nodes[i],&pose))
                return PATH_PROGRESS_FIT_INVALID;
            if (i==0 && inherit_start) w->q_nodes[i]=seed;
            else {
                Mat4 target=mat4_identity();
                mat4_set_rotation(&target,pose.pose.R);
                mat4_set_translation(&target,pose.pose.p);
                /* Tighter solve than the acceptance threshold leaves room
                 * for spline interpolation error. Legacy defaults unchanged. */
                if (!adls_ik_with_tolerances(robot,(const double (*)[4])target.m,
                        previous.q,parameters,1e-7,1e-7,w->q_nodes[i].q,w->ik))
                    return PATH_PROGRESS_FIT_IK_FAILED;
            }
            real_t pe,re;
            if (!fk_errors(robot,g,w->nodes[i],&w->q_nodes[i],&pe,&re) ||
                pe>PATH_PROGRESS_POSITION_TOLERANCE || re>PATH_PROGRESS_ROTATION_TOLERANCE)
                return PATH_PROGRESS_FIT_IK_FAILED;
            previous=w->q_nodes[i];
        }
        if (!path_progress_build(w->nodes,w->q_nodes,n,w->coefficients,n-1,w->work,n))
            return PATH_PROGRESS_FIT_CUBIC_FAILED;
        size_t splits=0;
        for (size_t i=0;i<n-1;++i) {
            const real_t h=w->nodes[i+1]-w->nodes[i];
            bool bad=!hull_ok(robot,&w->coefficients[i],h,&w->q_nodes[i+1]);
            /* Bound the actual spatial IK node step as well as the finer
             * interpolated checks. Interior subdivision must not conceal
             * a large adjacent-node change. */
            for (size_t j=0;j<ROBOT_DOF;++j)
                if (fabs(w->q_nodes[i+1].q[j]-w->q_nodes[i].q[j])>
                    PATH_PROGRESS_STEP_TOLERANCE) bad=true;
            JointVector last=w->q_nodes[i];
            for (unsigned k=0;k<=8;++k) {
                const real_t s=k==8?w->nodes[i+1]:w->nodes[i]+h*k/8;
                PathProgressSpatial p;
                real_t pe,re;
                if (!path_progress_evaluate(w->nodes,w->coefficients,n,s,&p) ||
                    !fk_errors(robot,g,s,&p.q,&pe,&re))
                    return PATH_PROGRESS_FIT_CUBIC_FAILED;
                if (pe>report->max_position_error) report->max_position_error=pe;
                if (re>report->max_rotation_error) report->max_rotation_error=re;
                if (pe>PATH_PROGRESS_POSITION_TOLERANCE || re>PATH_PROGRESS_ROTATION_TOLERANCE)
                    bad=true;
                for (size_t j=0;j<ROBOT_DOF;++j)
                    if (!within(robot,j,p.q.q[j]) ||
                        fabs(p.q.q[j]-last.q[j])>PATH_PROGRESS_STEP_TOLERANCE) bad=true;
                last=p.q;
            }
            w->refine[i]=bad;
        }

        bool rate_failed=false, step_failed=false;
        if (timing) {
            PathProgressReference ref={w->nodes,w->coefficients,n,timing};
            JointVector last={0};
            for (size_t k=0;k<timing->sampleCount;++k) {
                PathProgressReferenceSample sample;
                PathProgressSpatial spatial;
                real_t pe,re;
                if (!path_progress_reference_evaluate_index(&ref,k,&sample) ||
                    !path_progress_evaluate(w->nodes,w->coefficients,n,
                                             sample.timing.s,&spatial) ||
                    !fk_errors(robot,g,sample.timing.s,&sample.q,&pe,&re))
                    return PATH_PROGRESS_FIT_CUBIC_FAILED;
                if (pe>report->max_position_error) report->max_position_error=pe;
                if (re>report->max_rotation_error) report->max_rotation_error=re;
                bool bad=pe>PATH_PROGRESS_POSITION_TOLERANCE ||
                         re>PATH_PROGRESS_ROTATION_TOLERANCE;
                for (size_t j=0;j<ROBOT_DOF;++j) {
                    if (!within(robot,j,sample.q.q[j])) bad=true;
                    real_t v=fabs(sample.qdot.q[j]), a=fabs(sample.qddot.q[j]);
                    if (v>report->peak_joint_velocity[j]) report->peak_joint_velocity[j]=v;
                    if (a>report->peak_joint_acceleration[j]) report->peak_joint_acceleration[j]=a;
                    if (v>robot->limits.qdMax[j] ||
                        (robot->limits.qddMaxDefined && a>robot->limits.qddMax[j]))
                        rate_failed=true;
                    if (k) {
                        real_t step=fabs(sample.q.q[j]-last.q[j]);
                        if (step>report->max_execution_step) report->max_execution_step=step;
                        if (step>PATH_PROGRESS_STEP_TOLERANCE) step_failed=true;
                    }
                }
                if (bad) {
                    w->refine[spatial.interval]=true;
                    if (spatial.interval>0 && sample.timing.s==w->nodes[spatial.interval])
                        w->refine[spatial.interval-1]=true;
                }
                last=sample.q;
            }
        }
        for (size_t i=0;i<n-1;++i) if (w->refine[i]) ++splits;
        if (!splits) {
            if (rate_failed) return PATH_PROGRESS_FIT_RATE_LIMIT;
            if (step_failed) return PATH_PROGRESS_FIT_EXECUTION_STEP;
            report->node_count=n;
            report->sample_count=timing?timing->sampleCount:0;
            return PATH_PROGRESS_FIT_OK;
        }
        if (pass==PATH_PROGRESS_MAX_REFINEMENTS)
            return PATH_PROGRESS_FIT_REFINEMENT_EXHAUSTED;
        if (splits>capacity-n) return PATH_PROGRESS_FIT_CAPACITY;

        /* Backward expansion avoids a second node array. Re-solve all
         * spatial nodes sequentially on the next pass, preserving branch seed. */
        size_t dest=n+splits;
        w->nodes[--dest]=w->nodes[n-1];
        for (size_t i=n-1;i>0;--i) {
            real_t a=w->nodes[i-1], b=w->nodes[i];
            if (w->refine[i-1]) w->nodes[--dest]=a+(b-a)*0.5;
            w->nodes[--dest]=a;
        }
        n+=splits;
    }
    return PATH_PROGRESS_FIT_REFINEMENT_EXHAUSTED;
}

PathProgressFitStatus path_progress_fit(const RobotConfig *robot,
    const PathProgressGeometry *g, JointVector seed, bool inherit_start,
    const ADLSParameters *parameters, PathProgressFitWorkspace *w,
    PathProgressFitReport *report)
{
    return fit_internal(robot,g,seed,inherit_start,parameters,w,NULL,report);
}

PathProgressFitStatus path_progress_plan_segment(const RobotConfig *robot,
    const PathProgressGeometry *g, JointVector seed, bool inherit_start,
    const ADLSParameters *parameters, const PathProgressMotionLimits *limits,
    PathProgressFitWorkspace *w, SCurveProfile *timing,
    PathProgressFitReport *report)
{
    if (report) *report=(PathProgressFitReport){0};
    if (timing) *timing=(SCurveProfile){0};
    if (!report || !timing || !robot || !g || !limits ||
        !isfinite(g->length) || g->length<=0.0)
        return PATH_PROGRESS_FIT_INVALID;
    for (size_t j=0;j<ROBOT_DOF;++j) {
        if (!isfinite(robot->limits.qdMax[j]) || robot->limits.qdMax[j]<=0.0 ||
            (robot->limits.qddMaxDefined &&
             (!isfinite(robot->limits.qddMax[j]) || robot->limits.qddMax[j]<=0.0)))
            return PATH_PROGRESS_FIT_INVALID;
    }
    SCurveProfile profile;
    if (!s_curve_profile_init_bounded(limits->tcp_speed/g->length,
            limits->tcp_acceleration/g->length,limits->tcp_jerk/g->length,
            limits->dt,limits->max_samples,&profile))
        return PATH_PROGRESS_FIT_TIMING_FAILED;
    PathProgressFitStatus status=fit_internal(robot,g,seed,inherit_start,
                                             parameters,w,&profile,report);
    if (status==PATH_PROGRESS_FIT_OK) *timing=profile;
    return status;
}
