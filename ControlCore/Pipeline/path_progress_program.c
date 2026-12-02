#include "path_progress_program.h"
#include "../Math/math3d.h"

#include <float.h>
#include <math.h>

static PathProgressReference reference_of(const PathProgressProgramSegment *s)
{
    return (PathProgressReference){s->nodes,s->coefficients,
                                   s->report.node_count,&s->timing};
}

static bool continuous_geometry(const PathProgressGeometry *a,
                                const PathProgressGeometry *b)
{
    PathProgressGeometrySample p,q;
    if (!path_progress_geometry_evaluate(a,1,&p) ||
        !path_progress_geometry_evaluate(b,0,&q)) return false;
    real_t pe=vec3_norm(vec3_sub(p.pose.p,q.pose.p));
    real_t re=rotation_error(p.pose.R,q.pose.R);
    return isfinite(pe) && isfinite(re) &&
           pe<=PATH_PROGRESS_POSITION_TOLERANCE &&
           re<=PATH_PROGRESS_ROTATION_TOLERANCE;
}

/* Keep the exact endpoint, dropping only a redundant penultimate regular
 * sample within floating-point roundoff. The legacy standalone profile grid
 * is left unchanged. Check that every resulting global time is representable
 * and strictly increasing before publishing the program. */
static bool normalize_program_grid(PathProgressProgramSegment *s)
{
    size_t count=s->timing.sampleCount;
    if (count<2 || count!=s->report.sample_count) return false;
    if (count>2) {
        real_t penultimate;
        if (!s_curve_profile_sample_time(&s->timing,count-2,&penultimate))
            return false;
        real_t gap=s->timing.info.T-penultimate;
        real_t tolerance=8.0*DBL_EPSILON*fmax(s->timing.info.T,s->timing.info.dt);
        /* Never merge a meaningful fraction of the requested sample period. */
        tolerance=fmin(tolerance,s->timing.info.dt*1e-6);
        if (gap>=0.0 && gap<=tolerance) {
            --count;
            s->timing.sampleCount=count;
            s->report.sample_count=count;
        }
    }
    real_t previous=s->start_time;
    for (size_t i=1;i<count;++i) {
        real_t local;
        if (!s_curve_profile_sample_time(&s->timing,i,&local)) return false;
        real_t global=i==count-1?s->end_time:s->start_time+local;
        if (!isfinite(global) || global<=previous ||
            (i<count-1 && global>=s->end_time))
            return false;
        previous=global;
    }
    return previous==s->end_time;
}

PathProgressFitStatus path_progress_plan_program(const RobotConfig *robot,
    const PathProgressSegmentRequest *requests, size_t count,
    JointVector seed, bool inherit_start, const ADLSParameters *parameters,
    const PathProgressMotionLimits *limits, PathProgressProgramSegment *segments,
    size_t segment_capacity, PathProgressProgram *program, size_t *failed_segment)
{
    if (failed_segment) *failed_segment=SIZE_MAX;
    if (!program) return PATH_PROGRESS_FIT_INVALID;
    *program=(PathProgressProgram){0};
    if (!robot || !requests || !limits || !segments || !count ||
        count>segment_capacity || limits->max_samples<2)
        return PATH_PROGRESS_FIT_INVALID;

    real_t time=0;
    size_t total=0;
    for (size_t i=0;i<count;++i) {
        if (failed_segment) *failed_segment=i;
        PathProgressFitWorkspace ws=requests[i].workspace;
        /* Prevent accidental reuse of persistent arrays. Partial overlaps
         * are forbidden by the caller-owned buffer contract. */
        for (size_t j=0;j<i;++j)
            if (ws.nodes==segments[j].nodes ||
                ws.coefficients==segments[j].coefficients)
                return PATH_PROGRESS_FIT_INVALID;
        if (i && !continuous_geometry(&requests[i-1].geometry,&requests[i].geometry))
            return PATH_PROGRESS_FIT_INVALID;

        PathProgressMotionLimits bounded=*limits;
        bounded.max_samples=limits->max_samples-total+(i?1U:0U);
        if (bounded.max_samples<2) return PATH_PROGRESS_FIT_TIMING_FAILED;
        PathProgressProgramSegment s={0};
        PathProgressFitStatus status=path_progress_plan_segment(
            robot,&requests[i].geometry,seed,i?true:inherit_start,
            parameters,&bounded,&ws,&s.timing,&s.report);
        if (status!=PATH_PROGRESS_FIT_OK) return status;
        if (s.report.sample_count<2 || s.report.sample_count>bounded.max_samples)
            return PATH_PROGRESS_FIT_TIMING_FAILED;
        s.nodes=ws.nodes;
        s.coefficients=ws.coefficients;
        s.start_time=time;
        s.end_time=time+s.timing.info.T;
        if (!isfinite(s.end_time) || s.end_time<=time)
            return PATH_PROGRESS_FIT_TIMING_FAILED;
        if (!normalize_program_grid(&s))
            return PATH_PROGRESS_FIT_TIMING_FAILED;
        s.first_index=i?total-1:0;
        s.last_index=s.first_index+s.report.sample_count-1;
        total=s.last_index+1;
        time=s.end_time;

        /* Inherit the actual endpoint of the polynomial, not an independent
         * IK solution. This also keeps equivalent 2pi branches consistent. */
        PathProgressReference ref=reference_of(&s);
        PathProgressReferenceSample end;
        if (!path_progress_reference_evaluate(&ref,s.timing.info.T,&end))
            return PATH_PROGRESS_FIT_CUBIC_FAILED;
        seed=end.q;
        segments[i]=s;
    }
    *program=(PathProgressProgram){segments,count,total,time};
    if (failed_segment) *failed_segment=SIZE_MAX;
    return PATH_PROGRESS_FIT_OK;
}

bool path_progress_program_evaluate(const PathProgressProgram *p,
                                    real_t time, PathProgressProgramSample *out)
{
    if (!p || !out || !p->segments || !p->segment_count ||
        !isfinite(time) || time<0 || time>p->duration) return false;
    size_t lo=0,hi=p->segment_count-1;
    while (lo<hi) {
        size_t mid=lo+(hi-lo)/2;
        if (time<=p->segments[mid].end_time) hi=mid; else lo=mid+1;
    }
    const PathProgressProgramSegment *s=&p->segments[lo];
    if (time<s->start_time || time>s->end_time) return false;
    real_t local=time-s->start_time;
    if (time==s->end_time || local>s->timing.info.T) local=s->timing.info.T;
    PathProgressReference ref=reference_of(s);
    PathProgressProgramSample v={0};
    if (!path_progress_reference_evaluate(&ref,local,&v.reference)) return false;
    v.segment_index=lo;
    v.time=time;
    *out=v;
    return true;
}

bool path_progress_program_evaluate_index(const PathProgressProgram *p,
                                          size_t index, PathProgressProgramSample *out)
{
    if (!p || !out || !p->segments || !p->segment_count ||
        index>=p->sample_count) return false;
    size_t lo=0,hi=p->segment_count-1;
    while (lo<hi) {
        size_t mid=lo+(hi-lo)/2;
        if (index<=p->segments[mid].last_index) hi=mid; else lo=mid+1;
    }
    const PathProgressProgramSegment *s=&p->segments[lo];
    if (index<s->first_index || index>s->last_index) return false;
    PathProgressReference ref=reference_of(s);
    PathProgressProgramSample v={0};
    if (!path_progress_reference_evaluate_index(&ref,index-s->first_index,&v.reference))
        return false;
    v.segment_index=lo;
    v.time=index==s->last_index?s->end_time:s->start_time+v.reference.timing.t;
    *out=v;
    return true;
}
