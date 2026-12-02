#include "path_progress_reference.h"

#include <float.h>
#include <math.h>

bool path_progress_reference_evaluate(const PathProgressReference *ref,
                                      real_t time,
                                      PathProgressReferenceSample *out)
{
    if (!ref || !out || !ref->timing || !ref->nodes ||
        !ref->coefficients || ref->node_count < 4 ||
        ref->timing->sampleCount < 2 ||
        !isfinite(ref->timing->info.T) || ref->timing->info.T <= 0.0 ||
        !isfinite(time) || time < 0.0 || time > ref->timing->info.T)
        return false;

    PathProgressReferenceSample sample = {0};
    if (!s_curve_profile_evaluate(ref->timing, time, &sample.timing))
        return false;

    /* Match MATLAB's endpoint roundoff policy, not arbitrary clipping. */
    if (sample.timing.s < 0.0 && sample.timing.s >= -8.0 * DBL_EPSILON)
        sample.timing.s = 0.0;
    if (sample.timing.s > 1.0 && sample.timing.s <= 1.0 + 8.0 * DBL_EPSILON)
        sample.timing.s = 1.0;

    if (!isfinite(sample.timing.sDDDot))
        return false;

    PathProgressSpatial spatial;
    if (!path_progress_evaluate(ref->nodes, ref->coefficients,
                                ref->node_count, sample.timing.s, &spatial))
        return false;

    sample.q = spatial.q;
    if (!path_progress_chain_rule(&spatial, sample.timing.sDot,
                                  sample.timing.sDDot, sample.timing.sDDDot,
                                  &sample.qdot, &sample.qddot, &sample.qjerk))
        return false;

    *out = sample;
    return true;
}

bool path_progress_reference_evaluate_index(const PathProgressReference *ref,
                                            size_t index,
                                            PathProgressReferenceSample *out)
{
    real_t time;
    if (!ref || !ref->timing || !out ||
        !s_curve_profile_sample_time(ref->timing, index, &time))
        return false;
    return path_progress_reference_evaluate(ref, time, out);
}
