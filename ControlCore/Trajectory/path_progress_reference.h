#ifndef PATH_PROGRESS_REFERENCE_H
#define PATH_PROGRESS_REFERENCE_H

#include "path_progress_cubic.h"
#include "s_curve_profile.h"

/* Borrowed, immutable data for one successfully planned spatial segment.
 * The nodes and coefficients must come from path_progress_build(), and
 * timing must come from s_curve_profile_init() with normalized limits. */
typedef struct {
    const real_t *nodes;
    const PathProgressCubic *coefficients;
    size_t node_count;
    const SCurveProfile *timing;
} PathProgressReference;

typedef struct {
    SCurveSample timing;
    JointVector q;       /* rad */
    JointVector qdot;    /* rad/s */
    JointVector qddot;   /* rad/s^2 */
    JointVector qjerk;   /* rad/s^3, one-sided at phase/knot boundaries */
} PathProgressReferenceSample;

/* Evaluate local time in [0,T]. Reject extrapolation rather than clamping.
 * Exact endpoints have zero reference velocity and acceleration.
 * Output is unchanged on failure. No storage or hardware access. */
bool path_progress_reference_evaluate(const PathProgressReference *ref,
                                      real_t time,
                                      PathProgressReferenceSample *out);

/* Use the existing profile's sample-time convention, including the exact
 * terminal time (which need not lie on the regular sampling grid). */
bool path_progress_reference_evaluate_index(const PathProgressReference *ref,
                                            size_t index,
                                            PathProgressReferenceSample *out);

#endif
