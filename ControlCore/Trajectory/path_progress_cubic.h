#ifndef PATH_PROGRESS_CUBIC_H
#define PATH_PROGRESS_CUBIC_H

#include "../Math/control_types.h"

/* One interval, coefficients in ascending powers of s - nodes[k]. */
typedef struct {
    JointVector a, b, c, d;
} PathProgressCubic;

/* Caller-owned workspace: n rows; no heap or variable-length arrays. */
typedef struct {
    real_t diagonal, upper, multiplier, curvature;
} PathProgressWork;

typedef struct {
    JointVector q, qs, qss, qsss;
    size_t interval;
} PathProgressSpatial;

/* Buffers must not overlap. n >= 4, nodes strictly increasing from 0 to 1.
 * q_nodes has n entries, out has at least n-1, work has at least n.
 * On failure discard the output. */
bool path_progress_build(const real_t *nodes, const JointVector *q_nodes,
                         size_t n, PathProgressCubic *out, size_t out_count,
                         PathProgressWork *work, size_t work_count);

/* Evaluate a successfully built, unchanged spline. Internal knots belong
 * to the right interval; s=1 belongs to the last interval. */
bool path_progress_evaluate(const real_t *nodes, const PathProgressCubic *c,
                            size_t n, real_t s, PathProgressSpatial *out);

/* NaN sddd denotes undefined jerk at a trapezoidal timing switch. */
bool path_progress_chain_rule(const PathProgressSpatial *spatial,
                             real_t sd, real_t sdd, real_t sddd,
                             JointVector *velocity, JointVector *acceleration,
                             JointVector *jerk);
#endif
