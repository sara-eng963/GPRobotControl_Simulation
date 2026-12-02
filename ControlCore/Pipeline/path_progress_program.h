#ifndef PATH_PROGRESS_PROGRAM_H
#define PATH_PROGRESS_PROGRAM_H

#include "path_progress_fit.h"

/* Each segment owns distinct persistent nodes and coefficients; q_nodes,
 * work, refine and ik scratch may be shared between segment workspaces.
 * All caller buffers must satisfy path_progress_fit.h capacity contracts.
 * Neither the requests nor the workspace descriptors are retained. */
typedef struct {
    PathProgressGeometry geometry;
    PathProgressFitWorkspace workspace;
} PathProgressSegmentRequest;

typedef struct {
    const real_t *nodes;
    const PathProgressCubic *coefficients;
    SCurveProfile timing;
    PathProgressFitReport report;
    real_t start_time, end_time;
    size_t first_index, last_index; /* overlapping waypoint index */
} PathProgressProgramSegment;

typedef struct {
    const PathProgressProgramSegment *segments;
    size_t segment_count, sample_count;
    real_t duration;
} PathProgressProgram;

typedef struct {
    size_t segment_index; /* zero-based; exact waypoint belongs to previous */
    real_t time;          /* global time, seconds */
    PathProgressReferenceSample reference; /* local segment timing */
} PathProgressProgramSample;

/* Plan all segments at rest-to-rest boundaries using a common timing limit
 * set. limits->max_samples bounds total unique samples across the program.
 * Adjacent Cartesian endpoints must match within FK tolerances. The next
 * segment inherits the preceding final joint state, not a fresh IK seed.
 * On failure program is empty; discard all partial segment outputs.
 * failed_segment, if supplied, receives SIZE_MAX on success or invalid
 * top-level arguments, otherwise the index of the failing segment.
 * Keep segment records, nodes and coefficients unchanged after success. */
PathProgressFitStatus path_progress_plan_program(const RobotConfig *robot,
    const PathProgressSegmentRequest *requests, size_t count,
    JointVector seed, bool inherit_start, const ADLSParameters *parameters,
    const PathProgressMotionLimits *limits, PathProgressProgramSegment *segments,
    size_t segment_capacity, PathProgressProgram *program, size_t *failed_segment);

/* Global reference time is continuous and exact intermediate endpoints are
 * owned by the preceding segment. No extrapolation or hardware commands. */
bool path_progress_program_evaluate(const PathProgressProgram *program,
                                    real_t time, PathProgressProgramSample *out);

/* Enumerate each segment's existing sample grid; omit duplicated starts.
 * Merge a penultimate grid sample only when within endpoint roundoff.
 * Exact segment endpoints can be off the regular dt grid. This is a
 * planning reference, NOT a uniform-period executable storage format. */
bool path_progress_program_evaluate_index(const PathProgressProgram *program,
                                          size_t index, PathProgressProgramSample *out);

#endif
