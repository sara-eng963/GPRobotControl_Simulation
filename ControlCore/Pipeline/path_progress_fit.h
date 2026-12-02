#ifndef PATH_PROGRESS_FIT_H
#define PATH_PROGRESS_FIT_H

#include "../Trajectory/path_progress_geometry.h"
#include "../Trajectory/path_progress_cubic.h"
#include "../Trajectory/path_progress_reference.h"
#include "../Kinematics/adls_ik.h"

#define PATH_PROGRESS_MAX_NODES 5000U
#define PATH_PROGRESS_MAX_REFINEMENTS 6U
#define PATH_PROGRESS_NODE_SPACING 0.0025
#define PATH_PROGRESS_POSITION_TOLERANCE 1e-5
#define PATH_PROGRESS_ROTATION_TOLERANCE 1e-4
#define PATH_PROGRESS_STEP_TOLERANCE 0.10

/* All arrays caller-owned and nonoverlapping. Capacity entries for nodes,
 * q_nodes, work; capacity-1 for coefficients and refine. ik is scratch.
 * Successful output remains valid until these buffers are reused. */
typedef struct {
    size_t capacity;
    real_t *nodes;
    JointVector *q_nodes;
    PathProgressCubic *coefficients;
    PathProgressWork *work;
    bool *refine;
    ADLSInfo *ik;
} PathProgressFitWorkspace;

typedef enum {
    PATH_PROGRESS_FIT_OK=0,
    PATH_PROGRESS_FIT_INVALID,
    PATH_PROGRESS_FIT_CAPACITY,
    PATH_PROGRESS_FIT_IK_FAILED,
    PATH_PROGRESS_FIT_CUBIC_FAILED,
    PATH_PROGRESS_FIT_REFINEMENT_EXHAUSTED,
    PATH_PROGRESS_FIT_TIMING_FAILED,
    PATH_PROGRESS_FIT_RATE_LIMIT,
    PATH_PROGRESS_FIT_EXECUTION_STEP
} PathProgressFitStatus;

typedef struct {
    size_t node_count;
    unsigned refinement_passes;
    real_t max_position_error;
    real_t max_rotation_error;
    size_t sample_count; /* zero unless complete timed planning succeeds */
    real_t peak_joint_velocity[ROBOT_DOF];
    real_t peak_joint_acceleration[ROBOT_DOF];
    real_t max_execution_step;
} PathProgressFitReport;

typedef struct {
    real_t tcp_speed;        /* m/s, tangential */
    real_t tcp_acceleration; /* m/s^2, tangential */
    real_t tcp_jerk;         /* m/s^3, tangential */
    real_t dt;              /* seconds */
    size_t max_samples;     /* hard bound on validation work */
} PathProgressMotionLimits;

/* Fit an exact Cartesian segment. On failure discard all workspace output.
 * If inherit_start, the supplied seed is the exact first joint node and
 * must satisfy FK and joint limits. Successful fit checks spatial knots,
 * adjacent IK node steps, seven interior points per interval and the
 * whole position-limit hull.
 * Timed sample/velocity checks are separate, before production execution. */
PathProgressFitStatus path_progress_fit(const RobotConfig *robot,
    const PathProgressGeometry *geometry, JointVector seed, bool inherit_start,
    const ADLSParameters *ik_parameters, PathProgressFitWorkspace *ws,
    PathProgressFitReport *report);

/* Complete a single-segment plan, using exact path length for timing.
 * Validate spatial hulls and every timed sample before returning success.
 * Timing is cleared on failure. Use the successful workspace and timing
 * to construct a PathProgressReference. Joint-rate violations reject the
 * request; they are never hidden by clipping or automatic retiming.
 * Caller owns all memory; no execution or storage side effects. */
PathProgressFitStatus path_progress_plan_segment(const RobotConfig *robot,
    const PathProgressGeometry *geometry, JointVector seed, bool inherit_start,
    const ADLSParameters *ik_parameters, const PathProgressMotionLimits *limits,
    PathProgressFitWorkspace *ws, SCurveProfile *timing,
    PathProgressFitReport *report);

#endif
