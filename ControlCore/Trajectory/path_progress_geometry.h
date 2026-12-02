#ifndef PATH_PROGRESS_GEOMETRY_H
#define PATH_PROGRESS_GEOMETRY_H

#include "circular_path.h"

/* Continuous Cartesian path, parameterized by normalized arc length s. */
typedef struct {
    Vec3 start, end;
    Quat start_orientation, end_orientation;
    CircularPathInfo circle;
    real_t length;  /* metres */
    bool circular;
} PathProgressGeometry;

typedef struct {
    Pose pose;
    Vec3 ps, pss, psss; /* position derivatives per unit progress */
} PathProgressGeometrySample;

/* Inputs are base-frame metres and nonzero finite quaternions.
 * Zero-length translational paths are not supported in this planner. */
bool path_progress_geometry_line(Vec3 start, Vec3 end, Quat qa, Quat qb,
                                 PathProgressGeometry *out);
bool path_progress_geometry_arc(Vec3 start, Vec3 mid, Vec3 end,
                                Quat qa, Quat qb, PathProgressGeometry *out);
bool path_progress_geometry_full_circle(Vec3 p1, Vec3 p2, Vec3 p3,
                                        int direction, Quat qa, Quat qb,
                                        PathProgressGeometry *out);

/* Requires successfully initialized, unchanged geometry. Rejects queries
 * outside [0,1]. Output is unchanged on failure. */
bool path_progress_geometry_evaluate(const PathProgressGeometry *g,
                                     real_t s, PathProgressGeometrySample *out);

#endif
