#include "path_progress_geometry.h"
#include "../Math/math3d.h"

#include <math.h>

static bool finite_vec(Vec3 p)
{
    return isfinite(p.v[0]) && isfinite(p.v[1]) && isfinite(p.v[2]);
}

static bool unit_quat(Quat q, Quat *out)
{
    real_t n=hypot(hypot(q.w,q.x),hypot(q.y,q.z));
    if (!isfinite(n) || n<=0.0) return false;
    *out=(Quat){q.w/n,q.x/n,q.y/n,q.z/n};
    return true;
}

static bool init_common(Vec3 start, Vec3 end, Quat qa, Quat qb,
                        PathProgressGeometry *g)
{
    if (!finite_vec(start) || !finite_vec(end) ||
        !unit_quat(qa,&g->start_orientation) ||
        !unit_quat(qb,&g->end_orientation)) return false;
    g->start=start;
    g->end=end;
    return true;
}

bool path_progress_geometry_line(Vec3 start, Vec3 end, Quat qa, Quat qb,
                                 PathProgressGeometry *out)
{
    PathProgressGeometry g={0};
    if (!out || !init_common(start,end,qa,qb,&g)) return false;
    g.length=vec3_norm(vec3_sub(end,start));
    if (!isfinite(g.length) || g.length<=0.0) return false;
    *out=g;
    return true;
}

static bool finish_circle(PathProgressGeometry *g, PathProgressGeometry *out)
{
    g->length=g->circle.radius*fabs(g->circle.thetaTotal);
    if (!isfinite(g->length) || g->length<=0.0 ||
        !finite_vec(g->circle.center) || !finite_vec(g->circle.axis) ||
        !finite_vec(g->circle.e1) || !finite_vec(g->circle.e2)) return false;
    g->circular=true;
    *out=*g;
    return true;
}

bool path_progress_geometry_arc(Vec3 start, Vec3 mid, Vec3 end,
                                Quat qa, Quat qb, PathProgressGeometry *out)
{
    PathProgressGeometry g={0};
    if (!out || !init_common(start,end,qa,qb,&g) || !finite_vec(mid) ||
        !circular_path_fit_arc(start,mid,end,&g.circle)) return false;
    return finish_circle(&g,out);
}

bool path_progress_geometry_full_circle(Vec3 p1, Vec3 p2, Vec3 p3,
                                        int direction, Quat qa, Quat qb,
                                        PathProgressGeometry *out)
{
    PathProgressGeometry g={0};
    if (!out || !init_common(p1,p1,qa,qb,&g) ||
        !finite_vec(p2) || !finite_vec(p3) ||
        !circular_path_fit_full(p1,p2,p3,direction,&g.circle)) return false;
    return finish_circle(&g,out);
}

bool path_progress_geometry_evaluate(const PathProgressGeometry *g,
                                     real_t s, PathProgressGeometrySample *out)
{
    if (!g || !out || !isfinite(s) || s<0.0 || s>1.0 ||
        !isfinite(g->length) || g->length<=0.0) return false;
    PathProgressGeometrySample sample={0};
    Quat orientation;
    if (g->circular) {
        const CircularPathInfo *c=&g->circle;
        const real_t w=c->thetaTotal, theta=w*s;
        const real_t co=cos(theta), si=sin(theta);
        Vec3 radial=vec3_scale(vec3_add(vec3_scale(c->e1,co),
                                       vec3_scale(c->e2,si)),c->radius);
        Vec3 angular=vec3_scale(vec3_add(vec3_scale(c->e1,-si),
                                        vec3_scale(c->e2,co)),c->radius);
        sample.pose.p=vec3_add(c->center,radial);
        sample.ps=vec3_scale(angular,w);
        sample.pss=vec3_scale(radial,-w*w);
        sample.psss=vec3_scale(angular,-w*w*w);
        orientation=circular_path_orientation(g->start_orientation,
                     g->end_orientation,c->axis,w,s);
    } else {
        sample.ps=vec3_sub(g->end,g->start);
        sample.pose.p=vec3_add(g->start,vec3_scale(sample.ps,s));
        orientation=quat_slerp(g->start_orientation,g->end_orientation,s);
    }
    sample.pose.R=quat_to_rotm(orientation);
    if (!finite_vec(sample.pose.p) || !finite_vec(sample.ps) ||
        !finite_vec(sample.pss) || !finite_vec(sample.psss)) return false;
    for (size_t i=0;i<3;++i)
        for (size_t j=0;j<3;++j)
            if (!isfinite(sample.pose.R.m[i][j])) return false;
    *out=sample;
    return true;
}
