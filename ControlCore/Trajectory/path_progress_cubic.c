#include "path_progress_cubic.h"
#include <float.h>
#include <math.h>

bool path_progress_build(const real_t *s, const JointVector *q, size_t n,
                         PathProgressCubic *out, size_t out_count,
                         PathProgressWork *w, size_t work_count)
{
    if (!s || !q || !out || !w || n < 4 || out_count < n-1 ||
        work_count < n || s[0] != 0.0 || s[n-1] != 1.0) return false;
    for (size_t i=0; i<n; ++i) {
        if (!isfinite(s[i]) || (i && s[i] <= s[i-1])) return false;
        for (size_t j=0; j<ROBOT_DOF; ++j)
            if (!isfinite(q[i].q[j])) return false;
    }
    const real_t first = (s[1]-s[0])/(s[2]-s[1]);
    const real_t last = (s[n-1]-s[n-2])/(s[n-2]-s[n-3]);
    if (!isfinite(first) || !isfinite(last)) return false;
    /* Factor the not-a-knot interior tridiagonal system once for all axes. */
    for (size_t i=1; i<n-1; ++i) {
        const real_t l=s[i]-s[i-1], r=s[i+1]-s[i];
        real_t lower=l, diag=2*(l+r), upper=r;
        if (i==1) { diag+=l*(1+first); upper-=l*first; }
        if (i==n-2) { diag+=r*(1+last); lower-=r*last; }
        const real_t scale=fabs(lower)+fabs(diag)+fabs(upper);
        const real_t mult=i==1 ? 0.0 : lower/w[i-1].diagonal;
        if (i!=1) diag-=mult*w[i-1].upper;
        if (!isfinite(scale) || !isfinite(mult) || !isfinite(diag) ||
            fabs(diag)<=32*DBL_EPSILON*scale) return false;
        w[i].diagonal=diag; w[i].upper=upper; w[i].multiplier=mult;
    }
    for (size_t j=0; j<ROBOT_DOF; ++j) {
        for (size_t i=1; i<n-1; ++i) {
            real_t rhs=6*((q[i+1].q[j]-q[i].q[j])/(s[i+1]-s[i])-
                         (q[i].q[j]-q[i-1].q[j])/(s[i]-s[i-1]));
            if (i!=1) rhs-=w[i].multiplier*w[i-1].curvature;
            if (!isfinite(rhs)) return false;
            w[i].curvature=rhs;
        }
        w[n-2].curvature/=w[n-2].diagonal;
        for (size_t i=n-3; i>0; --i)
            w[i].curvature=(w[i].curvature-w[i].upper*w[i+1].curvature)/w[i].diagonal;
        w[0].curvature=(1+first)*w[1].curvature-first*w[2].curvature;
        w[n-1].curvature=(1+last)*w[n-2].curvature-last*w[n-3].curvature;
        for (size_t i=0; i<n-1; ++i) {
            const real_t h=s[i+1]-s[i], m0=w[i].curvature, m1=w[i+1].curvature;
            const real_t a=q[i].q[j];
            const real_t b=(q[i+1].q[j]-a)/h-h*(2*m0+m1)/6;
            const real_t c=m0/2, d=(m1-m0)/(6*h);
            if (!isfinite(a)||!isfinite(b)||!isfinite(c)||!isfinite(d)) return false;
            out[i].a.q[j]=a; out[i].b.q[j]=b; out[i].c.q[j]=c; out[i].d.q[j]=d;
        }
    }
    return true;
}

bool path_progress_evaluate(const real_t *s, const PathProgressCubic *c,
                            size_t n, real_t progress, PathProgressSpatial *out)
{
    if (!s || !c || !out || n<4 || !isfinite(progress) || progress<0 || progress>1 ||
        s[0]!=0 || s[n-1]!=1) return false;
    size_t l=0, r=n-1;
    while (r-l>1) {
        const size_t m=l+(r-l)/2;
        if (progress<s[m]) r=m; else l=m;
    }
    if (!isfinite(s[l]) || !isfinite(s[r]) || s[r]<=s[l] ||
        progress<s[l] || progress>s[r]) return false;
    const real_t u=progress-s[l];
    PathProgressSpatial v={0}; v.interval=l;
    for (size_t j=0; j<ROBOT_DOF; ++j) {
        const real_t a=c[l].a.q[j], b=c[l].b.q[j], cc=c[l].c.q[j], d=c[l].d.q[j];
        v.q.q[j]=((d*u+cc)*u+b)*u+a;
        v.qs.q[j]=(3*d*u+2*cc)*u+b;
        v.qss.q[j]=6*d*u+2*cc;
        v.qsss.q[j]=6*d;
        if (!isfinite(v.q.q[j])||!isfinite(v.qs.q[j])||
            !isfinite(v.qss.q[j])||!isfinite(v.qsss.q[j])) return false;
    }
    *out=v;
    return true;
}

bool path_progress_chain_rule(const PathProgressSpatial *p, real_t sd,
                             real_t sdd, real_t sddd, JointVector *velocity,
                             JointVector *acceleration, JointVector *jerk)
{
    if (!p || !velocity || !acceleration || !jerk || !isfinite(sd) ||
        !isfinite(sdd) || isinf(sddd)) return false;
    JointVector v={0}, a={0}, j={0};
    for (size_t k=0; k<ROBOT_DOF; ++k) {
        const real_t qs=p->qs.q[k], qss=p->qss.q[k], qsss=p->qsss.q[k];
        if (!isfinite(qs)||!isfinite(qss)||!isfinite(qsss)) return false;
        v.q[k]=qs*sd;
        a.q[k]=qss*sd*sd+qs*sdd;
        j.q[k]=qsss*sd*sd*sd+3*qss*sd*sdd+qs*sddd;
        if (!isfinite(v.q[k])||!isfinite(a.q[k])||(!isnan(sddd)&&!isfinite(j.q[k]))) return false;
    }
    *velocity=v; *acceleration=a; *jerk=j;
    return true;
}
