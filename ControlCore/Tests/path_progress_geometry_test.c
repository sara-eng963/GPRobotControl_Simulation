#include "path_progress_geometry.h"
#include "math3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
static bool near(real_t a,real_t b) { return isfinite(a) && fabs(a-b)<1e-10; }
static bool same(Vec3 a,Vec3 b) { return vec3_norm(vec3_sub(a,b))<1e-10; }

int main(void)
{
    const Quat identity={1,0,0,0}, end_q={0,0,0,1};
    const Vec3 a={{1,0,0}}, b={{0,1,0}}, c={{-1,0,0}};
    PathProgressGeometry g;
    PathProgressGeometrySample p,lo,hi;
    CHECK(path_progress_geometry_line(a,b,identity,end_q,&g));
    CHECK(near(g.length,sqrt(2.0)));
    CHECK(path_progress_geometry_evaluate(&g,.5,&p));
    CHECK(same(p.pose.p,(Vec3){{.5,.5,0}}));
    CHECK(same(p.ps,(Vec3){{-1,1,0}}));
    CHECK(near(vec3_norm(p.pss),0) && near(vec3_norm(p.psss),0));
    CHECK(near(p.pose.R.m[0][0],0) && near(p.pose.R.m[1][0],1));
    puts("Exact line length, derivatives and SLERP: PASS");

    CHECK(path_progress_geometry_arc(a,b,c,identity,end_q,&g));
    CHECK(near(g.length,ROBOT_PI));
    CHECK(path_progress_geometry_evaluate(&g,.5,&p));
    CHECK(same(p.pose.p,b));
    CHECK(same(p.ps,(Vec3){{-ROBOT_PI,0,0}}));
    CHECK(same(p.pss,(Vec3){{0,-ROBOT_PI*ROBOT_PI,0}}));
    CHECK(same(p.psss,(Vec3){{ROBOT_PI*ROBOT_PI*ROBOT_PI,0,0}}));
    CHECK(near(p.pose.R.m[1][0],1));
    CHECK(path_progress_geometry_evaluate(&g,1,&p) && same(p.pose.p,c));
    CHECK(near(p.pose.R.m[0][0],-1));

    /* Via point selects the long arc, rather than the shortest endpoint arc. */
    const Vec3 via={{-1,0,0}}, end={{0,1,0}};
    CHECK(path_progress_geometry_arc(a,via,end,identity,identity,&g));
    CHECK(near(g.length,1.5*ROBOT_PI));
    CHECK(path_progress_geometry_evaluate(&g,2.0/3.0,&p) && same(p.pose.p,via));
    puts("Exact short and major arc geometry: PASS");

    /* Test both signed sweeps on a translated, tilted circle. */
    const Vec3 center={{.3,-.4,.5}}, u={{0,.6,.8}}, v={{1,0,0}};
    const real_t radius=.2;
    Vec3 p1=vec3_add(center,vec3_scale(u,radius));
    Vec3 p2=vec3_add(center,vec3_scale(v,radius));
    Vec3 p3=vec3_sub(center,vec3_scale(u,radius));
    for (int direction=-1;direction<=1;direction+=2) {
        CHECK(path_progress_geometry_full_circle(p1,p2,p3,direction,identity,identity,&g));
        CHECK(near(g.length,2*ROBOT_PI*radius));
        CHECK(path_progress_geometry_evaluate(&g,.25,&p));
        CHECK(same(p.pose.p,vec3_add(center,vec3_scale(v,direction*radius))));
        CHECK(near(vec3_norm(p.ps),g.length));
        CHECK(path_progress_geometry_evaluate(&g,1,&p) && same(p.pose.p,p1));
        CHECK(rotation_error(mat3_identity(),p.pose.R)<1e-10);

        const real_t s=.37, h=1e-5;
        CHECK(path_progress_geometry_evaluate(&g,s-h,&lo));
        CHECK(path_progress_geometry_evaluate(&g,s+h,&hi));
        CHECK(path_progress_geometry_evaluate(&g,s,&p));
        CHECK(vec3_norm(vec3_sub(vec3_scale(vec3_sub(hi.pose.p,lo.pose.p),.5/h),p.ps))<1e-7);
        CHECK(vec3_norm(vec3_sub(vec3_scale(vec3_sub(hi.ps,lo.ps),.5/h),p.pss))<1e-6);
        CHECK(vec3_norm(vec3_sub(vec3_scale(vec3_sub(hi.pss,lo.pss),.5/h),p.psss))<1e-5);
    }
    puts("Signed full circles, constant arc speed and derivatives: PASS");

    CHECK(!path_progress_geometry_line(a,a,identity,identity,&g));
    CHECK(!path_progress_geometry_line(a,b,(Quat){0,0,0,0},identity,&g));
    CHECK(!path_progress_geometry_arc(a,a,c,identity,identity,&g));
    CHECK(!path_progress_geometry_full_circle(a,b,c,0,identity,identity,&g));
    CHECK(!path_progress_geometry_line((Vec3){{NAN,0,0}},b,identity,identity,&g));
    CHECK(!path_progress_geometry_evaluate(&g,-.01,&p));
    CHECK(!path_progress_geometry_evaluate(&g,1.01,&p));
    CHECK(!path_progress_geometry_evaluate(&g,NAN,&p));
    puts("Invalid geometry and progress rejection: PASS");
    puts("V03.2 EXACT GEOMETRY: PASS");
    return EXIT_SUCCESS;
}
