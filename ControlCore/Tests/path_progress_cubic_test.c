#include "path_progress_cubic.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); return EXIT_FAILURE; } } while (0)
static int near(double a,double b) { return isfinite(a) && fabs(a-b)<=1e-10*(1+fabs(b)); }
int main(void)
{
    const real_t s[]={0,.13,.41,.72,1};
    const double y[]={0,.2,-.1,.5,.3};
    /* Independent SciPy CubicSpline(not-a-knot) reference, not MATLAB output. */
    const double expected[][5]={
        {.07,.17117417131453955,1.279236585417177,-29.714803350083194,154.39665529387776},
        {.13,.2,-.22573763605883504,-20.451004032450534,154.39665529387793},
        {.3,-.0074672784891084143,-1.4713766525788894,5.7964273675087128,154.39665529387793},
        {.72,.5,2.0748821534286983,-10.041014088198706,-105.87443076785155},
        {.9,.60790441268199491,-1.4476661608862653,-29.098411626411995,-105.87443076785155},
        {1,.29999999999999993,-4.8868794773667208,-39.685854703197144,-105.87443076785155}
    };
    JointVector q[5]={0}; PathProgressCubic c[4]; PathProgressWork w[5];
    PathProgressSpatial p;
    for(size_t i=0;i<5;++i) for(size_t j=0;j<ROBOT_DOF;++j)
        q[i].q[j]=(j+1)*y[i]+.1*j;
    CHECK(path_progress_build(s,q,5,c,4,w,5));
    for(size_t i=0;i<sizeof expected/sizeof expected[0];++i) {
        CHECK(path_progress_evaluate(s,c,5,expected[i][0],&p));
        for(size_t j=0;j<ROBOT_DOF;++j) {
            CHECK(near(p.q.q[j],(j+1)*expected[i][1]+.1*j));
            CHECK(near(p.qs.q[j],(j+1)*expected[i][2]));
            CHECK(near(p.qss.q[j],(j+1)*expected[i][3]));
            CHECK(near(p.qsss.q[j],(j+1)*expected[i][4]));
        }
    }
    puts("Independent nonuniform spline reference: PASS");
    for(size_t i=1;i<4;++i) {
        CHECK(path_progress_evaluate(s,c,5,s[i],&p) && p.interval==i);
        for(size_t j=0;j<ROBOT_DOF;++j) {
            double h=s[i]-s[i-1],a=c[i-1].a.q[j],b=c[i-1].b.q[j],cc=c[i-1].c.q[j],d=c[i-1].d.q[j];
            CHECK(near(((d*h+cc)*h+b)*h+a,p.q.q[j]));
            CHECK(near((3*d*h+2*cc)*h+b,p.qs.q[j]));
            CHECK(near(6*d*h+2*cc,p.qss.q[j]));
        }
    }
    CHECK(path_progress_evaluate(s,c,5,1,&p)&&p.interval==3);
    for(size_t j=0;j<ROBOT_DOF;++j) {
        CHECK(near(c[0].d.q[j],c[1].d.q[j]));
        CHECK(near(c[2].d.q[j],c[3].d.q[j]));
    }
    puts("C2 continuity and not-a-knot endpoints: PASS");
    /* Four nodes: reproduce a global cubic exactly. */
    const double s4[]={0,.2,.65,1};
    for(size_t i=0;i<4;++i) for(size_t j=0;j<ROBOT_DOF;++j) {
        double x=s4[i]; q[i].q[j]=j+2*x-3*x*x+4*x*x*x;
    }
    CHECK(path_progress_build(s4,q,4,c,4,w,5));
    for(size_t i=0;i<=100;++i) {
        double x=i/100.0;
        CHECK(path_progress_evaluate(s4,c,4,x,&p));
        for(size_t j=0;j<ROBOT_DOF;++j) {
            CHECK(near(p.q.q[j],j+2*x-3*x*x+4*x*x*x));
            CHECK(near(p.qs.q[j],2-6*x+12*x*x));
            CHECK(near(p.qss.q[j],-6+24*x)); CHECK(near(p.qsss.q[j],24));
        }
    }
    puts("Global cubic and analytical spatial derivatives: PASS");
    JointVector v,a,j;
    CHECK(path_progress_evaluate(s4,c,4,.5,&p));
    CHECK(path_progress_chain_rule(&p,.2,.3,.4,&v,&a,&j));
    for(size_t k=0;k<ROBOT_DOF;++k) {
        CHECK(near(v.q[k],.4)); CHECK(near(a.q[k],.84)); CHECK(near(j.q[k],2.072));
    }
    CHECK(path_progress_chain_rule(&p,0,0,0,&v,&a,&j));
    for(size_t k=0;k<ROBOT_DOF;++k) CHECK(v.q[k]==0 && a.q[k]==0 && j.q[k]==0);
    CHECK(path_progress_chain_rule(&p,.2,.3,NAN,&v,&a,&j) && isnan(j.q[0]));
    puts("Time chain rule and endpoint rest: PASS");
    const real_t bad[]={0,.2,.2,1};
    CHECK(!path_progress_build(bad,q,4,c,4,w,5));
    CHECK(!path_progress_build(s4,q,4,c,2,w,5));
    CHECK(!path_progress_build(s4,q,4,c,4,w,3));
    q[0].q[0]=NAN; CHECK(!path_progress_build(s4,q,4,c,4,w,5));
    CHECK(!path_progress_evaluate(s4,c,4,-.1,&p));
    CHECK(!path_progress_evaluate(s4,c,4,1.1,&p));
    CHECK(!path_progress_evaluate(s4,c,4,NAN,&p));
    CHECK(!path_progress_chain_rule(&p,INFINITY,0,0,&v,&a,&j));
    puts("Invalid input and insufficient workspace: PASS");
    puts("V02 CUBIC CORE: PASS");
    return EXIT_SUCCESS;
}
