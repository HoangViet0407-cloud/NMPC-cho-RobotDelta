#include "../App/Libs/DeltaNMPC.h"
#include "../App/Libs/ArmTravelLimits.h"
#include "path_table.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

#ifdef CAD_ORACLE
extern "C" int robotdelta_constr_h_fun(const double**,double**,int*,double*,int);
#endif
using namespace DeltaNMPC;

// q4 test pair of tools/export_path_table.m (path_table.h, mm -> m).
static PickPlace pickSpec() {
    PickPlace g{};
    for(int j=0;j<3;++j) {
        g.a[j]=static_cast<float>(pickSample.a[j]/1000); g.b[j]=static_cast<float>(pickSample.b[j]/1000);
    }
    g.lift=static_cast<float>(pickSample.lift/1000); g.period=static_cast<float>(pickSample.period);
    return g;
}

static uint32_t ticks=0;
static uint32_t tickNow() { return ++ticks; }   // one tick per Budget check (one horizon step)
constexpr unsigned onePlan=1+2*horizon, allPlans=1+2*horizon*5;

int main() {
    unsigned verified=0;
    for(int k=0;k<120;++k) {
        State x{}; float a[3];
        for(int j=0;j<3;++j) {
            x.q[j]=(30+18*sinf((k+1.0f)*(j+1)))*rad;
            x.v[j]=0.8f*cosf(k+2*j); a[j]=70*sinf(k-j);
        }
        ModelOutput m;
        assert(model(x,a,m));
        float q[3];
        assert(inverse(m.tcp,q));
        for(int j=0;j<3;++j) assert(fabsf(x.q[j]-q[j])<3e-5f);
#ifdef CAD_ORACLE
        double state[6],acc[3],h[9];
        for(int j=0;j<3;++j) { state[j]=x.q[j]; state[j+3]=x.v[j]; acc[j]=a[j]; }
        const double *args[]={state,acc,nullptr,nullptr}; double *out[]={h};
        assert(robotdelta_constr_h_fun(args,out,nullptr,nullptr,0)==0);
        for(int j=0;j<3;++j) {
            assert(fabs(h[j]-m.torque[j])<2e-4);
            assert(fabs(h[3+j]/(0.374235*0.374235)-m.tilt2[j])<2e-5);
            assert(fabs(h[6+j]-m.gammaCos[j])<2e-5);
        }
        ++verified;
#endif
    }
    float badPoint[]={0,0,2},unused[3];
    assert(!inverse(badPoint,unused));
    const float start[]={30*rad,30*rad,30*rad},goal[]={34*rad,27*rad,32*rad};
    Limits lim={{0,0,0},{70*rad,70*rad,70*rad},4};
    State x={{start[0],start[1],start[2]},{}};
    Solver solver; solver.reset();
    Ref ref[horizon+1]; float a[3];
    for(unsigned n=0;n<250;++n) {
        for(unsigned k=0;k<=horizon;++k) reference(start,goal,n+k,ref[k]);
        const Result r=solver.solve(x,ref,lim,a);
        assert(r!=Result::Infeasible);
        assert(intervalAllowed(x,a,lim));
        // Each sample is evaluated once: a single unconstrained plan costs 41 (was 60), five at most 201 (was 300).
        const SolveStats &st=solver.stats();
        assert(st.evaluations<=allPlans && !st.timedOut);
        if(r==Result::Tracking && st.candidates==1) assert(st.evaluations==onePlan);
        x=advance(x,a,dt);
    }
    for(int j=0;j<3;++j) {
        assert(fabsf(x.q[j]-goal[j])<1e-5f);
        assert(fabsf(x.v[j])<1e-4f);
    }
    // Force the tracking candidate outside the box. Warm start or brake remains feasible.
    for(auto &r:ref) for(float &q:r.x.q) q=2.0f;
    for(int j=0;j<3;++j) lim.hi[j]=x.q[j]+0.002f;
    auto reduced=solver.solve(x,ref,lim,a);
    assert(reduced==Result::Reduced || reduced==Result::Braking);
    assert(intervalAllowed(x,a,lim));
    x.q[0]+=0.1f; assert(solver.solve(x,ref,lim,a)==Result::Infeasible);
    x.q[0]=std::numeric_limits<float>::quiet_NaN();
    assert(solver.solve(x,ref,lim,a)==Result::Infeasible);

    // Time budget. At rest on the upper joint bound with the reference beyond it, the full step is
    // not viable; the prior plan (candidate 3) and braking are then checked before the partial steps.
    const State rest={{goal[0],goal[1],goal[2]},{}};
    Limits box={{0,0,0},{goal[0],goal[1],goal[2]},4};
    Ref up[horizon+1];
    for(auto &r:up) { r=Ref{}; for(int j=0;j<3;++j) r.x.q[j]=rest.q[j]+10*rad; }
    Solver timed;
    timed.reset();
    assert(timed.solve(rest,up,box,a)==Result::Reduced && !timed.stats().timedOut);   // no budget
    const float unlimited[3]={a[0],a[1],a[2]};
    assert(intervalAllowed(rest,a,box));
    ticks=0; Budget none{tickNow,0,0};                    // expires at the first step
    timed.reset();
    assert(timed.solve(rest,up,box,a,&none)==Result::Infeasible);
    assert(timed.stats().timedOut && timed.stats().candidates==1 && a[0]==0 && a[1]==0 && a[2]==0);
    ticks=0; Budget two{tickNow,0,21};                    // 1 step of candidate 0 + 20 of candidate 3
    timed.reset();
    assert(timed.solve(rest,up,box,a,&two)==Result::Reduced);
    assert(timed.stats().timedOut && timed.stats().candidates==3);   // stopped as braking started
    for(int j=0;j<3;++j) assert(a[j]==unlimited[j]);
    assert(intervalAllowed(rest,a,box));
    ticks=0; Budget ample{tickNow,0,1000};
    timed.reset();
    assert(timed.solve(rest,up,box,a,&ample)==Result::Reduced && !timed.stats().timedOut);
    for(int j=0;j<3;++j) assert(a[j]==unlimited[j]);

    // TCP paths of q1 (circle) and q2 (pick-place) against the simulation: lib/RobotDelta_Traj.m and
    // RobotDelta_IKd in double precision, exported by tools/export_path_table.m (Traj.cycles = 2);
    // mode 5 is the q3 drawing (Path::Draw) around Traj.draw_origin = DrawPath::defaultOrigin, mode 6
    // the q4 pick-place (Path::PickPlaceAB) between the points of pickSample, A and B at different z,
    // mode 7 the q5 calibration dots (Path::Calib) around Traj.calib_origin = CalibPath::defaultOrigin.
    unsigned tableSamples=0;
    const PickPlace spec=pickSpec();
    for(const PathSample &s:pathSamples) {
        PathPoint point; Ref ref;
        const Path p=s.mode==5?Path::Draw:s.mode==6?Path::PickPlaceAB:s.mode==7?Path::Calib:static_cast<Path>(s.mode);
        pathPoint(p,2,static_cast<float>(s.t),point,nullptr,&spec);
        assert(jointReference(point,ref));
        for(int j=0;j<3;++j) {
            assert(fabs(point.p[j]*1000-s.p[j])<1e-3);                     // mm
            assert(fabs(ref.x.q[j]/rad-s.q[j])<1e-3);                       // deg
            assert(fabs(ref.x.v[j]/rad-s.v[j])<1e-3*(1+fabs(s.v[j])));     // deg/s
            // deg/s^2. Elsewhere both agree within ~2e-4 deg/s^2; MATLAB's central difference is off
            // where it straddles a jerk step (segment joints t = 1, 2, 4, 5 s: ~h*jump/6, up to
            // 0.15 deg/s^2) and is one-sided at t = 0 and at the end (~0.01 deg/s^2).
            assert(fabs(ref.a[j]/rad-s.a[j])<0.2+2e-3*fabs(s.a[j]));
        }
        ++tableSamples;
    }
    assert(tableSamples>=70);
    // Both paths start at rest at the centre and end at rest (centre / A); the whole path, every
    // 10 ms as XX_nmpc checks it before a run, fits the calibrated travel with the model limits:
    // CTHT .. lower limit of params/RobotDelta_JointTravel.m (ArmTravelLimits.h, motor order mapped
    // to CAD legs as XX_nmpc does; 14..50 deg for all three arms since 30/11/2026).
    Limits robot{}; robot.speed=337.5f*rad;
    for(int i=0;i<3;++i) {
        const int j=ArmTravelLimits::motorToCad[i];
        robot.lo[j]=ArmTravelLimits::upperSwitch[i]*(rad/100);
        robot.hi[j]=ArmTravelLimits::lowerLimit[i]*(rad/100);
    }
    float reserve[3]={1e9f,1e9f,1e9f};
    for(Path p:{Path::Circle,Path::PickPlace}) {
        for(unsigned cycles:{1U,3U}) {
            const float total=pathDuration(p,cycles);
            PathPoint first,last;
            pathPoint(p,cycles,0,first); pathPoint(p,cycles,total+0.5f,last);
            const float endX=p==Path::Circle?pathCentre[0]:pathCentre[0]-pickOffsetX;
            const float endZ=p==Path::Circle?pathCentre[2]:pathCentre[2]+pickOffsetZ;
            for(int j=0;j<3;++j) {
                assert(first.p[j]==pathCentre[j] && first.v[j]==0 && first.a[j]==0);
                assert(last.v[j]==0 && last.a[j]==0);
            }
            assert(last.p[0]==endX && last.p[1]==pathCentre[1] && last.p[2]==endZ);
            const unsigned frames=static_cast<unsigned>(lroundf(total/dt));
            for(unsigned n=0;n<=frames;++n) {
                PathPoint point; Ref ref; float q[3];
                pathPoint(p,cycles,n*dt,point);
                assert(inverse(point.p,q) && jointReference(point,ref));
                for(int j=0;j<3;++j) {
                    assert(q[j]==ref.x.q[j]);
                    reserve[p==Path::PickPlace]=fminf(reserve[p==Path::PickPlace],
                        fminf(ref.x.q[j]-robot.lo[j],robot.hi[j]-ref.x.q[j])/rad);
                }
                assert(referenceAllowed(ref,robot));
            }
        }
    }
    // q4 between the pickSample points (B 30 mm above A, lift 30 mm, 2.4 s per A-B-A): starts and ends at
    // rest at A, reaches B at rest at each half cycle, tops about lift above the higher point (exactly at
    // mid way, a little higher just after it), and fits the calibrated travel with the model limits.
    // With the q2 points (pickDefault) it is the q2 path without the 1 s entry from the centre.
    float reserveQ4=1e9f;
    {
        for(unsigned cycles:{1U,3U}) {
            const float total=pathDuration(Path::PickPlaceAB,cycles,&spec);
            assert(fabsf(total-cycles*spec.period)<1e-6f);
            PathPoint first,last,atB;
            pathPoint(Path::PickPlaceAB,cycles,0,first,nullptr,&spec);
            pathPoint(Path::PickPlaceAB,cycles,total+0.5f,last,nullptr,&spec);
            pathPoint(Path::PickPlaceAB,cycles,spec.period/2,atB,nullptr,&spec);
            for(int j=0;j<3;++j) {
                assert(first.p[j]==spec.a[j] && first.v[j]==0 && first.a[j]==0);
                assert(last.p[j]==spec.a[j] && last.v[j]==0 && last.a[j]==0);
                assert(fabsf(atB.p[j]-spec.b[j])<1e-6f && fabsf(atB.v[j])<1e-6f && fabsf(atB.a[j])<1e-4f);
            }
            const float higher=fmaxf(spec.a[2],spec.b[2]);
            PathPoint mid;
            pathPoint(Path::PickPlaceAB,cycles,spec.period/4,mid,nullptr,&spec);
            assert(fabsf(mid.p[2]-(higher+spec.lift))<1e-6f);
            float top=-1;
            const unsigned frames=static_cast<unsigned>(lroundf(total/dt));
            for(unsigned n=0;n<=frames;++n) {
                PathPoint point; Ref ref; float q[3];
                pathPoint(Path::PickPlaceAB,cycles,n*dt,point,nullptr,&spec);
                assert(inverse(point.p,q) && jointReference(point,ref));
                top=fmaxf(top,point.p[2]);
                for(int j=0;j<3;++j) {
                    assert(q[j]==ref.x.q[j]);
                    reserveQ4=fminf(reserveQ4,fminf(ref.x.q[j]-robot.lo[j],robot.hi[j]-ref.x.q[j])/rad);
                }
                assert(referenceAllowed(ref,robot));
            }
            assert(top>=higher+spec.lift-1e-6f && top<higher+spec.lift+0.003f);
        }
        for(float t=0;t<=6.5f;t+=0.0137f) {
            PathPoint q4,q2;
            pathPoint(Path::PickPlaceAB,3,t,q4);
            pathPoint(Path::PickPlace,3,t+pathRamp,q2);
            for(int j=0;j<3;++j)
                assert(fabsf(q4.p[j]-q2.p[j])<2e-6f && fabsf(q4.v[j]-q2.v[j])<2e-5f && fabsf(q4.a[j]-q2.a[j])<2e-3f);
        }
    }
    // q3 drawing around DrawPath::defaultOrigin: starts and ends at rest above the centre (pen up),
    // position continuous and at rest at every segment joint (corners are not cut), and the whole
    // path, every 10 ms, within the calibrated travel and the model limits.
    {
        const float total=pathDuration(Path::Draw,1);
        assert(fabsf(total-DrawPath::duration)<1e-6f && total>30 && total<45);
        PathPoint first,last;
        pathPoint(Path::Draw,1,0,first); pathPoint(Path::Draw,1,total+0.5f,last);
        for(int j=0;j<3;++j) {
            const float above=DrawPath::defaultOrigin[j]+(j==2?DrawPath::lift:0);
            assert(fabsf(first.p[j]-above)<1e-6f && fabsf(last.p[j]-above)<1e-6f);
            // At the end (total - t0)/duration is 1 within float resolution at ~37 s (~5e-6): rest
            // within rounding, ~1e-5 m/s^2 left in the acceleration.
            if(!(first.v[j]==0 && first.a[j]==0 && fabsf(last.v[j])<1e-7f && fabsf(last.a[j])<1e-4f))
                fprintf(stderr,"axis %d first v %g a %g last v %g a %g\n",j,first.v[j],first.a[j],last.v[j],last.a[j]);
            assert(first.v[j]==0 && first.a[j]==0 && fabsf(last.v[j])<1e-7f && fabsf(last.a[j])<1e-4f);
        }
        for(int k=1;k<DrawPath::count;++k) {
            const float t0=DrawPath::segments[k].t0;
            PathPoint before,after;
            pathPoint(Path::Draw,1,t0-1e-4f,before); pathPoint(Path::Draw,1,t0,after);
            for(int j=0;j<3;++j) {
                assert(fabsf(before.p[j]-after.p[j])<1e-6f);          // m
                assert(after.v[j]==0 && fabsf(before.v[j])<1e-5f);     // m/s: stops at the joint
            }
        }
        const unsigned frames=static_cast<unsigned>(lroundf(total/dt));
        for(unsigned n=0;n<=frames;++n) {
            PathPoint point; Ref ref; float q[3];
            pathPoint(Path::Draw,1,n*dt,point);
            assert(inverse(point.p,q) && jointReference(point,ref));
            for(int j=0;j<3;++j) {
                assert(q[j]==ref.x.q[j]);
                reserve[2]=fminf(reserve[2],fminf(ref.x.q[j]-robot.lo[j],robot.hi[j]-ref.x.q[j])/rad);
            }
            assert(referenceAllowed(ref,robot));
        }
    }
    // q5 calibration dots around CalibPath::defaultOrigin: starts and ends at rest above the centre (pen up);
    // the pen touches the paper only in the dwell segments, at rest on each of the side x side dots step apart;
    // the whole path, every 10 ms, within the calibrated travel and the model limits.
    float reserveCal=1e9f;
    {
        const float total=pathDuration(Path::Calib,1);
        assert(fabsf(total-CalibPath::duration)<1e-6f && total>40 && total<70);
        PathPoint first,last;
        pathPoint(Path::Calib,1,0,first); pathPoint(Path::Calib,1,total+0.5f,last);
        for(int j=0;j<3;++j) {
            const float above=CalibPath::defaultOrigin[j]+(j==2?CalibPath::lift:0);
            assert(fabsf(first.p[j]-above)<1e-6f && fabsf(last.p[j]-above)<1e-6f && first.v[j]==0 && first.a[j]==0);
        }
        int dots=0;
        float minX=1e9f,maxX=-1e9f,minY=1e9f,maxY=-1e9f;
        for(int k=0;k<CalibPath::count;++k) {
            const DrawPath::Segment &g=CalibPath::segments[k];
            if(g.p0[2]!=0 || g.p1[2]!=0) continue;            // pen up somewhere in the segment
            assert(!g.arc && g.p0[0]==g.p1[0] && g.p0[1]==g.p1[1] && fabsf(g.duration-CalibPath::dwell)<1e-6f);
            PathPoint mid;
            pathPoint(Path::Calib,1,g.t0+g.duration/2,mid);
            for(int j=0;j<3;++j) assert(fabsf(mid.p[j]-(CalibPath::defaultOrigin[j]+g.p0[j]))<1e-6f && mid.v[j]==0);
            ++dots; minX=fminf(minX,g.p0[0]); maxX=fmaxf(maxX,g.p0[0]); minY=fminf(minY,g.p0[1]); maxY=fmaxf(maxY,g.p0[1]);
        }
        const float half=(CalibPath::side-1)/2.0f*CalibPath::step;
        assert(dots==CalibPath::side*CalibPath::side);
        assert(fabsf(minX+half)<1e-6f && fabsf(maxX-half)<1e-6f && fabsf(minY+half)<1e-6f && fabsf(maxY-half)<1e-6f);
        const unsigned frames=static_cast<unsigned>(lroundf(total/dt));
        for(unsigned n=0;n<=frames;++n) {
            PathPoint point; Ref ref; float q[3];
            pathPoint(Path::Calib,1,n*dt,point);
            assert(inverse(point.p,q) && jointReference(point,ref));
            for(int j=0;j<3;++j) {
                assert(q[j]==ref.x.q[j]);
                reserveCal=fminf(reserveCal,fminf(ref.x.q[j]-robot.lo[j],robot.hi[j]-ref.x.q[j])/rad);
            }
            assert(referenceAllowed(ref,robot));
        }
    }
    // Check before a move (NMPC_CMD v12): referenceLimit keeps every limit with each joint off its reference
    // by up to a margin (XX_nmpc checkMargin = 0.5 deg). Without a margin it agrees with referenceAllowed; with
    // one, all 8 corners of the joint box around every passing sample keep the plain limits (the first-order
    // worst case is not optimistic on these paths). Every path keeps 0.5 deg; the q5 grid around (0, -16, -420) mm
    // run on 04/12/2026 passes the plain check but not the margin (ball-joint tilt 12.99 deg planned near the
    // 21st dot, M3 rods = CAD leg 0); a joint 0.4 deg off its CTHT fails as Upper.
    constexpr float margin=0.5f*rad;
    const float centre16[3]={0,-0.016f,-0.42f};
    struct MarginCase { Path p; unsigned cycles; const float *origin; const PickPlace *pick; };
    const MarginCase marginCases[]={{Path::Circle,3,nullptr,nullptr},{Path::PickPlace,3,nullptr,nullptr},
        {Path::Draw,1,nullptr,nullptr},{Path::PickPlaceAB,1,nullptr,&spec},{Path::Calib,1,nullptr,nullptr},
        {Path::Calib,1,centre16,nullptr}};
    float tolerated[6]{};
    for(int c=0;c<6;++c) {
        const MarginCase &k=marginCases[c];
        const unsigned frames=static_cast<unsigned>(lroundf(pathDuration(k.p,k.cycles,k.pick)/dt));
        auto sampleRef=[&](unsigned n,Ref &ref) {
            PathPoint point;
            pathPoint(k.p,k.cycles,n*dt,point,k.origin,k.pick);
            assert(jointReference(point,ref));
        };
        auto firstHit=[&](float m,unsigned &at,int &leg) {
            for(unsigned n=0;n<=frames;++n) {
                Ref ref; sampleRef(n,ref);
                const Limit hit=referenceLimit(ref,robot,m,leg);
                if(hit!=Limit::None) { at=n; return hit; }
            }
            return Limit::None;
        };
        for(unsigned n=0;n<=frames;++n) {
            Ref ref; int leg=0; sampleRef(n,ref);
            assert(referenceAllowed(ref,robot) && referenceLimit(ref,robot,0,leg)==Limit::None);
            if(referenceLimit(ref,robot,margin,leg)!=Limit::None) continue;
            for(int corner=0;corner<8;++corner) {
                State x=ref.x;
                for(int j=0;j<3;++j) x.q[j]+=(corner>>j&1)?margin:-margin;
                ModelOutput out;
                assert(model(x,ref.a,out));
                for(int j=0;j<3;++j) {
                    assert(x.q[j]>=robot.lo[j] && x.q[j]<=robot.hi[j]);
                    assert(out.tilt2[j]<=0.05060298f && fabsf(out.gammaCos[j])<=0.9396936f && fabsf(out.torque[j])<=9.0f/1.1f);
                }
            }
        }
        unsigned at=0; int leg=0;
        const Limit hit=firstHit(margin,at,leg);
        if(c<5) assert(hit==Limit::None);
        else assert(hit==Limit::Tilt && leg==0 && at*dt>36.5f && at*dt<39.5f);
        float lo=0,hi=5*rad;                                  // largest margin the path keeps (0.003 deg steps)
        for(int i=0;i<11;++i) { const float m=0.5f*(lo+hi); if(firstHit(m,at,leg)==Limit::None) lo=m; else hi=m; }
        tolerated[c]=lo/rad;
    }
    assert(tolerated[4]>0.8f && tolerated[5]<0.01f);
    {
        Ref rest{}; int leg=0;
        for(int j=0;j<3;++j) rest.x.q[j]=robot.lo[j]+1*rad;
        assert(referenceLimit(rest,robot,margin,leg)==Limit::None);
        rest.x.q[1]=robot.lo[1]+0.4f*rad;
        assert(referenceLimit(rest,robot,margin,leg)==Limit::Upper && leg==1);
        assert(referenceLimit(rest,robot,0,leg)==Limit::None);
    }
    // Torque cap (NMPC_CMD v14). The fast level q4 pair run on the robot, 0.8 s per A-B-A, peaks at 1.04 N*m of
    // model torque. From that frame on the reference, the plain solver tracks (no limit active, no scaling; its
    // first step is the reference acceleration plus the defect term, 1.037 N*m); with a 0.85 N*m cap the first
    // step is scaled so that the torque at its start meets the cap, in the same direction within 1 % (the capped
    // gains change only the defect term on the reference). The checks see the cap too.
    float plainTorque=0, cappedTorque=0;
    {
        assert(torqueLimitDefault()==9.0f/1.1f);
        const PickPlace fast{{-0.05f,0.02f,-0.43f},{0.05f,-0.02f,-0.43f},0.04f,0.8f};
        const unsigned frames=static_cast<unsigned>(lroundf(pathDuration(Path::PickPlaceAB,2,&fast)/dt));
        unsigned peak=0; float most=0;
        for(unsigned n=0;n+horizon<=frames;++n) {
            PathPoint point; Ref ref; ModelOutput out;
            pathPoint(Path::PickPlaceAB,2,n*dt,point,nullptr,&fast);
            assert(jointReference(point,ref) && model(ref.x,ref.a,out));
            for(int j=0;j<3;++j) if(fabsf(out.torque[j])>most) { most=fabsf(out.torque[j]); peak=n; }
        }
        assert(most>1.0f && most<1.1f);
        Ref refs[horizon+1];
        for(int k=0;k<=horizon;++k) {
            PathPoint point;
            pathPoint(Path::PickPlaceAB,2,(peak+k)*dt,point,nullptr,&fast);
            assert(jointReference(point,refs[k]));
        }
        Limits capped=robot; capped.torque=0.85f;
        int leg=0;
        assert(referenceLimit(refs[0],robot,0,leg)==Limit::None && referenceLimit(refs[0],capped,0,leg)==Limit::Torque);
        Solver plain, limited; plain.reset(); limited.reset();
        float a[3], b[3];
        const Result r0=plain.solve(refs[0].x,refs,robot,a), r1=limited.solve(refs[0].x,refs,capped,b);
        ModelOutput m0, m1;
        assert(model(refs[0].x,a,m0) && model(refs[0].x,b,m1));
        for(int j=0;j<3;++j) { plainTorque=fmaxf(plainTorque,fabsf(m0.torque[j])); cappedTorque=fmaxf(cappedTorque,fabsf(m1.torque[j])); }
        assert(r0==Result::Tracking && !plain.stats().torqueScaled && plainTorque>1.0f && plainTorque<most+1e-3f);
        for(int j=0;j<3;++j) assert(fabsf(a[j]-refs[0].a[j])<=0.15f*fabsf(refs[0].a[j]));
        assert(r1==Result::Tracking && limited.stats().torqueScaled && cappedTorque<=0.85f+1e-4f && cappedTorque>0.84f);
        int big=0;
        for(int j=1;j<3;++j) if(fabsf(a[j])>fabsf(a[big])) big=j;
        const float s=b[big]/a[big];
        assert(s>0.6f && s<0.8f);
        for(int j=0;j<3;++j) assert(fabsf(b[j]-s*a[j])<=1e-2f*fabsf(a[j])+1e-3f);
    }
    printf("PASS torque cap: the plain first step at the q4 0.8 s peak has %.3f N*m, with a 0.85 N*m cap %.3f N*m\n",
           plainTorque,cappedTorque);
    printf("PASS FK/IK, closed loop, constrained and invalid states, 41 evaluations per plan, time budget;"
           " %u CasADi oracle poses; paths match the simulation at %u samples, joint reserve circle %.2f deg,"
           " pick-place %.2f deg, UET drawing %.2f deg, q4 test pair %.2f deg, calibration dots %.2f deg;"
           " joint margin kept (check before a move needs 0.5): circle %.2f, pick-place %.2f, UET %.2f, q4 %.2f,"
           " dots %.2f, dots around (0,-16,-420) %.3f deg\n",verified,
           tableSamples,reserve[0],reserve[1],reserve[2],reserveQ4,reserveCal,
           tolerated[0],tolerated[1],tolerated[2],tolerated[3],tolerated[4],tolerated[5]);
}
