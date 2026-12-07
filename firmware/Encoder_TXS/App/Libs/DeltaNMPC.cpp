#include "DeltaNMPC.h"
#include <cmath>
#include <cstring>
#include <limits>

namespace DeltaNMPC {
namespace {
struct Vec { float x,y,z; };
Vec operator+(Vec a, Vec b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
Vec operator-(Vec a, Vec b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
Vec operator*(Vec a, float k) { return {a.x*k,a.y*k,a.z*k}; }
float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec cross(Vec a, Vec b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
float sumAbs(Vec a) { return fabsf(a.x)+fabsf(a.y)+fabsf(a.z); }
float clip(float x,float lo,float hi) { return fmaxf(lo,fminf(hi,x)); }
// F-b, e1, La and Lr from RobotDelta_Geometry.m. ez is vertical to float precision.
constexpr Vec base[3]={{-0.0009670901f,0.00285620382f,0},{0.01723473693f,0.00765262593f,0},{-0.00199f,-0.05135640646f,0}};
constexpr Vec horizontal[3]={{-0.866025404f,0.5f,0},{0.866025404f,0.5f,0},{0,-1,0}};
constexpr float arm=0.1941648784f, rod=0.374235f, gravity=9.81f;
constexpr float qWeight=1e5f, vWeight=10, aWeight=1e-3f;
// Acceleration weight while a torque cap is set (NMPC_CMD v14). With aWeight the feedback asks for far more
// acceleration than the cap leaves, the scaled plan brakes too late and leaves the joint range within the
// horizon, so only holding still stays viable and the arm stalls behind the path (q4 0.8 s, cap 0.85 N*m:
// 21.7 deg). 10x makes the feedback gentle enough: 1.9 deg, with the full step viable on every frame.
constexpr float cappedWeight=10*aWeight;
constexpr float accLimit=2e4f*rad, torqueLimit=9.0f/1.1f, brakeAcc=4000*rad;
// Ball-joint tilt (sin^2) and |cos| of the arm-rod angle: Lim.tilt_rodend = 13 deg, Lim.gamma = [20 160] deg.
constexpr float tilt2Limit=0.05060298f, linkCosLimit=0.9396936f;

// The expensive, acceleration-independent part of model(): FK by sphere intersection, the
// Jacobian rows (dual vectors), workspace measures and the velocity terms of the platform
// acceleration. The torque is then affine in the joint acceleration (torque() below), so one
// state can be checked against two accelerations (both sides of a step boundary) cheaply.
struct Kinematics {
    Vec dual[3];
    float cosine[3], diagonal[3], quad[3], ds2[3];
    float tcp[3], tilt2[3], gammaCos[3];
};
bool kinematics(const State &x,Kinematics &k) {
    Vec center[3], link[3], tangent[3], s[3], dual[3];
    for(int i=0;i<3;++i) {
        const float sn=sinf(x.q[i]), cs=cosf(x.q[i]); k.cosine[i]=cs;
        link[i]=horizontal[i]*cs; link[i].z=-sn;
        tangent[i]=horizontal[i]*(-arm*sn); tangent[i].z=-arm*cs;
        center[i]=base[i]+link[i]*arm;
    }
    // Intersection of three equal-radius spheres, relative to centre 0.
    const Vec b=center[1]-center[0], c=center[2]-center[0], n=cross(b,c);
    const float n2=dot(n,n);
    if(!(n2>1e-14f)) return false;
    const Vec offset=(cross(c,n)*dot(b,b)+cross(n,b)*dot(c,c))*(0.5f/n2);
    const float height2=rod*rod-dot(offset,offset);
    if(!(height2>0)) return false;
    s[0]=offset+n*((n.z>0?-1.0f:1.0f)*sqrtf(height2/n2));
    s[1]=s[0]-b; s[2]=s[0]-c;
    const Vec tcp=center[0]+s[0]; k.tcp[0]=tcp.x; k.tcp[1]=tcp.y; k.tcp[2]=tcp.z;
    dual[0]=cross(s[1],s[2]); dual[1]=cross(s[2],s[0]); dual[2]=cross(s[0],s[1]);
    const float det=dot(s[0],dual[0]);
    const float norm=fmaxf(fabsf(s[0].x)+fabsf(s[1].x)+fabsf(s[2].x),
        fmaxf(fabsf(s[0].y)+fabsf(s[1].y)+fabsf(s[2].y),fabsf(s[0].z)+fabsf(s[1].z)+fabsf(s[2].z)));
    if(!(fabsf(det)>1e-5f*norm*fmaxf(sumAbs(dual[0]),fmaxf(sumAbs(dual[1]),sumAbs(dual[2]))))) return false;
    Vec speed{};
    for(int i=0;i<3;++i) {
        dual[i]=dual[i]*(1.0f/det); k.diagonal[i]=dot(s[i],tangent[i]);
        if(!(fabsf(k.diagonal[i])>1e-5f*arm*rod)) return false;
        speed=speed+dual[i]*(k.diagonal[i]*x.v[i]);
        const float tilt=(horizontal[i].y*s[i].x-horizontal[i].x*s[i].y)/rod;
        k.tilt2[i]=tilt*tilt; k.gammaCos[i]=dot(link[i],s[i])/rod;
        k.dual[i]=dual[i];
    }
    for(int i=0;i<3;++i) {
        const Vec ds=speed-tangent[i]*x.v[i];
        k.quad[i]=arm*dot(s[i],link[i])*x.v[i]*x.v[i]; k.ds2[i]=dot(ds,ds);
    }
    return true;
}
bool torque(const Kinematics &k,const float a[3],float out[3]) {
    Vec acc{};
    for(int i=0;i<3;++i) {
        const float rhs=k.diagonal[i]*a[i]-k.quad[i]-k.ds2[i];
        acc=acc+k.dual[i]*rhs;
    }
    acc.z+=gravity;
    for(int i=0;i<3;++i) {
        out[i]=(0.00488471f+0.0048f)*a[i]-gravity*0.0299603f*k.cosine[i]
            +0.32526f*k.diagonal[i]*dot(k.dual[i],acc);
        if(!std::isfinite(out[i])) return false;
    }
    return true;
}
bool stateOk(const State &x,const Limits &lim) {
    for(int i=0;i<3;++i)
        if(!(x.q[i]>=lim.lo[i] && x.q[i]<=lim.hi[i] && fabsf(x.v[i])<=lim.speed+1e-5f))
            return false;
    return true;
}
bool geometryOk(const Kinematics &k) {
    for(int i=0;i<3;++i)
        if(!(k.tilt2[i]<=tilt2Limit && fabsf(k.gammaCos[i])<=linkCosLimit)) return false;
    return true;
}
// The torque limit of a Limits: the motor limit, or the cap below it (NMPC_CMD v14).
float torqueBound(const Limits &lim) { return lim.torque>0?fminf(lim.torque,torqueLimit):torqueLimit; }
bool torqueSlack(const Kinematics &k,const float a[3],float bound,float &slackCost) {
    float t[3];
    if(!torque(k,a,t)) return false;
    for(int i=0;i<3;++i) {
        const float excess=fmaxf(0,fabsf(t[i])-bound);
        if(excess>0.05f) return false;
        slackCost+=1e6f*excess+0.5e4f*excess*excess;
    }
    return true;
}
// Torque cap (NMPC_CMD v14): scale a towards 0 so that the torque at this sample stays within bound. The
// torque is affine in a, tau(s a) = tau(0) + s (tau(a) - tau(0)), so per joint the largest s in [0, 1] has a
// closed form; the smallest over the joints scales all three (the direction is kept). a = 0 meets the speed
// bounds of the candidate, so does s a. A joint whose torque at a = 0 (gravity and speed terms alone) is
// beyond the bound gets s = 0; the check that follows then rejects the step. True if a was scaled.
bool torqueProject(const Kinematics &k,float a[3],float bound) {
    float full[3], rest[3];
    const float zero[3]{};
    if(!(torque(k,a,full) && torque(k,zero,rest))) return false;
    float s=1;
    for(int i=0;i<3;++i) {
        if(fabsf(full[i])<=bound) continue;
        const float change=full[i]-rest[i];
        s=fabsf(rest[i])>=bound?0:fminf(s,((change>0?bound:-bound)-rest[i])/change);
    }
    s=clip(s,0,1);
    if(s>=1) return false;
    for(int i=0;i<3;++i) a[i]*=s;
    return true;
}
bool sampleCost(const State &x,const float a[3],const Limits &lim,float &slackCost) {
    Kinematics k;
    return stateOk(x,lim) && kinematics(x,k) && geometryOk(k) && torqueSlack(k,a,torqueBound(lim),slackCost);
}
float tracking(const State &x,const Ref &r) {
    float cost=0;
    for(int i=0;i<3;++i) {
        const float q=x.q[i]-r.x.q[i], v=x.v[i]-r.x.v[i];
        cost+=0.5f*(qWeight*q*q+vWeight*v*v);
    }
    return cost;
}
// Arm angle of leg i on the lower CAD branch (the leg equation only, no FK check).
bool legAngle(int i,const Vec &p,float &q) {
    const Vec w=base[i]-p;
    const float a=2*arm*dot(w,horizontal[i]), b=-2*arm*w.z;
    const float k=(rod*rod-dot(w,w)-arm*arm)/sqrtf(a*a+b*b);
    if(!(fabsf(k)<=1)) return false;
    q=remainderf(atan2f(b,a)+acosf(k),360*rad);
    return true;
}
// Quintic blend 10r^3-15r^4+6r^5 on r clipped to [0, 1], with its first two derivatives in r.
void quintic(float r,float &h,float &hd,float &hdd) {
    r=clip(r,0,1);
    const float s=1-r;
    h=r*r*r*(10+r*(6*r-15)); hd=30*r*r*s*s; hdd=60*r*s*(1-2*r);
}
constexpr float twoPi=6.283185307f;
}

float torqueLimitDefault() { return torqueLimit; }

bool inverse(const float tcp[3],float q[3]) {
    const Vec p={tcp[0],tcp[1],tcp[2]};
    for(int i=0;i<3;++i)
        if(!legAngle(i,p,q[i])) return false;
    // Verify the lower assembly branch of FK as well as the individual leg equations.
    State x{}; memcpy(x.q,q,sizeof x.q);
    ModelOutput out; const float zero[3]{};
    if(!model(x,zero,out)) return false;
    const Vec error={out.tcp[0]-p.x,out.tcp[1]-p.y,out.tcp[2]-p.z};
    return dot(error,error)<1e-10f;
}

bool model(const State &x,const float a[3],ModelOutput &out) {
    Kinematics k;
    if(!kinematics(x,k)) return false;
    memcpy(out.tcp,k.tcp,sizeof out.tcp);
    memcpy(out.tilt2,k.tilt2,sizeof out.tilt2);
    memcpy(out.gammaCos,k.gammaCos,sizeof out.gammaCos);
    return torque(k,a,out.torque);
}

State advance(const State &x,const float a[3],float seconds) {
    State next=x;
    for(int i=0;i<3;++i) {
        next.q[i]+=seconds*(x.v[i]+0.5f*seconds*a[i]);
        next.v[i]+=seconds*a[i];
    }
    return next;
}

bool intervalAllowed(const State &x,const float a[3],const Limits &limits) {
    float slack=0;
    return sampleCost(x,a,limits,slack) && sampleCost(advance(x,a,dt/2),a,limits,slack)
        && sampleCost(advance(x,a,dt),a,limits,slack);
}

void reference(const float start[3],const float target[3],unsigned sample,Ref &ref) {
    constexpr float duration=2;
    const float r=fminf(sample*dt/duration,1.0f), r2=r*r, s=1-r;
    const float h=r2*r*(10+r*(6*r-15)), hd=30*r2*s*s/duration;
    const float hdd=60*r*s*(1-2*r)/(duration*duration);
    for(int i=0;i<3;++i) {
        const float span=target[i]-start[i];
        ref.x.q[i]=start[i]+span*h; ref.x.v[i]=span*hd; ref.a[i]=span*hdd;
    }
}

float pathDuration(Path path,unsigned cycles,const PickPlace *pick) {
    if(path==Path::Circle) return 2*pathRamp+cycles*pathPeriod;
    if(path==Path::PickPlace) return pathRamp+cycles*pathPeriod;
    if(path==Path::Draw) return DrawPath::duration;
    if(path==Path::Calib) return CalibPath::duration;
    if(path==Path::PickPlaceAB) return cycles*(pick?pick->period:pickDefault.period);
    return 0;
}

namespace {
// Half cycle from -> to of both pick-place paths, s = 0..1 over half [s]: cycloid progress (zero
// velocity and acceleration at both ends) and the lift bump of amplitude lift + |z_to - z_from|/2.
void pickHalf(const float from[3],const float to[3],float lift,float half,float s,PathPoint &out) {
    const float cyc=s-sinf(twoPi*s)/twoPi, cycd=1-cosf(twoPi*s), cycdd=twoPi*sinf(twoPi*s);
    const float u=s*(1-s), bump=64*u*u*u, bumpd=192*u*u*(1-2*s), bumpdd=384*u*((1-2*s)*(1-2*s)-u);
    const float h=lift+0.5f*fabsf(to[2]-from[2]);
    for(int i=0;i<3;++i) {
        const float d=to[i]-from[i];
        out.p[i]=from[i]+cyc*d; out.v[i]=cycd*d/half; out.a[i]=cycdd*d/(half*half);
    }
    out.p[2]+=h*bump; out.v[2]+=h*bumpd/half; out.a[2]+=h*bumpdd/(half*half);
}
// Pen segment tables (q3 DrawPath, q5 CalibPath; Traj.mode 5 and 7) around origin o: the segment holding
// t, progress b((t-t0)/duration) along its length (line) or angle (arc), at rest at both ends.
void segmentPoint(const DrawPath::Segment *segments,int count,float t,const float *o,PathPoint &out) {
    int k=0;
    while(k+1<count && t>=segments[k+1].t0) ++k;
    const DrawPath::Segment &g=segments[k];
    float h,hd,hdd;
    quintic((t-g.t0)/g.duration,h,hd,hdd); hd/=g.duration; hdd/=g.duration*g.duration;
    if(!g.arc) {
        for(int i=0;i<3;++i) {
            const float d=g.p1[i]-g.p0[i];
            out.p[i]=o[i]+g.p0[i]+h*d; out.v[i]=hd*d; out.a[i]=hdd*d;
        }
    } else {                               // angle phi along the arc: p = o + c + r(cos, sin)
        const float phi=g.phi0+h*g.sweep, w=hd*g.sweep, al=hdd*g.sweep, c=cosf(phi), s=sinf(phi);
        out.p[0]=o[0]+g.c[0]+g.r*c; out.p[1]=o[1]+g.c[1]+g.r*s; out.p[2]=o[2]+g.p0[2];
        out.v[0]=-g.r*w*s; out.v[1]=g.r*w*c;
        out.a[0]=-g.r*(al*s+w*w*c); out.a[1]=g.r*(al*c-w*w*s);
    }
}
}

// Same expressions as lib/RobotDelta_Traj.m, differentiated twice in time.
void pathPoint(Path path,unsigned cycles,float t,PathPoint &out,const float *origin,const PickPlace *pick) {
    out=PathPoint{};
    memcpy(out.p,pathCentre,sizeof out.p);
    const float total=pathDuration(path,cycles,pick);
    t=clip(t,0,total);
    if(path==Path::Circle) {
        // Radius factor: ramps in from the centre, holds, ramps back over the last pathRamp.
        float r=1,rd=0,rdd=0;
        if(t<pathRamp) {
            quintic(t/pathRamp,r,rd,rdd); rd/=pathRamp; rdd/=pathRamp*pathRamp;
        } else if(t>total-pathRamp) {
            quintic((total-t)/pathRamp,r,rd,rdd); rd=-rd/pathRamp; rdd/=pathRamp*pathRamp;
        }
        const float w=twoPi/pathPeriod, c=cosf(w*t), s=sinf(w*t);
        out.p[0]+=pathRadius*r*c; out.p[1]+=pathRadius*r*s;
        out.v[0]=pathRadius*(rd*c-r*w*s); out.v[1]=pathRadius*(rd*s+r*w*c);
        out.a[0]=pathRadius*(rdd*c-2*rd*w*s-r*w*w*c); out.a[1]=pathRadius*(rdd*s+2*rd*w*c-r*w*w*s);
    } else if(path==Path::PickPlace) {
        const float A[3]={pathCentre[0]-pickOffsetX,pathCentre[1],pathCentre[2]+pickOffsetZ};
        const float B[3]={pathCentre[0]+pickOffsetX,pathCentre[1],pathCentre[2]+pickOffsetZ};
        if(t<pathRamp) {                       // enter from the centre to A
            float h,hd,hdd;
            quintic(t/pathRamp,h,hd,hdd);
            for(int i=0;i<3;++i) {
                const float d=A[i]-pathCentre[i];
                out.p[i]+=h*d; out.v[i]=hd/pathRamp*d; out.a[i]=hdd/(pathRamp*pathRamp)*d;
            }
        } else if(t>=total) {                  // at rest at A after the last cycle
            memcpy(out.p,A,sizeof out.p);
        } else {                               // A -> B, B -> A: cycloid progress and lift
            const float half=pathPeriod/2;
            float s=fmodf(t-pathRamp,pathPeriod)/half;
            const float *from=A,*to=B;
            if(s>=1) { from=B; to=A; s-=1; }
            pickHalf(from,to,pickLift,half,s,out);
        }
    } else if(path==Path::PickPlaceAB) {       // q4: starts at A, A -> B -> A per period, rests at A
        const PickPlace &g=pick?*pick:pickDefault;
        if(t>=total) {
            memcpy(out.p,g.a,sizeof out.p);
        } else {
            const float half=g.period/2;
            float s=fmodf(t,g.period)/half;
            const float *from=g.a,*to=g.b;
            if(s>=1) { from=g.b; to=g.a; s-=1; }
            pickHalf(from,to,g.lift,half,s,out);
        }
    } else if(path==Path::Draw) {         // same table as Traj.mode 5
        segmentPoint(DrawPath::segments,DrawPath::count,t,origin?origin:DrawPath::defaultOrigin,out);
    } else if(path==Path::Calib) {        // same table as Traj.mode 7
        segmentPoint(CalibPath::segments,CalibPath::count,t,origin?origin:CalibPath::defaultOrigin,out);
    }
}

// Each leg keeps |B - A| = rod. With s = B - A, A' = dA/dq (tangent) and A'' = -arm*link:
// s.(v - A'w) = 0 gives w = s.v / s.A'; differentiating once more, with ds = v - A'w,
// |ds|^2 + s.(a + arm*link*w^2) - (s.A') alpha = 0. Exact rates, unlike sampled differences.
bool jointReference(const PathPoint &point,Ref &ref) {
    const Vec p={point.p[0],point.p[1],point.p[2]}, v={point.v[0],point.v[1],point.v[2]};
    const Vec acc={point.a[0],point.a[1],point.a[2]};
    for(int i=0;i<3;++i) {
        float q;
        if(!legAngle(i,p,q)) return false;
        const float sn=sinf(q), cs=cosf(q);
        Vec link=horizontal[i]*cs; link.z=-sn;
        Vec tangent=horizontal[i]*(-arm*sn); tangent.z=-arm*cs;
        const Vec s=p-(base[i]+link*arm);
        const float diagonal=dot(s,tangent);
        if(!(fabsf(diagonal)>1e-5f*arm*rod)) return false;
        const float w=dot(s,v)/diagonal;
        const Vec ds=v-tangent*w;
        ref.x.q[i]=q; ref.x.v[i]=w;
        ref.a[i]=(dot(ds,ds)+dot(s,acc)+arm*dot(s,link)*w*w)/diagonal;
    }
    return true;
}

bool referenceAllowed(const Ref &ref,const Limits &limits) {
    for(int i=0;i<3;++i)
        if(!(fabsf(ref.a[i])<=accLimit)) return false;
    return intervalAllowed(ref.x,ref.a,limits);
}

Limit referenceLimit(const Ref &ref,const Limits &lim,float margin,int &leg) {
    leg=0;
    for(int i=0;i<3;++i)
        if(!(fabsf(ref.a[i])<=accLimit)) { leg=i; return Limit::Acceleration; }
    const State states[3]={ref.x,advance(ref.x,ref.a,dt/2),advance(ref.x,ref.a,dt)};
    for(int n=0;n<3;++n) {
        const State &x=states[n];
        for(int i=0;i<3;++i) {
            leg=i;
            if(!(x.q[i]-margin>=lim.lo[i])) return Limit::Upper;
            if(!(x.q[i]+margin<=lim.hi[i])) return Limit::Lower;
            if(!(fabsf(x.v[i])<=lim.speed+1e-5f)) return Limit::Speed;
        }
        Kinematics k; float load[3];
        if(!(kinematics(x,k) && torque(k,ref.a,load))) return Limit::Model;
        float tilt[3], link[3], spread[3][3]{};   // |sin tilt|, |cos gamma|, |torque| and their spread
        for(int i=0;i<3;++i) { tilt[i]=sqrtf(k.tilt2[i]); link[i]=fabsf(k.gammaCos[i]); load[i]=fabsf(load[i]); }
        if(!n && margin>0) for(int j=0;j<3;++j) {
            State y=x; y.q[j]+=margin;
            Kinematics m; float u[3];
            if(!(kinematics(y,m) && torque(m,ref.a,u))) { leg=j; return Limit::Model; }
            for(int i=0;i<3;++i) {
                spread[0][i]+=fabsf(sqrtf(m.tilt2[i])-tilt[i]);
                spread[1][i]+=fabsf(fabsf(m.gammaCos[i])-link[i]);
                spread[2][i]+=fabsf(fabsf(u[i])-load[i]);
            }
        }
        for(int i=0;i<3;++i) {
            leg=i;
            const float worstTilt=tilt[i]+spread[0][i];
            if(!(worstTilt*worstTilt<=tilt2Limit)) return Limit::Tilt;
            if(!(link[i]+spread[1][i]<=linkCosLimit)) return Limit::Link;
            if(!(load[i]+spread[2][i]<=torqueBound(lim))) return Limit::Torque;
        }
    }
    return Limit::None;
}

void Solver::reset() {
    memset(warm,0,sizeof warm);
    // Discrete finite-horizon Riccati recursion. acados uses dt-scaled stages and unit terminal weight.
    auto riccati=[](float weight,Gain (&out)[horizon]) {
        float p00=qWeight,p01=0,p11=vWeight;
        constexpr float b0=dt*dt/2, b1=dt;
        for(int k=horizon-1;k>=0;--k) {
            const float pb0=p00*b0+p01*b1, pb1=p01*b0+p11*b1;
            const float h=dt*weight+b0*pb0+b1*pb1, lq=pb0, lv=pb1+dt*pb0;
            out[k]={lq/h,lv/h,1/h,p00,p01,p11};
            const float next11=dt*vWeight+p11+2*dt*p01+dt*dt*p00-lv*lv/h;
            p01+=dt*p00-lq*lv/h; p00+=dt*qWeight-lq*lq/h; p11=next11;
        }
    };
    riccati(aWeight,gains);
    riccati(cappedWeight,cappedGains);
}

Result Solver::solve(const State &measured,const Ref (&ref)[horizon+1],const Limits &lim,float first[3],
                     const Budget *budget) {
    memset(first,0,3*sizeof(float));
    stats_=SolveStats{};
    if(!(lim.speed>0 && std::isfinite(lim.speed))) return Result::Infeasible;
    // Torque cap (NMPC_CMD v14): project only below the motor limit, with the gentler gains and effort
    // weight, so the default plan is unchanged.
    const bool torqueCapped=lim.torque>0;
    const Gain *gain=torqueCapped?cappedGains:gains;
    const float effortWeight=torqueCapped?cappedWeight:aWeight;
    // Work in reference-error coordinates. The defect accounts for a nonconstant reference acceleration.
    float linear[3][2]{};
    for(int k=horizon-1;k>=0;--k) {
        const Gain &g=gain[k];
        const State predicted=advance(ref[k].x,ref[k].a,dt);
        for(int i=0;i<3;++i) {
            const float eq=predicted.q[i]-ref[k+1].x.q[i], ev=predicted.v[i]-ref[k+1].x.v[i];
            if(!std::isfinite(eq) || !std::isfinite(ev)) return Result::Infeasible;
            // K=P-dependent, so propagate P*defect using the next-stage Riccati matrix.
            const float p0=linear[i][0]+g.p00*eq+g.p01*ev;
            const float p1=linear[i][1]+g.p01*eq+g.p11*ev;
            const float d=(0.5f*dt*dt*p0+dt*p1);
            feed[k][i]=ref[k].a[i]-g.inverseH*d;
            linear[i][0]=p0-g.q*d; linear[i][1]=dt*p0+p1-g.v*d;
        }
    }
    // Every sample is checked once: the measured state starts every candidate, and the end of step k
    // is the start of step k+1, where only the torque with the next acceleration is new. A full plan
    // costs 1 + 2*horizon = 41 kinematics evaluations (60 before 27/11/2026).
    const float bound=torqueBound(lim);
    auto checked=[&](const State &s,const float a[3],Kinematics &k,float &slackCost) {
        if(!stateOk(s,lim)) return false;
        ++stats_.evaluations;
        return kinematics(s,k) && geometryOk(k) && torqueSlack(k,a,bound,slackCost);
    };
    if(!stateOk(measured,lim)) return Result::Infeasible;
    Kinematics k0;
    ++stats_.evaluations;
    if(!(kinematics(measured,k0) && geometryOk(k0))) return Result::Infeasible;
    float bestCost=std::numeric_limits<float>::infinity();
    Result selected=Result::Infeasible;
    // Feasible direct shooting. Full Riccati step, two backtracking steps towards
    // shifted prior inputs, then prior plan and a bounded braking trajectory.
    // If the full step is not viable, the prior plan and braking are tried first, so a
    // time-limited solve still holds a checked, safe fallback when the Budget expires.
    constexpr float blend[]={1.0f,0.5f,0.25f,0,0};
    int order[5]={0,1,2,3,4};
    for(int n=0;n<5;++n) {
        const int candidate=order[n];
        ++stats_.candidates;
        State x=measured;
        Kinematics kx=k0;
        float cost=0;
        bool viable=true, constrained=false, scaledFirst=false;
        for(int k=0;k<horizon && viable;++k) {
            if(budget && budget->expired()) { stats_.timedOut=true; break; }
            for(int i=0;i<3;++i) {
                const float optimal=feed[k][i]-gain[k].q*(x.q[i]-ref[k].x.q[i])-gain[k].v*(x.v[i]-ref[k].x.v[i]);
                const float raw=candidate==4?clip(-x.v[i]/dt,-brakeAcc,brakeAcc):
                    warm[k][i]+blend[candidate]*(optimal-warm[k][i]);
                const float lo=fmaxf(-accLimit,(-lim.speed-x.v[i])/dt);
                const float hi=fminf(accLimit,(lim.speed-x.v[i])/dt);
                if(!(lo<=hi && std::isfinite(raw))) { viable=false; break; }
                trial[k][i]=clip(raw,lo,hi); constrained|=(raw<lo || raw>hi);
            }
            if(!viable) break;
            // Torque cap: the step's acceleration scaled to keep the cap at its start (the kinematics there
            // are known); the middle and end samples are checked with the slack, as before.
            if(torqueCapped && torqueProject(kx,trial[k],bound)) { constrained=true; scaledFirst|=k==0; }
            const State mid=advance(x,trial[k],dt/2), next=advance(x,trial[k],dt);
            float slack=0,check=0;
            Kinematics km{}, kn{};
            // Start sample: state and geometry were checked as the previous end; torque uses trial[k].
            viable=torqueSlack(kx,trial[k],bound,slack) && checked(mid,trial[k],km,check) && checked(next,trial[k],kn,check);
            constrained|=slack>0;
            float effort=0;
            for(int i=0;i<3;++i) { const float e=trial[k][i]-ref[k].a[i]; effort+=e*e; }
            cost+=dt*(tracking(x,ref[k])+0.5f*effortWeight*effort+slack);
            x=next; kx=kn;
            if(cost>=bestCost) viable=false;
        }
        if(stats_.timedOut) break;   // a partially checked plan is never used
        cost+=tracking(x,ref[horizon]);
        if(viable && cost<bestCost) {
            bestCost=cost; memcpy(best,trial,sizeof best);
            selected=candidate==0?Result::Tracking:(candidate==4?Result::Braking:Result::Reduced);
            stats_.torqueScaled=scaledFirst;
            if(candidate==0 && !constrained) break;
        }
        if(n==0 && selected==Result::Infeasible) { order[1]=3; order[2]=4; order[3]=1; order[4]=2; }
    }
    if(selected!=Result::Infeasible) {
        memcpy(first,best[0],3*sizeof(float));
        memcpy(warm,best+1,sizeof warm-sizeof warm[0]);
        memcpy(warm[horizon-1],best[horizon-1],sizeof warm[0]);
    }
    return selected;
}
}
