#pragma once

// Loaded extension mode, one per side. Hip and ankle rotate half as fast
// as the knee in this transmission; q is its fold, not the anatomical
// knee angle. The articulated solver resolves the remaining freedoms.
typedef struct {
    double preload,transfer,bias,burst,inhibit,shear;
    double kneeLimit,ankleLimit,hipGain,kneeGain,ankleGain;
} Motor;
typedef struct {
    double fold,rate,hip,knee,ankle,off;
    double peakHip,peakKnee,peakAnkle,peakSpeed,travel,impulse;
    V half;
} Leg;
_Static_assert(sizeof(Motor)==11*sizeof(double) && sizeof(Leg)==15*sizeof(double),"motor packet");
static Motor motors[2];
static Leg legs[2];
EXPORT(motors) Motor *motorControls(void) { return motors; }
EXPORT(legs) Leg *motorStates(void) { return legs; }

static double smooth(double u) {
    u=clamp(u,0,1);
    return u*u*(3-2*u);
}
static double recruit(double current,double target,double cap,double response) {
    return current+clamp((target-current)*response,-.6*cap-current,cap-current);
}

// An along-track effort consumes actual grip on the curved, rotating
// laminate. Preserve the vertical component used by the transmission.
static V traction(Axes a,V pad,double forward,double sideways,double effort) {
    double slope[2];
    gripSlope(pad.x,pad.z,slope);
    V n=rotate(a,unit((V){slope[0],1,slope[1]}));
    V direction={forward*effort,-1,sideways*effort};
    double load=-dot(direction,n);
    if (load<=0) return (V){0};
    V tangent=add(direction,mul(n,load));
    const double shear=dot(tangent,tangent),limit=.8*load;
    if (shear<=limit*limit) return direction;
    direction=sub(mul(tangent,limit/sqrt(shear)),mul(n,load));
    return direction.y<0 ? mul(direction,-1/direction.y) : (V){0};
}

// Advance both chains from the same incoming body and board velocities.
// The outer contact solve applies equal and opposite impulses exactly once.
static V extend(int side,double ms,double length,double separation,Axes a,V pad,double forward,double sideways) {
    Leg *l=&legs[side];
    const Motor *m=&motors[side];
    // Effective thigh + shank + forefoot rocker, and COM-to-hip offset.
    const double span=.914,base=.170,inertia=.04,spring=220000,damping=230;
    if (!ms) *l=(Leg){.fold=2*acos(clamp((length+m->preload/spring-base)/span,0,1))};
    const double reach=span*cos(.5*l->fold),lever=.5*span*sin(.5*l->fold);
    // A unit-mean recruitment mode between the standing and transfer
    // efforts. Inhibition recruits flexors; it does not end contact.
    const double t=ms-initial.gripUntil,u=clamp(ms/initial.gripUntil,0,1);
    const double drive=m->preload+(m->transfer-m->preload)*smooth(u)+m->bias*60*u*u*u*(1-u)*(1-u);
    const double take=smooth(t/14);
    const double aim=drive+(m->burst-drive)*take-(m->burst+360)*smooth((t-m->inhibit)/14);
    const double target=lever*aim,response=ms ? dt/(.006+dt) : 1;
    // The virtual-work coefficients sum to one before saturation.
    l->hip=recruit(l->hip,.64*target*m->hipGain,180,response);
    l->knee=recruit(l->knee,.53*target*m->kneeGain,m->kneeLimit,response);
    l->ankle=recruit(l->ankle,.30*target*m->ankleGain,m->ankleLimit,response);
    double torque=.5*(l->hip+l->ankle)+l->knee-.4*l->rate;
    if (l->rate>20) torque-=3*(l->rate-20);
    if (l->fold<.40) torque-=700*(.40-l->fold);
    // Backward Euler for the combined tread/chain compliance. No force
    // across a gap and no tensile damping on a departing shoe.
    const double speed=l->rate+dt*torque/inertia;
    const double compression=base+reach-length,closing=lever*speed-separation;
    const double c=damping+dt*spring;
    double force=(spring*compression+c*closing)/(1+c*dt*lever*lever/inertia);
    V dir=take ? traction(a,pad,forward,sideways,clamp(m->shear*take,-.8,.8)) : (V){0,-1,0};
    if (force<=0 || (compression<0 && compression+dt*closing<=0) || !dir.y) {
        // During the push, a rolling rail can unload for a substep.
        // Keep advancing an extending leg within one tread thickness;
        // a gap transmits nothing, even when the pad can reach it again.
        force=0;
        if (t>=0 || compression<-.0016 || l->hip+l->knee+l->ankle<=0) l->off=ms;
    }
    l->rate=speed-dt*lever*force/inertia;
    l->fold-=l->rate*dt;
    if (l->peakHip<absd(l->hip)) l->peakHip=absd(l->hip);
    if (l->peakKnee<absd(l->knee)) l->peakKnee=absd(l->knee);
    if (l->peakAnkle<absd(l->ankle)) l->peakAnkle=absd(l->ankle);
    if (l->peakSpeed<absd(l->rate)) l->peakSpeed=absd(l->rate);
    l->impulse+=dt*force;
    l->travel+=dt*force*(dir.x*forward+dir.z*sideways);
    return mul(dir,force);
}
