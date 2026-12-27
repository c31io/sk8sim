// Free rigid body, SI units. Body axes: X nose, Y grip normal, Z across deck.
// State is COM position/velocity, body-to-world quaternion and WORLD angular
// momentum. No trick, stance, desired height, rotation or airtime in this API.
#define EXPORT(name) __attribute__((export_name(#name)))
#define MATH(name) __attribute__((import_module("math"), import_name(#name))) double name(double)
MATH(sin); MATH(cos);
#define sqrt __builtin_sqrt
#define absd __builtin_fabs

static const double mass = 2.25, dt = .0005, pi = 3.141592653589793;
// Deck, trucks and wheels lumped about the COM, 18 mm below the deck center.
static const double ix = .012, iy = .124, iz = .115, deck = .018;
typedef struct { double x,y,z; } V;
typedef struct { double x,y,z,w; } Q;
typedef struct { V p,v,L; Q q; } Body;
typedef struct { V x,y,z; } Axes;
static V add(V a,V b) { return (V){a.x+b.x,a.y+b.y,a.z+b.z}; }
static V sub(V a,V b) { return (V){a.x-b.x,a.y-b.y,a.z-b.z}; }
static V mul(V a,double s) { return (V){a.x*s,a.y*s,a.z*s}; }
static double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
static V cross(V a,V b) { return (V){a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
static V unit(V a) { return mul(a,1/sqrt(dot(a,a))); }
static double clamp(double x,double lo,double hi) { return x<lo ? lo : x>hi ? hi : x; }
static Axes axes(Q q) {
    double x=q.x,y=q.y,z=q.z,w=q.w;
    return (Axes){{1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)},
                  {2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)},
                  {2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)}};
}
static V rotate(Axes a,V r) { return add(add(mul(a.x,r.x),mul(a.y,r.y)),mul(a.z,r.z)); }
// I_world^-1 = R diag(1/I_body) R^T. In flight L stays fixed, not Euler rates.
static V invI(Axes a,V L) {
    return rotate(a,(V){dot(a.x,L)/ix,dot(a.y,L)/iy,dot(a.z,L)/iz});
}
static Q advance(Q q,V w,double t) {
    V v={q.x,q.y,q.z};
    V r=add(v,mul(add(mul(w,q.w),cross(w,v)),t/2));
    double s=q.w-t*dot(w,v)/2, n=1/sqrt(dot(r,r)+s*s);
    return (Q){r.x*n,r.y*n,r.z*n,s*n};
}
static void impulse(Body *b,V r,V j) {
    b->v=add(b->v,mul(j,1/mass));
    b->L=add(b->L,cross(r,j));
}

typedef struct { V center; double radius; } Probe;
// Filled once by contactHull, alongside the aerodynamic panels.
static Probe probes[18];
EXPORT(probes) Probe *contact_probes(void) { return probes; }
#define COUNT (sizeof(probes)/sizeof(Probe))

// Reduced hanger coordinate: axle roll relative to the deck. The pivot
// geometry links it to opposite yaw at the two ends. The board carries the
// assembly's bulk inertia; each hanger has a relative pivot inertia.
typedef struct { double lean,rate; } Axle;
typedef struct { Axle *axle; double inverse,load; V center,axis,spindle; } Hinge;
typedef struct { Axle axle[2]; double tailLoad,noseLoad,maxLean; } Trucks;
typedef struct { V dir, torque; double effective, value; Axle *axle; double arm,response; } Constraint;
typedef struct { Constraint normal,side,along; double target; int index; } Contact;
static Constraint constraint(Axes a,V r,V direction) {
    V torque=cross(r,direction);
    return (Constraint){.dir=direction,.torque=torque,.effective=1/(1/mass+dot(torque,invI(a,torque)))};
}
static Constraint wheelConstraint(Axes a,V r,V direction,Hinge *h) {
    Constraint c=constraint(a,r,direction);
    if (h) {
        c.axle=h->axle;
        c.arm=dot(cross(sub(r,h->center),direction),h->axis);
        c.response=c.arm*h->inverse;
        c.effective=1/(1/c.effective+c.arm*c.response);
    }
    return c;
}
static double speed(Body *b,Axes a,Constraint *c) {
    return dot(b->v,c->dir)+dot(invI(a,b->L),c->torque)+(c->axle ? c->arm*c->axle->rate : 0);
}
static void solve(Body *b,Axes a,Constraint *c,double target,double min,double max) {
    double next=clamp(c->value+(target-speed(b,a,c))*c->effective,min,max);
    double change=next-c->value;
    b->v=add(b->v,mul(c->dir,change/mass));
    b->L=add(b->L,mul(c->torque,change));
    if (c->axle) c->axle->rate+=change*c->response;
    c->value=next;
}

typedef struct {
    double start, duration; // ms; optionally relative to first wood strike
    V point, force;          // body point relative to COM, peak force in world N
    double foot, onStrike, shape;
    double slide, rise, across; // pressure travel in deck axes
    double brakeRadius; // effective radius of a torsional grip patch, m
} Pulse;
enum { halfSine, flat, sampled, scoop, passive, drivenScoop, drivenFlick, sliding, extension };
static int toeDriven(Pulse p) { return p.shape==drivenScoop || p.shape==drivenFlick || p.shape==sliding; }
extern void slideStep(int step,int ms,const Q *rotation,const V *com,const V *relative,
                      const V *omega,double stiffness,double grip,V *point,V *force,V *normal);
static struct {
    double gain,velocity[3201][2];
    double intervals,rise,fall,verticalGain,vertical[3201];
    double start,steps,friction;
} drive;
EXPORT(toeMotion) double *toeMotion(void) { return &drive.gain; }
extern void gripSlope(double x,double z,double *slope);
extern double legDuration(void);
extern int legStep(int step,double width,const Q *rotation,const V *com,const V *velocity,
                    const V *omega,const V *angular,const V *guide,const V *guideArm,double preload,V *point,V *force,V *recorded);

// The free toe velocity is relative to the rider, not the ground. A
// compliant drive resists the speed lost to the moving kick. In a flick
// the sole also yields vertically: impedance times closing speed produces
// compression. A scoop still prescribes the vertical component.
static V toeForce(Body *b,Axes a,V r,V rider,Pulse p,double phase,double down,double forward,double sideways) {
    int flick=p.shape==drivenFlick;
    double sample=flick ? phase*drive.intervals : phase*p.duration;
    int i=(int)sample;
    double u=sample-i;
    V v=sub(add(b->v,cross(invI(a,b->L),r)),rider);
    double (*toe)[2]=drive.velocity;
    double x=toe[i][0]+u*(toe[i+1][0]-toe[i][0]);
    double z=toe[i][1]+u*(toe[i+1][1]-toe[i][1]);
    double y=-1;
    if (flick) y=(drive.vertical[i]+u*(drive.vertical[i+1]-drive.vertical[i])-v.y)*drive.verticalGain;
    V force={(forward*x-sideways*z-v.x)*drive.gain,y,(sideways*x+forward*z-v.z)*drive.gain};
    double slope[2];
    gripSlope(p.point.x,p.point.z,slope);
    V n=rotate(a,unit((V){slope[0],1,slope[1]}));
    double load=-dot(force,n);
    if (load<=0) return (V){0};
    V tangent=add(force,mul(n,load));
    double shear=dot(tangent,tangent),limit=.8*load;
    if (shear>limit*limit) {
        force=sub(mul(tangent,limit/sqrt(shear)),mul(n,load));
    }
    if (force.y>=0) return (V){0};
    return mul(force,flick ? down : -down/force.y);
}

// Impulses change velocity at fixed configuration. Track the direct
// vertical increment at the center of the tail tip, including translation
// and rotation. World Z angular impulse is positive nose-up.
typedef struct { double pitch,lift; } Effect;
typedef struct {
    double onset,off,loaded,firstX,lastX;
    Effect normal,shear,ground,rear,other;
    double speed,pitch;
    double rise,entry,pressure,friction,impact,pop,drift;
    Effect earlyNormal,earlyShear;
} Tail;
static Tail tail;
EXPORT(tailResponse) Tail *tail_response(void) { return &tail; }
static double lift(Axes a,V dv,V dL) {
    return dv.y+cross(invI(a,dL),rotate(a,probes[5].center)).y;
}
static void effect(Effect *e,Axes a,V dv,V dL) {
    e->pitch+=dL.z;
    e->lift+=lift(a,dv,dL);
}

static double envelope(Pulse p,double u) {
    // A continuous scoop builds as the tail rises, then unloads once.
    // Integral of u³(1-u) is 1/20; retain the half-sine's 2/pi area.
    if (p.shape==scoop || p.shape==drivenScoop) return 40/pi*u*u*u*(1-u);
    if (p.shape==drivenFlick) {
        // Unit-area impedance window with independent smooth ramps.
        // The reference impulse uses the same 2/pi convention as a sine.
        double s=clamp(u/drive.rise,0,1)*clamp((1-u)/drive.fall,0,1);
        return (2/pi)*s*s*(3-2*s)/(1-.5*(drive.rise+drive.fall));
    }
    return p.shape==flat ? 1 : sin(pi*u);
}
static V pressurePoint(Pulse p,double u) {
    double offset=(p.shape==scoop || p.shape==drivenScoop ? u*u*u : u)-.5;
    return add(p.point,mul((V){p.slide,p.rise,p.across},offset));
}
typedef struct {
    V p,v,L; Q q;
    double rolling, restitution, gravity;
    V wind;
    double density;
    double riderMass, gripUntil;
    V riderOffset;
    double stiffness,progression,inertia,damping,steering,carve,transfer;
} Initial;
// Whole-body state, independent of how the rider distributes mass between
// limbs. L is about the rider's moving COM, expressed in world axes.
typedef struct { V p,v,L; } Rider;
typedef struct {
    V position; Q q; V velocity, momentum;
    double left,right,gap,contact,normalImpulse;
    V airForce,airTorque;
    // World-space application points relative to deck center, plus horizontal
    // forces in N. The existing left/right channels are positive downward.
    V leftPoint,rightPoint;
    double leftX,leftZ,rightX,rightZ;
    Rider rider;
    Trucks trucks;
    double leftTwist,rightTwist; // shoe moments about grip normal, N m
} Frame;
enum { maxPulses=48 };
static Pulse pulses[maxPulses];
EXPORT(capacity) int capacity(void) { return maxPulses; }
static Initial initial;
static Frame frames[3201];
static double curves[2][3200];
// The airborne shooting problem starts immediately after the wood impulse.
// Trial arcs must run *through* the intended landing plane: applying a wheel
// reaction there would hide the terminal error from the Newton step.
static Body launch;
static Rider jumper;
static int hit;
static V dragF[6401],dragM[6401];
EXPORT(curve) double *curve(int foot) { return curves[foot]; }
EXPORT(inputs) Pulse *inputs(void) { return pulses; }
EXPORT(state) Initial *state(void) { return &initial; }
EXPORT(samples) Frame *samples(void) { return frames; }

// Projected Gauss-Seidel, unilateral normal impulse and separate lateral scrub
// and rolling resistance bounds. Alternate traversal to avoid axle-order bias.
typedef struct { double vx,vz,limit,impulse,side; V point; double yaw,invYaw; } Grip;
typedef struct { V point; double load,complianceX,complianceZ; Constraint x,z; V lever; } Shoe;

static Constraint coupled(Axes a,V r,V axis) {
    Constraint c=constraint(a,r,axis);
    c.effective=1/(1/c.effective+1/initial.riderMass);
    return c;
}

// The returning feet share one rider velocity. Sliding and stopping a spinning
// deck consume the same friction budget at each foot, not a yaw correction.
static void gripShoe(Body *b,Axes a,Grip *rider,Shoe *shoe) {
    Constraint *x=&shoe->x,*z=&shoe->z;
    double jx=x->value+x->effective*(rider->vx+rider->yaw*shoe->lever.z-speed(b,a,x)-shoe->complianceX*x->value);
    double jz=z->value+z->effective*(rider->vz-rider->yaw*shoe->lever.x-speed(b,a,z)-shoe->complianceZ*z->value);
    double limit=.8*shoe->load*dt;
    double norm=sqrt(jx*jx+jz*jz);
    if (norm>limit) { jx*=limit/norm; jz*=limit/norm; }
    V change={jx-x->value,0,jz-z->value};
    impulse(b,shoe->point,change);
    rider->vx-=change.x/initial.riderMass;
    rider->vz-=change.z/initial.riderMass;
    rider->yaw-=rider->invYaw*cross(shoe->lever,change).y;
    x->value=jx;
    z->value=jz;
}
// Backward Euler for spring and damper, linearized at this lean. The same
// compliance enters all three wheel constraints, so an impact can twist one
// hanger without instantly tipping the whole deck or its other truck.
static Hinge hinge(Axes a,Axle *axle,double end) {
    double q=axle->lean,k=initial.stiffness,u=initial.progression*q*q;
    double inv=1/(initial.inertia+dt*(initial.damping+dt*k*(1+3*u)));
    axle->rate=(initial.inertia*axle->rate-dt*k*q*(1+u))*inv;
    double steer=end*initial.steering, yaw=steer*q, s=sin(yaw), c=cos(yaw);
    V center=probes[end>0 ? 0 : 2].center;
    center.z=0;
    return (Hinge){axle,inv,0,rotate(a,center),
        rotate(a,(V){c,steer,-s}),rotate(a,(V){s*cos(q),-sin(q),c*cos(q)})};
}
static void moveTrucks(Trucks *t) {
    for (int i=0;i<2;i++) t->axle[i].lean+=dt*t->axle[i].rate;
}
static double contacts(Body *b,Axes a,double *closest,int *index,Grip *grip,Shoe *shoes,Trucks *trucks) {
    Hinge hng[2]={hinge(a,&trucks->axle[0],-1),hinge(a,&trucks->axle[1],1)};
    Contact list[COUNT];
    int n=0;
    *closest=10;
    for (unsigned i=0;i<COUNT;i++) {
        Hinge *truck=i<4 ? &hng[i/2] : 0;
        V r=truck ? add(truck->center,mul(truck->spindle,probes[i].center.z)) : rotate(a,probes[i].center);
        double gap=b->p.y+r.y-probes[i].radius;
        if (gap<*closest) { *closest=gap; *index=i; }
        if (gap>.00001) continue;
        V normal={0,1,0};
        r.y-=probes[i].radius;
        V lateral=truck ? sub(truck->spindle,mul(normal,dot(truck->spindle,normal))) : cross(a.x,normal);
        if (dot(lateral,lateral)<1e-10) lateral=cross(a.z,normal);
        lateral=unit(lateral);
        Contact *c=&list[n++];
        c->index=i;
        c->normal=wheelConstraint(a,r,normal,truck);
        c->side=wheelConstraint(a,r,lateral,truck);
        c->along=wheelConstraint(a,r,cross(normal,lateral),truck);
        double vn=speed(b,a,&c->normal);
        double bounce=vn<-.35 ? -vn*(i<4 ? .12 : initial.restitution) : 0;
        double bias=clamp(-.15*(gap+.00005)/dt,0,.3);
        c->target=bounce>bias ? bounce : bias;
    }
    // The rider shares the lateral acceleration of a carve through the
    // same friction circle as the longitudinal push.
    Shoe drive={.point=grip->point,.load=grip->limit/(.8*dt)};
    if (grip->limit>0) {
        drive.x=coupled(a,drive.point,(V){1,0,0});
        drive.z=coupled(a,drive.point,(V){0,0,1});
        // Allow lateral leg motion as the trucks steer under the hips.
        // A rigid point constraint here makes the rider's entire mass yaw
        // with an off-center foot, exciting an artificial steering wobble.
        drive.complianceZ=1/(1200*dt);
        drive.z.effective=1/(1/drive.z.effective+drive.complianceZ);
    }
    if (shoes) for (int i=0;i<2;i++) {
        shoes[i].x=coupled(a,shoes[i].point,(V){1,0,0});
        shoes[i].z=coupled(a,shoes[i].point,(V){0,0,1});
        // The feet ride the returning deck, not a rigid bar to the COM.
        // Model horizontal leg damping (N s/m) in the impulse solve. Two
        // legs share the approach's lateral damping during absorption.
        shoes[i].complianceX=1/(900*dt);
        shoes[i].complianceZ=1/(600*dt);
        V r=shoes[i].lever;
        shoes[i].x.effective=1/(1/shoes[i].x.effective+shoes[i].complianceX+grip->invYaw*r.z*r.z);
        shoes[i].z.effective=1/(1/shoes[i].z.effective+shoes[i].complianceZ+grip->invYaw*r.x*r.x);
    }
    for (int k=0;k<10;k++) {
      if (shoes) {
        gripShoe(b,a,grip,&shoes[k%2]);
        gripShoe(b,a,grip,&shoes[1-k%2]);
      } else if (grip->limit>0) {
        gripShoe(b,a,grip,&drive);
      }
      for (int j=0;j<n;j++) {
        Contact *c=&list[k%2 ? n-1-j : j];
        solve(b,a,&c->normal,c->target,0,1e6);
        double side=c->normal.value*.65;
        double along=c->normal.value*(c->index<4 ? initial.rolling : .35);
        solve(b,a,&c->side,0,-side,side);
        solve(b,a,&c->along,0,-along,along);
      }
    }
    grip->impulse=drive.x.value;
    grip->side=drive.z.value;
    double sum=0;
    for (int j=0;j<n;j++) {
        Contact *c=&list[j];
        double jn=c->normal.value;
        sum+=jn;
        if (c->index>=4) continue;
        hng[c->index/2].load+=jn/dt;
    }
    trucks->tailLoad=hng[0].load;
    trucks->noseLoad=hng[1].load;
    return sum;
}

// Quasi-steady panel model. Relative velocity at each panel includes ω×r;
// opposite rails see opposite flow in a flip. The pressure term is two-sided.
// Body-space panel centers, normals and surface areas come from the mesh profile.
typedef struct { V point,normal; double area; } Panel;
static Panel panels[64];
EXPORT(airfoil) Panel *airfoil(void) { return panels; }
static void air(Body *b,Axes a,V *force,V *torque) {
    if (initial.density==0) return;
    V w=invI(a,b->L), wind=sub(initial.wind,b->v);
    double halfRho=.5*initial.density;
    for (int i=0;i<64;i++) {
        Panel p=panels[i];
        V r=rotate(a,p.point), n=rotate(a,p.normal);
        V flow=sub(wind,cross(w,r));
        double vn=dot(flow,n);
        V tangent=sub(flow,mul(n,vn));
        V pressure=mul(n,1.17*vn*absd(vn));
        V skin=mul(tangent,.012*sqrt(dot(tangent,tangent)));
        V f=mul(add(pressure,skin),halfRho*p.area);
        *force=add(*force,f);
        *torque=add(*torque,cross(r,f));
    }
    // Lumped exposed wheel/truck area per axle, Cd*A ≈ 0.0038 m².
    for (int i=-1;i<=1;i+=2) {
        V r=add(mul(a.x,probes[0].center.x*i),mul(a.y,probes[0].center.y));
        V flow=sub(wind,cross(w,r));
        V f=mul(flow,halfRho*.0038*sqrt(dot(flow,flow)));
        *force=add(*force,f);
        *torque=add(*torque,cross(r,f));
    }
    b->v=add(b->v,mul(*force,dt/mass));
    b->L=add(b->L,mul(*torque,dt));
}

// The input impulses act ON the board. Apply their reactions at the same
// world points, not at the board center or at the illustrated shoe centers.
static void react(Rider *r,V point,V j) {
    r->v=sub(r->v,mul(j,1/initial.riderMass));
    r->L=sub(r->L,cross(sub(point,r->p),j));
}

static void riderFlight(Rider *r) {
    // Estimated upright Cd*A of 0.416 m² (area scales with height²).
    // Apply at the COM; no assumed aerodynamic moment.
    if (initial.density>0) {
        V flow=sub(initial.wind,r->v);
        double drag=.5*initial.density*.416*sqrt(dot(flow,flow));
        r->v=add(r->v,mul(flow,drag*dt/initial.riderMass));
    }
    r->v.y-=initial.gravity*dt;
}

static void drift(Body *b,Axes a) {
    b->p=add(b->p,mul(b->v,dt));
    Q mid=advance(b->q,invI(a,b->L),dt/2);
    b->q=advance(b->q,invI(axes(mid),b->L),dt);
}

// Once the landing impulse is being absorbed, move the center of pressure
// under the rider. A vertical reaction N at horizontal offset (dx,dz)
// produces (-dz*N,0,dx*N) about the rider COM. Request a 1/6 s damping
// time, limited by the shoe span and available heel-to-toe pressure travel.
// No change to net vertical impulse, no position or momentum projection.
static void balance(Body *b,Axes a,Rider *r,Shoe shoes[2],V shear,double blend) {
    double total=shoes[0].load+shoes[1].load;
    if (total<=0) return;
    V target=sub(r->p,b->p);
    target.x-=6*r->L.z/total;
    target.z+=6*r->L.x/total;
    V span=sub(shoes[0].point,shoes[1].point);
    V along={a.x.x,0,a.x.z}, across={a.z.x,0,a.z.z};
    // Counter the pitch and roll caused by sustained traction at both
    // shoes. Wheel forces alone miss braking and the board's own inertia.
    target=sub(target,mul(shear,1/total));
    V offset=sub(target,shoes[1].point);
    double share=clamp(dot(offset,along)/dot(span,along),.1,.9);
    shoes[0].load+=blend*(share*total-shoes[0].load);
    shoes[1].load=total-shoes[0].load;
    double shift=dot(sub(offset,mul(span,shoes[0].load/total)),across);
    for (int i=0;i<2;i++) {
        double z=dot(shoes[i].point,a.z);
        double travel=clamp(shift,-.035,.035);
        shoes[i].point=add(shoes[i].point,mul(a.z,blend*(clamp(z+travel,-.07,.07)-z)));
    }
}

// Spin shooting can change the slide before impact. Save the
// state entering each whole millisecond, including the previous half-step's
// wheel and grip impulses. Reconstructing COM from a deck sample would round
// it a second time and perturb the finite differences.
typedef struct {
    Body board;
    Rider rider;
    Trucks trucks;
    Grip grip;
    double strike,forward,sideways;
} Checkpoint;
static Checkpoint checkpoints[3201];

// A frame stores pose before drift and momenta after the contact solve. Resume
// there, without applying the touchdown reaction twice or flattening the board.
static double integrate(int count,int end,int resume,int trial,int from,int through) {
    if (count<0 || count>maxPulses || end<resume || end>3200 || resume<0 || from>end) return -2;
    Body b={initial.p,initial.v,initial.L,initial.q};
    Rider rider={add(initial.p,initial.riderOffset),initial.v,{0}};
    Grip grip={.vx=initial.v.x,.vz=initial.v.z};
    Trucks trucks={0};
    V shear={0};
    double strike=-1;
    double forward=1,sideways=0;
    double tailHalf=0,noseHalf=0;
    V gripHalf={0};
    if (trial) {
        b=launch;
        rider=jumper;
        strike=.5*hit;
    } else if (resume) {
        Frame f=frames[resume];
        Axes a=axes(f.q);
        b=(Body){sub(f.position,mul(a.y,deck)),f.velocity,f.momentum,f.q};
        drift(&b,a);
        trucks=f.trucks;
        trucks.maxLean=0;
        moveTrucks(&trucks);
        rider=f.rider;
        rider.p=add(rider.p,mul(rider.v,dt));
    }
    int start=trial ? hit+1 : resume ? resume*2+1 : 0;
    // A guide impulse must reach the floating base before its leg solve.
    // Preserve the external stroke order used by the shooting stencil.
    int rearMotor=-1;
    for (int i=0;i<count;i++) if (pulses[i].shape==extension) rearMotor=i;
    V recordedRear={0};
    int released=0;
    if (rearMotor>=0 && from>pulses[rearMotor].start) {
        // Checkpoints contain rigid bodies, not a partial leg solve.
        if (from<=pulses[rearMotor].start+legDuration()) from=(int)pulses[rearMotor].start;
        else released=1;
    }
    if (from>0) {
        const Checkpoint *c=&checkpoints[from];
        b=c->board;
        rider=c->rider;
        trucks=c->trucks;
        grip=c->grip;
        strike=c->strike;
        forward=c->forward;
        sideways=c->sideways;
        tailHalf=trucks.tailLoad;
        noseHalf=trucks.noseLoad;
        gripHalf=(V){grip.impulse,0,grip.side};
        start=2*from;
    }
    int measure=0;
    if (!trial && !resume && from<=drive.start) for (int i=0;i<count;i++) {
        if (pulses[i].shape==drivenFlick || pulses[i].shape==sliding) {
            measure=1;
            tail=(Tail){.onset=-1,.off=-1};
        }
    }
    Tail running=tail;
    double initialSpeed=0,initialPitch=0;
    Tail beforeHit={0};
    double hitHeight=0,hitSpeed=0;
    // Replays start either just before strike or at an airborne catch.
    int airborne=strike>=0;
    for (int step=start;step<=end*2;step++) {
        if (from>=0 && !(step%2))
            checkpoints[step/2]=(Checkpoint){b,rider,trucks,grip,strike,forward,sideways};
        double ms=step*.5;
        Axes a=axes(b.q);
        V position=add(b.p,mul(a.y,deck));
        const int account=measure && ms>=drive.start && ms<drive.start+.5*drive.steps;
        if (account && ms==drive.start) {
            initialSpeed=lift(a,b.v,b.L);
            initialPitch=b.L.z;
        }
        int loaded=0;
        // Retain the state entering the first wood impulse, including
        // earlier wheel loads but excluding every impulse in this step.
        const int measureRise=account && from<0;
        if (measureRise && strike<0) {
            beforeHit=running;
            hitHeight=b.p.y+rotate(a,probes[5].center).y;
            hitSpeed=lift(a,b.v,b.L);
        }
        double left=0,right=0;
        V pressure={0},push[2]={0};
        double twist[2]={0};
        Shoe shoes[2]={0};
        b.v.y-=initial.gravity*dt;
        V airForce={0},airTorque={0};
        // Freeze panel forces for the Jacobian only. Re-evaluate them
        // on every nominal iterate and on the final ground-contact run.
        if (trial==2) {
            b.v=add(b.v,mul(dragF[step],dt/mass));
            b.L=add(b.L,mul(dragM[step],dt));
        } else {
            air(&b,a,&airForce,&airTorque);
            if (trial) {
                dragF[step]=airForce;
                dragM[step]=airTorque;
            }
        }
        if (initial.riderMass>0) riderFlight(&rider);
        // The shoe pushes follow the approach heading, not the board's
        // subsequent flip or spin. Unweight after the carve has unwound.
        if (initial.carve && ms==initial.gripUntil) {
            V heading=unit((V){a.x.x,0,a.x.z});
            forward=heading.x;
            sideways=heading.z;
        }
        for (int order=0;order<count-released;order++) {
            const int i=rearMotor<0 || order<rearMotor ? order : order==count-1 ? rearMotor : order+1;
            Pulse p=pulses[i];
            if (p.onStrike && strike<0) continue;
            double elapsed=ms+.25-p.start-(p.onStrike ? strike : 0);
            const int slidingShoe=p.shape==sliding;
            if (slidingShoe ? ms<drive.start || ms>=drive.start+.5*drive.steps :
                elapsed<0 || (p.shape!=extension && elapsed>=p.duration)) continue;
            int side=p.foot==0 ? 0 : 1;
            double u=elapsed/p.duration;
            double factor=slidingShoe || p.shape==extension ? 0 : p.shape==sampled ? curves[side][(int)(elapsed*2)] : envelope(p,u);
            V force=mul(p.force,factor);
            if (!slidingShoe && (p.slide || p.across)) p.point=pressurePoint(p,u);
            // Hold the approach lean between smooth entry and release.
            // Leave the last 40% of the drive for the hangers to settle.
            double unwind=.6*initial.gripUntil;
            if (initial.carve && ms<unwind) {
                double edge=ms<unwind-ms ? ms : unwind-ms;
                double u=sin(pi*.5*clamp(edge/(.3*unwind),0,1));
                p.point.z=clamp(p.point.z+initial.carve*u*u,-.09,.09);
            }
            if (sideways) force=(V){forward*force.x-sideways*force.z,force.y,sideways*force.x+forward*force.z};
            V r=rotate(a,p.point);
            V guideNormal={0};
            if (slidingShoe) {
                V com=sub(rider.p,position),omega=invI(a,b.L);
                V offset=mul(a.y,deck);
                V relative=sub(sub(rider.v,b.v),cross(omega,offset));
                slideStep(step-2*(int)drive.start,(int)drive.start,&b.q,&com,&relative,&omega,
                    -p.force.y*drive.verticalGain,drive.friction,&r,&force,&guideNormal);
                r=add(r,offset);
            } else if (p.shape==extension) {
                V com=sub(rider.p,b.p),velocity=sub(rider.v,b.v),omega=invI(a,b.L);
                V guideArm=sub(shoes[0].point,com);
                r=p.point;
                const int contact=legStep((int)(2*elapsed),p.duration,&b.q,&com,&velocity,&omega,&rider.L,
                    &push[0],&guideArm,curves[1][2*(int)p.start-1],&r,&force,&recordedRear);
                if (contact<0) return -3;
                if (!contact) { released=1; continue; }
            } else if (toeDriven(p)) {
                force=toeForce(&b,a,r,rider.v,p,u,-force.y,forward,sideways);
                if (account) {
                    double slope[2];
                    gripSlope(p.point.x,p.point.z,slope);
                    guideNormal=rotate(a,unit((V){slope[0],1,slope[1]}));
                }
            } else if (p.shape==passive) {
                // The settling foot supplies pressure, not another shove.
                // Regularized friction against the moving patch in the
                // rider frame: zero at rest, dissipative in either direction.
                V v=sub(add(b.v,cross(invI(a,b.L),r)),rider.v);
                double drag=.74*force.y/sqrt(.08*.08+v.x*v.x+v.z*v.z);
                force.x=drag*v.x;
                force.z=drag*v.z;
            }
            shoes[side].point=r;
            shoes[side].load-=force.y;
            push[side]=add(push[side],force);
            if (resume) continue;
            V j=mul(force,dt);
            if (account && dot(j,j)>0) {
                if (side) effect(&running.rear,a,mul(j,1/mass),cross(r,j));
                else if (toeDriven(p)) {
                    const V compress=mul(guideNormal,dot(j,guideNormal)),shearJ=sub(j,compress);
                    effect(&running.normal,a,mul(compress,1/mass),cross(r,compress));
                    effect(&running.shear,a,mul(shearJ,1/mass),cross(r,shearJ));
                    if (running.onset<0) { running.onset=ms; running.firstX=dot(r,a.x); }
                    running.off=ms+.5;
                    running.loaded+=.5;
                    running.lastX=dot(r,a.x);
                    loaded=1;
                }
            }
            impulse(&b,r,j);
            if (initial.riderMass>0) react(&rider,add(b.p,r),j);
            // A planted forefoot can oppose spin without a net sideways
            // push. Limit the couple by normal load and never reverse spin.
            if (p.brakeRadius>0) {
                double limit=.8*p.brakeRadius*clamp(-dot(j,a.y),0,1e6);
                double spin=clamp(-dot(b.L,a.y),-limit,limit);
                V couple=mul(a.y,spin);
                b.L=add(b.L,couple);
                if (initial.riderMass>0) rider.L=sub(rider.L,couple);
                twist[side]+=spin/dt;
            }
            pressure=add(pressure,mul(r,-force.y));
            if (p.foot==0) left-=force.y; else right-=force.y;
        }
        if (trial) {
            if (!(step%2)) {
                Frame *f=frames+step/2;
                f->position=position; f->q=b.q; f->momentum=b.L;
                f->velocity=b.v; f->rider=rider;
                f->leftX=push[0].x; f->leftZ=push[0].z;
                f->rightX=push[1].x; f->rightZ=push[1].z;
                f->leftTwist=twist[0]; f->rightTwist=twist[1];
            }
            rider.p=add(rider.p,mul(rider.v,dt));
            drift(&b,a);
            continue;
        }
        double gap;
        int index=0;
        grip.limit=initial.riderMass>0 && ms<initial.gripUntil ? .8*(left+right)*dt : 0;
        if (grip.limit>0) grip.point=mul(pressure,1/(left+right));
        // During drive the planted shoes follow the deck longitudinally.
        // At landing seed their shared friction solve with the incoming COM
        // velocity, including flight drag, flick and catch reactions.
        if (resume) {
            double blend=clamp((ms-resume)/80,0,1);
            if (blend>0) balance(&b,a,&rider,shoes,shear,blend*blend*(3-2*blend));
            left=shoes[0].load;
            right=shoes[1].load;
            for (int i=0;i<2;i++) {
                push[i].y=-shoes[i].load;
                V j=mul(push[i],dt);
                impulse(&b,shoes[i].point,j);
                react(&rider,add(b.p,shoes[i].point),j);
            }
            grip.vx=rider.v.x;
            grip.vz=rider.v.z;
            // Separate moving shoe anchors. Two translation-only dampers
            // otherwise wind up the rider indefinitely on a turning deck.
            // Reduced yaw inertia with a 20 cm radius of gyration. Update
            // inside PGS; react() applies each final impulse only once.
            grip.invYaw=1/(initial.riderMass*.20*.20);
            grip.yaw=rider.L.y*grip.invYaw;
            for (int i=0;i<2;i++) shoes[i].lever=add(sub(b.p,rider.p),shoes[i].point);
        }
        // The stance moves relative to the COM as the legs extend. Drive
        // the planted shoes, not the rider position: the wheel and grip
        // constraints resolve real impulses, including any friction limit.
        double stride=0;
        if (grip.limit>0 && initial.transfer) {
            double u=ms/initial.gripUntil;
            stride=30000*initial.transfer*u*u*(1-u)*(1-u)/initial.gripUntil;
            grip.vx+=stride;
        }
        const V beforeV=b.v,beforeL=b.L;
        double normal=contacts(&b,a,&gap,&index,&grip,resume ? shoes : 0,&trucks);
        if (account) {
            effect(&running.ground,a,sub(b.v,beforeV),sub(b.L,beforeL));
            if (loaded) {
                tail=running;
                tail.speed=lift(a,b.v,b.L)-initialSpeed;
                tail.pitch=b.L.z-initialPitch;
                tail.other.lift=tail.speed-tail.normal.lift-tail.shear.lift-tail.ground.lift-tail.rear.lift;
                tail.other.pitch=tail.pitch-tail.normal.pitch-tail.shear.pitch-tail.ground.pitch-tail.rear.pitch;
            }
        }
        grip.vx-=stride;
        if (resume) {
            // Components are height below COM times horizontal force
            // on the rider. Filter impacts before shifting pressure on
            // subsequent steps; never subtract momentum from the state.
            V demand={0};
            for (int i=0;i<2;i++) {
                V j={shoes[i].x.value,0,shoes[i].z.value};
                demand=add(demand,mul(j,shoes[i].lever.y/dt));
                react(&rider,add(b.p,shoes[i].point),j);
            }
            shear=add(shear,mul(sub(demand,shear),dt/.080));
        } else if (grip.limit>0) {
            V j={grip.impulse,0,grip.side};
            react(&rider,add(b.p,grip.point),j);
        }
        if (strike<0 && index>=4 && gap<=.00001 && normal>0) { strike=ms; hit=step; }
        for (int i=0;i<2;i++) {
            double lean=absd(trucks.axle[i].lean);
            if (lean>trucks.maxLean) trucks.maxLean=lean;
        }
        // Average both substeps in each displayed millisecond. An impact
        // can last only half a millisecond, then rebound before the sample.
        if (step%2) {
            tailHalf=trucks.tailLoad;
            noseHalf=trucks.noseLoad;
            gripHalf=(V){grip.impulse,0,grip.side};
        } else {
            // Wheel impulses can modulate tread pressure faster than the
            // recorded 1 ms grid. Preserve both loaded half-impulses.
            if (rearMotor>=0 && !released && ms>pulses[rearMotor].start) {
                push[1]=recordedRear;
                right=-push[1].y;
            }
            if (step) {
                trucks.tailLoad=.5*(tailHalf+trucks.tailLoad);
                trucks.noseLoad=.5*(noseHalf+trucks.noseLoad);
            }
            // A wheel impulse also reaches the rider through the planted
            // shoes. Sampling only even steps aliases these short traction
            // spikes into a sustained pitch torque in the recording.
            V traction={grip.impulse,0,grip.side};
            if (step && grip.limit>0) traction=mul(add(gripHalf,traction),.5);
            for (int i=0;i<2;i++) {
                if (resume) {
                    push[i].x+=shoes[i].x.value/dt;
                    push[i].z+=shoes[i].z.value/dt;
                } else if (grip.limit>0) {
                    // Split the single preload traction impulse by pressure,
                    // preserving its net force and moment at the shared center.
                    push[i].x+=traction.x/dt*shoes[i].load/(left+right);
                    push[i].z+=traction.z/dt*shoes[i].load/(left+right);
                }
            }
            V offset=mul(a.y,deck);
            frames[step/2]=(Frame){position,b.q,b.v,b.L,left,right,gap,index,normal,airForce,airTorque,
                sub(shoes[0].point,offset),sub(shoes[1].point,offset),
                push[0].x,push[0].z,push[1].x,push[1].z,rider,trucks,twist[0],twist[1]};
            trucks.maxLean=0;
            // Board-only shots end at the same sampled impact as analyze().
            // The first shoe alone still needs the full second-shoe window.
            if (from>=0 && strike>=0 && ms>strike && ms>=initial.gripUntil) {
                if (airborne && ms>=through && (gap<=.00001 || trucks.noseLoad>0 || trucks.tailLoad>0)) break;
                if (gap>.008) airborne=1;
            }
        }
        moveTrucks(&trucks);
        if (initial.riderMass>0) rider.p=add(rider.p,mul(rider.v,dt));
        drift(&b,a);
        if (measureRise && strike>=0) {
            // Integrate each velocity increment over the remaining
            // flight to toe-off. The residual includes changing inertia,
            // rotation of the lever, gravity, drag and drift integration.
            running.entry+=hitSpeed*dt;
            running.pressure+=(running.normal.lift-beforeHit.normal.lift)*dt;
            running.friction+=(running.shear.lift-beforeHit.shear.lift)*dt;
            running.impact+=(running.ground.lift-beforeHit.ground.lift)*dt;
            running.pop+=(running.rear.lift-beforeHit.rear.lift)*dt;
            if (loaded) {
                tail.earlyNormal=beforeHit.normal;
                tail.earlyShear=beforeHit.shear;
                tail.entry=running.entry;
                tail.pressure=running.pressure;
                tail.friction=running.friction;
                tail.impact=running.impact;
                tail.pop=running.pop;
                tail.rise=b.p.y+rotate(axes(b.q),probes[5].center).y-hitHeight;
                tail.drift=tail.rise-tail.entry-tail.pressure-tail.friction-tail.impact-tail.pop;
            }
        }
        if (strike==ms) { launch=b; jumper=rider; }
    }
    return strike;
}

EXPORT(simulate) double simulate(int count,int end,int resume,int from,int through) {
    return integrate(count,end,resume,0,from,through);
}

EXPORT(flight) void flight(int count,int end,int linear) {
    integrate(count,end,0,linear ? 2 : 1,-1,0);
}

#include "shooting.h"
