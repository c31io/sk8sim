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
// Wheel spheres and a rounded contact envelope on both faces of the wood.
static const Probe probes[]={
    {{ .18,-.037, .076},.027},{{ .18,-.037,-.076},.027},
    {{-.18,-.037, .076},.027},{{-.18,-.037,-.076},.027},
    {{.415,.070,0},.006},{{-.390,.057,0},.006},
    {{.21,.024,.103},.006},{{.21,.024,-.103},.006},
    {{-.21,.024,.103},.006},{{-.21,.024,-.103},.006},
    {{.33,.047,.093},.006},{{.33,.047,-.093},.006},
    {{-.30,.034,.10},.006},{{-.30,.034,-.10},.006},
    {{.392,.062,.055},.006},{{.392,.062,-.055},.006},
    {{-.367,.052,.055},.006},{{-.367,.052,-.055},.006}
};
#define COUNT (sizeof(probes)/sizeof(Probe))
// Wheel-scale surface with analytic normals. World fixed; the tracks encounter
// different slopes. Amplitude is continuous, not a stance-dependent multiplier.
static double surface(V p,double amplitude,V *normal) {
    if (amplitude==0) { *normal=(V){0,1,0}; return 0; }
    double a=27*p.x+8*p.z, b=43*p.x-11*p.z, c=16*p.x;
    double dx=27*cos(a)+21.5*cos(b)-4*sin(c), dz=8*cos(a)-5.5*cos(b);
    *normal=unit((V){-amplitude*dx,1,-amplitude*dz});
    return amplitude*(sin(a)+.5*sin(b)+.25*cos(c));
}

typedef struct { V dir, torque; double effective, value; } Constraint;
typedef struct { Constraint normal,side,along; double target; int index; } Contact;
static Constraint constraint(Axes a,V r,V direction) {
    V torque=cross(r,direction);
    return (Constraint){direction,torque,1/(1/mass+dot(torque,invI(a,torque))),0};
}
static double speed(Body *b,Axes a,Constraint *c) {
    return dot(b->v,c->dir)+dot(invI(a,b->L),c->torque);
}
static void solve(Body *b,Axes a,Constraint *c,double target,double min,double max) {
    double next=clamp(c->value+(target-speed(b,a,c))*c->effective,min,max);
    double change=next-c->value;
    b->v=add(b->v,mul(c->dir,change/mass));
    b->L=add(b->L,mul(c->torque,change));
    c->value=next;
}

typedef struct {
    double start, duration; // ms; optionally relative to first wood strike
    V point, force;          // body point relative to COM, peak force in world N
    double foot, onStrike, shape; // half-sine, flat or sampled
    double slide, rise; // travel along the kick during contact, in deck axes
} Pulse;
typedef struct {
    V p,v,L; Q q;
    double amplitude, rolling, restitution, gravity;
    V wind;
    double density;
    double riderMass, gripUntil;
    V riderOffset;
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
} Frame;
static Pulse pulses[16];
static Initial initial;
static Frame frames[3201];
static double curves[2][3200];
EXPORT(curve) double *curve(int foot) { return curves[foot]; }
EXPORT(inputs) Pulse *inputs(void) { return pulses; }
EXPORT(state) Initial *state(void) { return &initial; }
EXPORT(samples) Frame *samples(void) { return frames; }

// Projected Gauss-Seidel, unilateral normal impulse and separate lateral scrub
// and rolling resistance bounds. Alternate traversal to avoid axle-order bias.
typedef struct { double vx,vz,limit,impulse; V point; } Grip;
typedef struct { V point; double load; Constraint x,z; } Shoe;

static Constraint coupled(Axes a,V r,V axis) {
    Constraint c=constraint(a,r,axis);
    c.effective=1/(1/c.effective+1/initial.riderMass);
    return c;
}

// The returning feet share one rider velocity. Sliding and stopping a spinning
// deck consume the same friction budget at each foot, not a yaw correction.
static void gripShoe(Body *b,Axes a,Grip *rider,Shoe *shoe) {
    Constraint *x=&shoe->x,*z=&shoe->z;
    double jx=x->value+x->effective*(rider->vx-speed(b,a,x));
    double jz=z->value+z->effective*(rider->vz-speed(b,a,z));
    double limit=.8*shoe->load*dt;
    double norm=sqrt(jx*jx+jz*jz);
    if (norm>limit) { jx*=limit/norm; jz*=limit/norm; }
    V change={jx-x->value,0,jz-z->value};
    impulse(b,shoe->point,change);
    rider->vx-=change.x/initial.riderMass;
    rider->vz-=change.z/initial.riderMass;
    x->value=jx;
    z->value=jz;
}
static double contacts(Body *b,Axes a,double *closest,int *index,Grip *grip,Shoe *shoes) {
    Contact list[COUNT];
    int n=0;
    *closest=10;
    for (unsigned i=0;i<COUNT;i++) {
        V r=rotate(a,probes[i].center), p=add(b->p,r), normal;
        if (p.y > .06 && *closest < p.y-.04) continue;
        double h=surface(p,initial.amplitude,&normal);
        double gap=(p.y-h)*normal.y-probes[i].radius;
        if (gap<*closest) { *closest=gap; *index=i; }
        if (gap>.00001) continue;
        r=sub(r,mul(normal,probes[i].radius));
        V lateral=cross(a.x,normal);
        if (dot(lateral,lateral)<1e-10) lateral=cross(a.z,normal);
        lateral=unit(lateral);
        Contact *c=&list[n++];
        c->index=i;
        c->normal=constraint(a,r,normal);
        c->side=constraint(a,r,lateral);
        c->along=constraint(a,r,cross(normal,lateral));
        double vn=speed(b,a,&c->normal);
        double bounce=vn<-.35 ? -vn*(i<4 ? .12 : initial.restitution) : 0;
        double bias=clamp(-.15*(gap+.00005)/dt,0,.3);
        c->target=bounce>bias ? bounce : bias;
    }
    // No-slip longitudinal constraint at the loaded center of pressure. The
    // rider carries inertia, not an imposed speed. Equal and opposite impulse
    // on the rider, bounded by shoe/grip friction under the actual normal load.
    Constraint traction=constraint(a,grip->point,(V){1,0,0});
    if (grip->limit>0) traction.effective=1/(1/traction.effective+1/initial.riderMass);
    if (shoes) for (int i=0;i<2;i++) {
        shoes[i].x=coupled(a,shoes[i].point,(V){1,0,0});
        shoes[i].z=coupled(a,shoes[i].point,(V){0,0,1});
    }
    for (int k=0;k<10;k++) {
      if (shoes) {
        gripShoe(b,a,grip,&shoes[k%2]);
        gripShoe(b,a,grip,&shoes[1-k%2]);
      } else if (grip->limit>0) {
        double previous=traction.value;
        solve(b,a,&traction,grip->vx,-grip->limit,grip->limit);
        grip->vx-=(traction.value-previous)/initial.riderMass;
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
    grip->impulse=traction.value;
    double sum=0;
    for (int j=0;j<n;j++) sum+=list[j].normal.value;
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
        V r=mul(a.x,.18*i);
        r=sub(r,mul(a.y,.037));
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
    // Estimated upright Cd*A of 0.50 m². Apply drag through the COM:
    // no assumed aerodynamic moment without a body posture model.
    if (initial.density>0) {
        V flow=sub(initial.wind,r->v);
        double drag=.5*initial.density*.50*sqrt(dot(flow,flow));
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
static void balance(Body *b,Axes a,Rider *r,Shoe shoes[2],double blend) {
    double total=shoes[0].load+shoes[1].load;
    if (total<=0) return;
    V target=sub(r->p,b->p);
    target.x-=6*r->L.z/total;
    target.z+=6*r->L.x/total;
    V span=sub(shoes[0].point,shoes[1].point);
    V offset=sub(target,shoes[1].point);
    V along={a.x.x,0,a.x.z}, across={a.z.x,0,a.z.z};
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

// A frame stores pose before drift and momenta after the contact solve. Resume
// there, without applying the touchdown reaction twice or flattening the board.
EXPORT(simulate) double simulate(int count,int end,int resume) {
    if (count<0 || count>16 || end<resume || end>3200 || resume<0) return -2;
    Body b={initial.p,initial.v,initial.L,initial.q};
    Rider rider={add(initial.p,initial.riderOffset),initial.v,{0}};
    Grip grip={.vx=initial.v.x};
    double strike=-1;
    if (resume) {
        Frame f=frames[resume];
        Axes a=axes(f.q);
        b=(Body){sub(f.position,mul(a.y,deck)),f.velocity,f.momentum,f.q};
        drift(&b,a);
        rider=f.rider;
        rider.p=add(rider.p,mul(rider.v,dt));
    }
    for (int step=resume ? resume*2+1 : 0;step<=end*2;step++) {
        double ms=step*.5;
        Axes a=axes(b.q);
        V position=add(b.p,mul(a.y,deck));
        double left=0,right=0;
        V pressure={0}, push[2]={0};
        Shoe shoes[2]={0};
        b.v.y-=initial.gravity*dt;
        V airForce={0},airTorque={0};
        air(&b,a,&airForce,&airTorque);
        if (initial.riderMass>0) riderFlight(&rider);
        for (int i=0;i<count;i++) {
            Pulse p=pulses[i];
            if (p.onStrike && strike<0) continue;
            double elapsed=ms+.25-p.start-(p.onStrike ? strike : 0);
            if (elapsed<0 || elapsed>=p.duration) continue;
            int side=p.foot==0 ? 0 : 1;
            double factor=p.shape==2 ? curves[side][(int)(elapsed*2)] :
                          p.shape==1 ? 1 : sin(pi*elapsed/p.duration);
            V force=mul(p.force,factor);
            if (p.slide) {
                double u=elapsed/p.duration-.5;
                p.point.x+=u*p.slide;
                p.point.y+=u*p.rise;
            }
            V r=rotate(a,p.point);
            shoes[side].point=r;
            shoes[side].load-=force.y;
            push[side]=add(push[side],force);
            if (resume) continue;
            V j=mul(force,dt);
            impulse(&b,r,j);
            if (initial.riderMass>0) react(&rider,add(b.p,r),j);
            pressure=add(pressure,mul(r,-force.y));
            if (p.foot==0) left-=force.y; else right-=force.y;
        }
        double gap;
        int index=0;
        grip.limit=initial.riderMass>0 && ms<initial.gripUntil ? .8*(left+right)*dt : 0;
        if (grip.limit>0) grip.point=mul(pressure,1/(left+right));
        // During drive the planted shoes follow the deck longitudinally.
        // At landing seed their shared friction solve with the incoming COM
        // velocity, including flight drag, flick and catch reactions.
        if (resume) {
            double blend=clamp((ms-resume-80)/200,0,1);
            if (blend>0) balance(&b,a,&rider,shoes,blend*blend*(3-2*blend));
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
        }
        double normal=contacts(&b,a,&gap,&index,&grip,resume ? shoes : 0);
        if (resume) {
            for (int i=0;i<2;i++) {
                V j={shoes[i].x.value,0,shoes[i].z.value};
                react(&rider,add(b.p,shoes[i].point),j);
            }
        } else if (grip.limit>0) {
            react(&rider,add(b.p,grip.point),(V){grip.impulse,0,0});
        }
        if (strike<0 && index>=4 && gap<=.00001 && normal>0) strike=ms;
        if (step%2==0) {
            for (int i=0;i<2;i++) {
                if (resume) {
                    push[i].x+=shoes[i].x.value/dt;
                    push[i].z+=shoes[i].z.value/dt;
                } else if (grip.limit>0) {
                    // Split the single preload traction impulse by pressure,
                    // preserving its net force and moment at the shared center.
                    push[i].x+=grip.impulse/dt*shoes[i].load/(left+right);
                }
            }
            V offset=mul(a.y,deck);
            frames[step/2]=(Frame){position,b.q,b.v,b.L,left,right,gap,index,normal,airForce,airTorque,
                sub(shoes[0].point,offset),sub(shoes[1].point,offset),
                push[0].x,push[0].z,push[1].x,push[1].z,rider};
        }
        if (initial.riderMass>0) rider.p=add(rider.p,mul(rider.v,dt));
        drift(&b,a);
    }
    return strike;
}
