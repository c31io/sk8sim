// Reduced leg on the snap interval. The stance is linearized about an
// articulated extension; the lever to the moving board is not frozen.
// All joint centers and the material velocity are relative to the rider.
typedef struct { V hip,knee,ankle,hinge,plantar,velocity; } LegSample;
typedef struct { V hip; double knee,ankle; } Effort;
static struct {
    double scale,travel,overlap;
    Effort knots[3];
    LegSample path[128];
} leg;
EXPORT(legDrive) double *legDrive(void) { return &leg.scale; }

// J maps joint rates to pad velocity. Under a reaction F the motors
// yield by -B^-1 J^T F. Solve J B^-1 J^T F = v_free - v_deck for grip,
// adding a small isotropic tread compliance. B in N m s/rad is assumed.
static V legForce(const Body *b,Axes a,V r,V center,V velocity,Pulse p,double elapsed,double forward,double sideways,V *strain) {
    const LegSample *s=&leg.path[(int)(elapsed*2)];
    const double u=elapsed/p.duration,w=1-u;
    const Effort *k=leg.knots;
    V hip=add(add(mul(k[0].hip,w*w),mul(k[1].hip,2*u*w)),mul(k[2].hip,u*u));
    hip.z*=leg.travel;
    const double knee=k[0].knee*w*w+k[1].knee*2*u*w+k[2].knee*u*u;
    const double ankle=k[0].ankle*w*w+k[1].ankle*2*u*w+k[2].ankle*u*u;
    // Resolve in the approach heading, not in the rotating deck.
    const Axes heading={{forward,0,sideways},{0,1,0},{-sideways,0,forward}};
    const Axes inverse={{forward,0,-sideways},{0,1,0},{sideways,0,forward}};
    V pad=rotate(inverse,sub(add(b->p,r),center));
    V h=sub(pad,s->hip),j=cross(s->hinge,sub(pad,s->knee)),l=cross(s->plantar,sub(pad,s->ankle));
    const double bh=60,bk=24,ba=8;
    V free=add(s->velocity,add(mul(cross(hip,h),1/bh),add(mul(j,knee/bk),mul(l,ankle/ba))));
    V contact=sub(add(b->v,cross(invI(a,b->L),r)),velocity);
    // Spring in series with each motor: displacement left in the spring
    // contributes to closing speed. Backward Euler with K = B / 2 ms.
    const double relaxation=.002/dt;
    V d=add(sub(free,rotate(inverse,contact)),mul(*strain,1/dt));
    *strain=(V){0};
    double slope[2];
    gripSlope(p.point.x,p.point.z,slope);
    V n=rotate(inverse,rotate(a,unit((V){slope[0],1,slope[1]})));
    if (dot(d,n)>=0) return (V){0};
    // [h]x [h]x^T = |h|² I - h h^T for the ball joint. The knee and
    // ankle each supply one column along their own instantaneous hinge.
    double diagonal=dot(h,h)/bh+1./6000;
    V x=add(mul(h,-h.x/bh),add(mul(j,j.x/bk),mul(l,l.x/ba)));
    V y=add(mul(h,-h.y/bh),add(mul(j,j.y/bk),mul(l,l.y/ba)));
    V z=add(mul(h,-h.z/bh),add(mul(j,j.z/bk),mul(l,l.z/ba)));
    x.x+=diagonal; y.y+=diagonal; z.z+=diagonal;
    V yz=cross(y,z);
    V force=mul((V){dot(yz,d),dot(cross(z,x),d),dot(cross(x,y),d)},1/((1+relaxation)*dot(x,yz)));
    const double pressure=-dot(force,n);
    if (pressure<=0) return (V){0};
    V shear=add(force,mul(n,pressure));
    const double size=dot(shear,shear),limit=.8*pressure;
    if (size>limit*limit) force=sub(mul(shear,limit/sqrt(size)),mul(n,pressure));
    *strain=mul((V){dot(x,force),dot(y,force),dot(z,force)},dt*relaxation);
    // Ramp motor recruitment, not a world-space force component. At
    // zero recruitment the leg cannot transmit even passive resistance.
    const double t=elapsed/leg.overlap;
    const double release=(elapsed-leg.overlap)/(p.duration-leg.overlap);
    const double gain=t<1 ? t*t*(3-2*t) : 1-release*release*release*release*release*(6-5*release);
    return mul(rotate(heading,force),leg.scale*gain);
}
