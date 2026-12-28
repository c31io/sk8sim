// Columns are dimensionless derivatives of the same normalized residuals.
// One workspace per simulation instance; no per-iteration allocations.
// Up to two independent load components per grid cell. Refinement uses
// eight controls per connected component (at most every other cell).
enum { columns=4*maxPulses+1, rows=24*maxPulses };
EXPORT(rowCount) int rowCount(void) { return rows; }
EXPORT(columnCount) int columnCount(void) { return columns; }
static double J[columns][rows], residual[rows], bounds[columns][2], step[columns];
EXPORT(jacobian) double *jacobian(void) { return J[0]; }
EXPORT(errors) double *errors(void) { return residual; }
EXPORT(bounds) double *limits(void) { return bounds[0]; }

// Damped normal equations. Fix saturated controls and re-solve for the
// others: simply clipping the answer loses terminal momentum constraints.
EXPORT(direction) double *direction(int n,int m,double damping) {
    if (n<1 || n>columns || m<1 || m>rows) return 0;
    static double gram[columns][columns], a[columns][columns];
    double rhs[columns], b[columns];
    int held[columns];
    for (int i=0;i<n;i++) held[i]=0;
    for (int i=0;i<n;i++) {
        double v=0;
        for (int k=0;k<m;k++) v-=residual[k]*J[i][k];
        rhs[i]=v;
        for (int j=0;j<=i;j++) {
            v=i==j ? damping : 0;
            for (int k=0;k<m;k++) v+=J[i][k]*J[j][k];
            gram[i][j]=gram[j][i]=v;
        }
    }
    for (;;) {
        // Cholesky with reciprocal diagonals and simultaneous forward solve.
        for (int i=0;i<n;i++) {
            if (held[i]) continue;
            b[i]=rhs[i];
            double diagonal=gram[i][i];
            for (int j=0;j<n;j++) if (held[j]) b[i]-=gram[i][j]*step[j];
            for (int j=0;j<i;j++) if (!held[j]) {
                double x=gram[i][j];
                for (int k=0;k<j;k++) if (!held[k]) x-=a[i][k]*a[j][k];
                a[i][j]=x*=a[j][j];
                b[i]-=x*b[j];
                diagonal-=x*x;
            }
            a[i][i]=1/sqrt(diagonal);
            b[i]*=a[i][i];
        }
        for (int i=n-1;i>=0;i--) if (!held[i]) {
            step[i]=b[i]*a[i][i];
            for (int j=0;j<i;j++) if (!held[j]) b[j]-=a[i][j]*step[i];
        }
        int changed=0;
        for (int i=0;i<n;i++) {
            double x=clamp(step[i],bounds[i][0],bounds[i][1]);
            if (!held[i] && x!=step[i]) { held[i]=changed=1; step[i]=x; }
        }
        if (!changed) return step;
    }
}

// Local response to displacement of the pressure track in the rider COM
// frame. collocate() projects the complete skeleton for the value and the
// three columns; no fixed hip, bend plane or inverse leg solve here.
typedef struct { V closure,angles,knee,ankle,axis; } Posture;
typedef struct {
    V kneeInertia,ankleInertia,low,high;
    Posture nominal,dx,dy,dz;
    V axis[3];
    double preload[3],positive[3],negative[3];
} Support;
static Support supports[3*maxPulses];
static V reference[3*maxPulses];
static double demand[10];
EXPORT(supports) Support *supportData(void) { return supports; }
EXPORT(supportSize) int supportSize(void) { return sizeof(Support)/sizeof(double); }
EXPORT(demand) double *supportDemand(int i,double t,double u,int anchor,double dx,double dz) {
    const Support *s=supports+i;
    Pulse p=pulses[i/3];
    Frame *f=frames+(int)t;
    double w=t-(int)t;
    p.point=pressurePoint(p,u);
    p.point.y-=deck;
    Axes a=axes(f->q);
    V before=add(sub(f->position,f->rider.p),rotate(a,p.point));
    V after=add(sub(f[1].position,f[1].rider.p),rotate(axes(f[1].q),p.point));
    V pad=add(before,mul(sub(after,before),w));
    if (p.shape==sliding) {
        before=add(sub(f->position,f->rider.p),f->leftPoint);
        after=add(sub(f[1].position,f[1].rider.p),f[1].leftPoint);
        pad=add(before,mul(sub(after,before),w));
    }
    // Subtract the pressure shift within the shoe before projecting
    // joint motion. Restore it only for the contact moments below.
    V offset=add(mul(a.x,dx),mul(a.z,dz));
    pad=sub(pad,offset);
    if (anchor) reference[i]=pad;
    V d=sub(pad,reference[i]);
    #define predict(field) add(s->nominal.field,rotate((Axes){s->dx.field,s->dy.field,s->dz.field},d))
    V gap=predict(closure), angles=predict(angles);
    V force=mul(p.force,envelope(p,u));
    if (p.shape==passive || toeDriven(p)) {
        // Shear is solved in the integrator, not a shooting control.
        const Frame *next=f+1;
        force.x=p.foot ? f->rightX+w*(next->rightX-f->rightX) : f->leftX+w*(next->leftX-f->leftX);
        force.z=p.foot ? f->rightZ+w*(next->rightZ-f->rightZ) : f->leftZ+w*(next->leftZ-f->leftZ);
        if (toeDriven(p)) force.y=-(p.foot ? f->right+w*(next->right-f->right) : f->left+w*(next->left-f->left));
    }
    double twist=p.foot ? f->rightTwist : f->leftTwist;
    double next=p.foot ? f[1].rightTwist : f[1].leftTwist;
    V couple=mul(a.y,twist+w*(next-twist));
    V ankleMoment=add(add(s->ankleInertia,couple),cross(add(predict(ankle),offset),force));
    V kneeMoment=add(add(s->kneeInertia,couple),cross(add(predict(knee),offset),force));
    V axis=unit(predict(axis));
    #undef predict
    V limits={clamp(angles.x,s->low.x,s->high.x),clamp(angles.y,s->low.y,s->high.y),clamp(angles.z,s->low.z,s->high.z)};
    V excess=sub(angles,limits);
    demand[0]=sqrt(dot(gap,gap));
    demand[1]=sqrt(dot(excess,excess));
    demand[2]=dot(kneeMoment,axis);
    demand[3]=sqrt(dot(ankleMoment,ankleMoment));
    demand[4]=angles.x;
    demand[5]=angles.y;
    demand[6]=angles.z;
    for (int j=0;j<3;j++) {
        const double active=dot(s->axis[j],ankleMoment)+s->preload[j];
        demand[7+j]=active/(active>=0 ? s->positive[j] : s->negative[j]);
    }
    return demand;
}
