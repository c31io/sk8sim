// Columns are dimensionless derivatives of the same normalized residuals.
// One workspace per simulation instance; no per-iteration allocations.
// Up to two independent load components per grid cell. Refinement uses
// eight controls per connected component (at most every other cell).
enum { columns=4*maxPulses+1, rows=16*maxPulses };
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

// Condense a leg at one collocation point. Hold the current pelvis and
// knee plane in the COM frame, not in the board frame. A change to the
// pressure track then changes reach, knee flexion and both moment arms.
// The next full articulation pass updates the plane and inertial loads.
MATH(acos);
typedef struct {
    V hip, pole, ankleFromPad, kneeInertia, ankleInertia;
    double thigh,shin;
} Support;
static Support supports[3*maxPulses];
static double demand[4];
EXPORT(supports) Support *supportData(void) { return supports; }
EXPORT(demand) double *supportDemand(int i,double t,double u) {
    Support s=supports[i];
    Pulse p=pulses[i/3];
    Frame *f=frames+(int)t;
    double w=t-(int)t;
    p.point.x+=p.slide*(u-.5);
    p.point.y+=p.rise*(u-.5)-deck;
    V before=add(sub(f->position,f->rider.p),rotate(axes(f->q),p.point));
    f++;
    V after=add(sub(f->position,f->rider.p),rotate(axes(f->q),p.point));
    V pad=add(before,mul(sub(after,before),w));
    V ankle=add(pad,s.ankleFromPad);
    V link=sub(ankle,s.hip);
    double d=sqrt(dot(link,link));
    V axis=mul(link,1/d);
    double h=(s.thigh*s.thigh+d*d-s.shin*s.shin)/(2*d);
    V side=unit(sub(s.pole,mul(axis,dot(s.pole,axis))));
    V knee=add(s.hip,add(mul(axis,h),mul(side,sqrt(clamp(s.thigh*s.thigh-h*h,0,1)))));
    V force=mul(p.force,sin(pi*u));
    V ankleMoment=add(s.ankleInertia,cross(sub(pad,ankle),force));
    V kneeMoment=add(s.kneeInertia,cross(sub(pad,knee),force));
    demand[0]=d-s.thigh-s.shin;
    demand[1]=acos(clamp((d*d-s.thigh*s.thigh-s.shin*s.shin)/(2*s.thigh*s.shin),-1,1));
    demand[2]=dot(kneeMoment,cross(axis,side));
    demand[3]=sqrt(dot(ankleMoment,ankleMoment));
    return demand;
}
