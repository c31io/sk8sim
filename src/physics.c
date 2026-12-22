// SI units. +X is the nose (left foot), +Y up, +Z toe side. No articulated rider.
#define EXPORT(name) __attribute__((export_name(#name)))
#define MATH(name) __attribute__((import_module("math"), import_name(#name))) double name(double)
MATH(sin); MATH(cos); MATH(asin); MATH(atan);
#define sqrt __builtin_sqrt
#define absd __builtin_fabs

static const double pi = 3.141592653589793, g = 9.81, dt = .001;
static const double rider = 65, height = 1.70, mass = 2.25;
static const double axle = .18, track = .076, wheel = .027, truck = .055;
static const double pitchI = .115, rollI = .012, yawI = .124;
enum Trick { HIPPIE, OLLIE, KICK, HEEL, FS, BS };
enum Stance { REGULAR, SWITCH, FAKIE, NOLLIE };

typedef struct {
    double x, y, pitch, roll, yaw, left, right, speed;
} Frame;
static Frame frames[1400];
// All times in this header are sample indices (ms).
static struct {
    double snap, release, land, direction, end, leftX, leftZ, rightX, rightZ;
    double jumpImpulse, spinImpulse, spinArm, guideImpulse, boardVz, clearance;
} run;
EXPORT(samples) Frame *samples(void) { return frames; }
EXPORT(summary) void *summary(void) { return &run; }

// Wheel-radius-filtered corrugations, two distinct tracks. Fixed in world space.
static double road(double x, double z, int rough) {
    if (!rough) return 0;
    return .0028 * sin(34*x + 9*z) + .0016 * sin(53*x - 14*z) + .001 * cos(17*x);
}

typedef struct { double y, pitch, roll; } Support;
static Support support(double x, int rough) {
    double a = road(x+axle, track, rough), b = road(x+axle, -track, rough);
    double c = road(x-axle, track, rough), d = road(x-axle, -track, rough);
    return (Support){wheel + truck + (a+b+c+d)/4, (a+b-c-d)/(4*axle), (b+d-a-c)/(4*track)};
}

// Lowest wheel clearance under Ry(yaw) Rz(pitch) Rx(roll), also used by the renderer.
static double gap(Frame f, int rough) {
    double lowest = 10;
    for (int i = -1; i <= 1; i += 2) for (int j = -1; j <= 1; j += 2) {
        double y = -truck*cos(f.roll) - j*track*sin(f.roll);
        double z = -truck*sin(f.roll) + j*track*cos(f.roll);
        double x = i*axle*cos(f.pitch) - y*sin(f.pitch);
        double h = f.y + i*axle*sin(f.pitch) + y*cos(f.pitch) - wheel;
        h -= road(f.x + x*cos(f.yaw) + z*sin(f.yaw), z*cos(f.yaw) - x*sin(f.yaw), rough);
        if (h < lowest) lowest = h;
    }
    return lowest;
}

static double pulse(double u) { return u <= 0 || u >= 1 ? 0 : sin(pi*u); }
// Double integral of a unit-impulse half sine (duration w), with free drift after w.
static double response(double t, double w) {
    if (t < 0) return 0;
    return t >= w ? t - w/2 : (t - w*sin(pi*t/w)/pi)/2;
}

EXPORT(simulate) int simulate(int trick, int stance, int rough) {
    int dir = stance == SWITCH || stance == FAKIE ? -1 : 1;
    int end = stance == SWITCH || stance == NOLLIE ? 1 : -1;
    int jump = trick == HIPPIE, flip = trick == KICK || trick == HEEL;
    int shove = trick == FS || trick == BS;
    double tip = end > 0 ? .415 : .390, rise = end > 0 ? .052 : .039;
    double popX = jump ? axle : tip - .058;
    double guideX = jump ? axle : flip ? .111 : shove ? .154 : .130;
    double guideZ = trick == KICK ? -.030 : trick == HEEL ? .032 : 0;
    double yawSign = (trick == FS ? 1 : -1) * (stance == SWITCH ? -1 : 1);
    double popZ = shove ? -.036*end*yawSign : 0;
    double loadTime = .28, weight = rider*g;
    double targetRise = height * (flip ? .152 : shove ? .112 : .136);
    double jumpV = sqrt(2*g*(targetRise + (jump ? 0 : .085)));
    double x = 0, speed = 3.6;
    int snap = (int)(loadTime*1000 + .5);
    run.snap = snap;
    run.direction = dir;
    run.end = jump ? 0 : end;
    run.leftX = end > 0 ? popX : guideX;
    run.rightX = end > 0 ? -guideX : -popX;
    run.leftZ = end > 0 ? popZ : guideZ;
    run.rightZ = end > 0 ? guideZ : popZ;

    // Rotate about the loaded axle until the underside of the kick hits the floor.
    double arm = tip - axle, lift = truck + rise - .006;
    double angle = atan(lift/arm) + asin(wheel/sqrt(arm*arm + lift*lift));
    double pivotI = pitchI + mass*(axle*axle + truck*truck);
    double contactArm = tip*cos(angle) + (rise-.006)*sin(angle);
    double tipRate = arm*cos(angle) + lift*sin(angle);
    double cmRate = axle*cos(angle) - truck*sin(angle);
    double hit = (1 + (rough ? .32 : .46))*tipRate / (1/mass + contactArm*contactArm/pitchI);
    double afterHit = 1 - hit*contactArm/pitchI;
    double lead = .31; // Guide foot slides toward the raised kick.
    double releaseHeight = axle*sin(angle) - truck*(1-cos(angle));
    double vz = sqrt(2*g*(targetRise - releaseHeight));
    double flight = (vz + sqrt(vz*vz + 2*g*releaseHeight))/g;
    // Solve linear and angular impulse balances together: guide levels the deck by touchdown.
    double omega = (vz + pitchI*angle/(mass*lead*flight)) /
        (cmRate + hit/mass - pitchI*afterHit/(mass*lead));
    int duration = jump ? 0 : (int)(2000*angle/omega + .5);
    int release = snap + duration;
    double snapTime = duration*dt;
    double snapPeak = 0, guideImpulse = 0;
    if (!jump) {
        omega = 2*angle/snapTime;
        guideImpulse = pitchI*(omega*afterHit + angle/flight)/lead;
        vz = (cmRate + hit/mass)*omega - guideImpulse/mass;
        snapPeak = pi*pivotI*omega/(2*snapTime*(popX-axle));
    }
    run.release = release;
    run.guideImpulse = guideImpulse;
    // The preparatory half sine supplies the remaining jump impulse after the snap.
    double unload = .035;
    run.jumpImpulse = rider*jumpV + weight*(snapTime + unload/2) - snapPeak*2*snapTime/pi;
    double loadPeak = pi*run.jumpImpulse/(2*loadTime);
    double leftShare = -run.rightX/(run.leftX-run.rightX); // Centered static resultant.
    double lastVertical = 0, impactV = 0;
    for (int i = 0; i <= release; i++) {
        double t = i*dt, s = (i-snap)*dt;
        Support b = support(x, rough);
        double load = weight*(s < -unload ? 1 : s < 0 ? -s/unload : 0) + loadPeak*pulse(t/loadTime);
        double pop = jump ? 0 : snapPeak*pulse(s/snapTime);
        double tilt = jump ? 0 : omega*response(s,snapTime);
        double y = b.y + axle*sin(tilt) - truck*(1-cos(tilt));
        frames[i] = (Frame){x,y,b.pitch-end*tilt,b.roll,0,
            load*leftShare + (end > 0 ? pop : 0), load*(1-leftShare) + (end < 0 ? pop : 0),speed};
        if (i == release) break;
        double next = x + dir*speed*dt;
        // Dissipate the positive part of the vertical kinetic energy gained at bumps.
        double axleX = x + end*axle;
        double vertical = (road(axleX+next-x,0,rough)-road(axleX,0,rough))/dt;
        double change = vertical*vertical - lastVertical*lastVertical;
        if (change > 0) speed -= .23*change/(2*speed);
        lastVertical = vertical;
        impactV = .85*impactV + .15*vertical;
        speed -= (rough ? .046 : .014)*g*dt;
        x = next;
    }

    Frame start = frames[release];
    if (jump) flight = 2*jumpV/g;
    else vz += .16*impactV; // Residual from the loaded truck after wheel compliance.
    run.boardVz = jump ? 0 : vz;
    double turn = flip ? (trick == KICK ? -2 : 2)*pi : shove ? yawSign*pi : 0;
    double width = .14*flight, brake = .73*flight;
    run.spinArm = flip ? .094 : popX + guideX;
    run.spinImpulse = turn*(flip ? rollI : yawI)/(run.spinArm*brake);
    double rate = run.spinImpulse*run.spinArm/(flip ? rollI : yawI);
    double pitchRate = -end*(omega*afterHit - guideImpulse*lead/pitchI);
    double drag = (rough ? .046 : .014)*g;
    for (int i = release+1; i < (int)(sizeof(frames)/sizeof(Frame)); i++) {
        double t = (i-release)*dt;
        Frame f = start;
        f.left = f.right = 0;
        f.x += dir*speed*t;
        if (jump) {
            f.speed -= drag*t;
            f.x -= dir*drag*t*t/2;
            Support b = support(f.x, rough);
            f.y = b.y; f.pitch = b.pitch; f.roll = b.roll;
        } else {
            f.y += vz*t - g*t*t/2;
            f.pitch += pitchRate*t;
            double spin = rate*(response(t,width) - response(t-brake,width));
            if (flip) f.roll += spin;
            if (shove) f.yaw += spin;
        }
        frames[i] = f;
        double clearance = gap(f,rough);
        if (jump ? t >= flight : (g*t > vz && clearance <= 0)) {
            run.clearance = clearance;
            run.land = i;
            return i;
        }
    }
    return -1;
}
