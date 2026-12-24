#pragma once
// Freestanding wasm. Keep the renderer’s x,y,z,w convention and short arcs.
namespace rider {
constexpr double pi=3.141592653589793, rad=pi/180, inf=__builtin_inf();
#define IMPORT(name) __attribute__((import_module("math"),import_name(#name))) double name
IMPORT(sin)(double); IMPORT(cos)(double); IMPORT(tan)(double); IMPORT(tanh)(double);
IMPORT(asin)(double); IMPORT(acos)(double); IMPORT(atan)(double); IMPORT(atan2)(double,double);
IMPORT(exp)(double); IMPORT(pow)(double,double);
IMPORT(hypot)(double,double);
__attribute__((import_module("math"),import_name("hypot"))) double hypot(double,double,double);
#undef IMPORT
inline double sq(double x) { return x*x; }
inline double sqrt(double x) { return __builtin_sqrt(x); }
inline double abs(double x) { return __builtin_fabs(x); }
inline double floor(double x) { return __builtin_floor(x); }
inline double ceil(double x) { return __builtin_ceil(x); }
inline int round(double x) { return int(floor(x+.5)); }
inline double sign(double x) { return (x>0)-(x<0); }
inline double min(double a,double b) { return __builtin_wasm_min_f64(a,b); }
inline double max(double a,double b) { return __builtin_wasm_max_f64(a,b); }
template<class... T> inline double min(double a,double b,T... tail) { return min(min(a,b),tail...); }
template<class... T> inline double max(double a,double b,T... tail) { return max(max(a,b),tail...); }
inline double clamp(double x,double lo,double hi) { return min(max(lo,x),hi); }
inline double mix(double a,double b,double t) { return a+(b-a)*t; }
inline double ease(double t) { return t<=0 ? 0 : t>=1 ? 1 : t*t*(3-2*t); }

template<typename T,int N> struct List {
    T data[N]; int length=0;
    T& operator[](int i) { return data[i]; }
    const T& operator[](int i) const { return data[i]; }
    T* begin() { return data; }
    T* end() { return data+length; }
    const T* begin() const { return data; }
    const T* end() const { return data+length; }
    explicit operator bool() const { return length!=0; }
    void clear() { length=0; }
    T& push(const T& v) {
        if (length==N) __builtin_trap();
        data[length]=v;
        return data[length++];
    }
};

struct Q;
struct V {
    double x,y,z;
    constexpr V(double x=0,double y=0,double z=0):x(x),y(y),z(z) {}
    double& operator[](int i) { return i==0 ? x : i==1 ? y : z; }
    double operator[](int i) const { return i==0 ? x : i==1 ? y : z; }
    V& set(double a,double b,double c) { x=a; y=b; z=c; return *this; }
    V& setY(double b) { y=b; return *this; }
    double getComponent(int i) const { return (*this)[i]; }
    V& setComponent(int i,double v) { (*this)[i]=v; return *this; }
    V clone() const { return *this; }
    V& copy(const V& v) { return *this=v; }
    V& fromArray(const double* a,int i=0) { return set(a[i],a[i+1],a[i+2]); }
    void toArray(double* a,int i=0) const { a[i]=x; a[i+1]=y; a[i+2]=z; }
    V& addVectors(const V& a,const V& b) { return set(a.x+b.x,a.y+b.y,a.z+b.z); }
    V& subVectors(const V& a,const V& b) { return set(a.x-b.x,a.y-b.y,a.z-b.z); }
    V& add(const V& v) { return addVectors(*this,v); }
    V& sub(const V& v) { return subVectors(*this,v); }
    V& addScaledVector(const V& v,double k) { return set(x+v.x*k,y+v.y*k,z+v.z*k); }
    V& multiplyScalar(double k) { return set(x*k,y*k,z*k); }
    V& divideScalar(double k) { return multiplyScalar(1/k); }
    V& negate() { return set(-x,-y,-z); }
    double dot(const V& v) const { return x*v.x+y*v.y+z*v.z; }
    V& crossVectors(const V& a,const V& b) { return set(a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x); }
    V& cross(const V& v) { return crossVectors(*this,v); }
    double lengthSq() const { return dot(*this); }
    double length() const { return sqrt(lengthSq()); }
    V& normalize() { double d=length(); return divideScalar(d ? d : 1); }
    V& setLength(double d) { return normalize().multiplyScalar(d); }
    double distanceToSquared(const V& v) const { return sq(x-v.x)+sq(y-v.y)+sq(z-v.z); }
    double distanceTo(const V& v) const { return sqrt(distanceToSquared(v)); }
    double angleTo(const V& v) const {
        double d=sqrt(lengthSq()*v.lengthSq());
        return d==0 ? pi/2 : acos(clamp(dot(v)/d,-1,1));
    }
    V& lerpVectors(const V& a,const V& b,double t) { return set(mix(a.x,b.x,t),mix(a.y,b.y,t),mix(a.z,b.z,t)); }
    V& lerp(const V& b,double t) { return lerpVectors(*this,b,t); }
    V& applyQuaternion(const Q& q);
    V& applyAxisAngle(const V& axis,double a);
};
constexpr V X(1,0,0),Y(0,1,0),Z(0,0,1);
struct Q {
    double x,y,z,w;
    constexpr Q(double x=0,double y=0,double z=0,double w=1):x(x),y(y),z(z),w(w) {}
    Q& set(double a,double b,double c,double d) { x=a; y=b; z=c; w=d; return *this; }
    Q& identity() { return set(0,0,0,1); }
    Q& invert() { return set(-x,-y,-z,w); }
    Q clone() const { return *this; }
    Q& copy(const Q& q) { return *this=q; }
    Q& fromArray(const double* a,int i=0) { return set(a[i],a[i+1],a[i+2],a[i+3]); }
    void toArray(double* a,int i=0) const { a[i]=x; a[i+1]=y; a[i+2]=z; a[i+3]=w; }
    double dot(const Q& q) const { return x*q.x+y*q.y+z*q.z+w*q.w; }
    double angleTo(const Q& q) const { return 2*acos(abs(clamp(dot(q),-1,1))); }
    Q& normalize() {
        double d=sqrt(dot(*this));
        if (!d) return identity();
        const double s=1/d;
        return set(x*s,y*s,z*s,w*s);
    }
    Q& multiplyQuaternions(const Q& a,const Q& b) {
        return set(a.x*b.w+a.w*b.x+a.y*b.z-a.z*b.y,a.y*b.w+a.w*b.y+a.z*b.x-a.x*b.z,
                   a.z*b.w+a.w*b.z+a.x*b.y-a.y*b.x,a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z);
    }
    Q& multiply(const Q& b) { return multiplyQuaternions(*this,b); }
    Q& premultiply(const Q& a) { return multiplyQuaternions(a,*this); }
    Q& setFromAxisAngle(const V& axis,double a) {
        double s=sin(.5*a);
        return set(axis.x*s,axis.y*s,axis.z*s,cos(.5*a));
    }
    Q& setFromEulerYXZ(double a,double b,double c) {
        const double u=cos(a/2),v=cos(b/2),t=cos(c/2),i=sin(a/2),j=sin(b/2),k=sin(c/2);
        return set(i*v*t+u*j*k,u*j*t-i*v*k,u*v*k-i*j*t,u*v*t+i*j*k);
    }
    Q& setFromUnitVectors(const V& a,const V& b) {
        double d=a.dot(b)+1;
        if (d<1e-8) {
            if (abs(a.x)>abs(a.z)) set(-a.y,a.x,0,0);
            else set(0,-a.z,a.y,0);
        } else {
            V c=V().crossVectors(a,b);
            set(c.x,c.y,c.z,d);
        }
        return normalize();
    }
    Q& setFromBasis(const V& a,const V& b,const V& c) {
        const double trace=a.x+b.y+c.z;
        if (trace>0) {
            double s=.5/sqrt(trace+1);
            return set((b.z-c.y)*s,(c.x-a.z)*s,(a.y-b.x)*s,.25/s);
        }
        if (a.x>b.y && a.x>c.z) {
            double s=2*sqrt(1+a.x-b.y-c.z);
            return set(.25*s,(b.x+a.y)/s,(c.x+a.z)/s,(b.z-c.y)/s);
        }
        if (b.y>c.z) {
            double s=2*sqrt(1+b.y-a.x-c.z);
            return set((b.x+a.y)/s,.25*s,(c.y+b.z)/s,(c.x-a.z)/s);
        }
        double s=2*sqrt(1+c.z-a.x-b.y);
        return set((c.x+a.z)/s,(c.y+b.z)/s,.25*s,(a.y-b.x)/s);
    }
    Q& slerp(Q q,double t) {
        double d=dot(q),s=1-t;
        if (d<0) { d=-d; q.set(-q.x,-q.y,-q.z,-q.w); }
        if (d<.9995) {
            const double theta=acos(d),scale=sin(theta);
            s=sin(s*theta)/scale; t=sin(t*theta)/scale;
        }
        set(x*s+q.x*t,y*s+q.y*t,z*s+q.z*t,w*s+q.w*t);
        return d<.9995 ? *this : normalize();
    }
    Q& slerpQuaternions(const Q& a,const Q& b,double t) { return copy(a).slerp(b,t); }
};
inline V& V::applyQuaternion(const Q& q) {
    const double a=2*(q.y*z-q.z*y), b=2*(q.z*x-q.x*z), c=2*(q.x*y-q.y*x);
    return set(x+q.w*a+q.y*c-q.z*b,y+q.w*b+q.z*a-q.x*c,z+q.w*c+q.x*b-q.y*a);
}
inline V& V::applyAxisAngle(const V& axis,double a) { return applyQuaternion(Q().setFromAxisAngle(axis,a)); }
}
