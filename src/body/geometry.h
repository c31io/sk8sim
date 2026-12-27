#pragma once
#include "core.h"

namespace rider {
// Same longitudinal kick and transverse concave used by the board hull.
double profile(double x,double z) {
    constexpr double kickStart=(7+2.125)*.0254+.006;
    const double bend=max(0,(abs(x)-kickStart)/((x>0 ? .415 : .390)-kickStart));
    const double kick=bend ? (x>0 ? .052 : .039)*pow(bend,1.55) : 0;
    return kick+.006*sq(z/railWidth)*(1-bend);
}
constexpr double endRadius=.1175;
static double endOffset(double x) { return x-clamp(x,-.2725,.2975); }
double halfWidth(double x) {
    const double r=endOffset(x)/endRadius;
    return railWidth*sqrt(max(0,1-r*r));
}

// Share the sampled outline with the renderer. The sole can straddle a
// rail even when no outline vertex lies exactly on it.
List<RimPoint,160> rim;
RimPoint outside,forefoot,toe,heel;
static double separation(const V& p) { return p.y-profile(p.x,p.z)-.006; }
static bool onDeck(const V& p) { return abs(p.z)<=halfWidth(p.x); }
double rimClearance(const V& position,const Q& rotation,const Q& inverse,double deckY,double scale,double length,V* lever,bool finite,double blend) {
    V origin=position,previous,crossing;
    origin.y-=deckY;
    origin.applyQuaternion(inverse);
    Q relative=Q().multiplyQuaternions(inverse,rotation);
    double gap=finite && !onDeck(origin) ? inf : separation(origin);
    if (lever) *lever=V();
    bool inside=false,first=true;
    for (const auto& p:rim) {
        V point(scale*p.x*length,0,p.z*length);
        point.applyQuaternion(relative).add(origin);
        const bool in=onDeck(point);
        const V* candidate=in ? &point : nullptr;
        if (!first && in!=inside) {
            double a=0,b=1;
            for (int n=0;n<12;++n) {
                double mid=(a+b)/2;
                crossing.lerpVectors(previous,point,mid);
                if (onDeck(crossing)==inside) a=mid;
                else b=mid;
            }
            if (!candidate || separation(crossing)<separation(*candidate)) candidate=&crossing;
        }
        if (candidate) {
            const double d=separation(*candidate);
            // Differentiate the same rounded minimum for the moving lever.
            if (blend && abs(d-gap)<blend) {
                double w=.5+.5*(gap-d)/blend;
                lever->multiplyScalar(1-w).addScaledVector(*candidate,w).addScaledVector(origin,-w);
                gap-=blend*w*w;
            } else if (d<gap) {
                gap=d;
                if (lever) lever->subVectors(*candidate,origin);
            }
        }
        previous=point; inside=in; first=false;
    }
    return gap;
}

V closestPoint(const V& a,const V& b,const V& p) {
    V ab=V().subVectors(b,a);
    const double t=clamp(ab.dot(V().subVectors(p,a))/ab.lengthSq(),0,1);
    return ab.multiplyScalar(t).add(a);
}

// Constrained closest pair on a ray and a finite leg segment. Parameterize
// the segment from its midpoint so the two endpoint tests are symmetric.
double segmentDistanceSq(const V& origin,const V& direction,const V& a,const V& b,V& near,V& obstacle) {
    const V center=V().addVectors(a,b).multiplyScalar(.5);
    const V axis=V().subVectors(b,a).normalize(),d=V().subVectors(origin,center);
    const double half=a.distanceTo(b)*.5, cosine=-direction.dot(axis),u=d.dot(direction),v=-d.dot(axis);
    const double det=abs(1-cosine*cosine),c=d.lengthSq();
    double s=cosine*v-u,t=cosine*u-v,dist;
    if (det && s>=0 && abs(t)<=half*det) {
        s*=1/det; t*=1/det;
        dist=s*(s+cosine*t+2*u)+t*(cosine*s+t+2*v)+c;
    } else {
        const bool positive=!det ? cosine<=0 : t>0;
        const bool start=det && s<0;
        t=positive ? half : -half;
        s=start && (cosine*u-v)>-half*det && (cosine*u-v)<=half*det ? 0 : max(0,-(cosine*t+u));
        if (start && !s) t=clamp(-v,-half,half);
        dist=-s*s+t*(t+2*v)+c;
    }
    near.copy(origin).addScaledVector(direction,s);
    obstacle.copy(center).addScaledVector(axis,t);
    return dist;
}
}
