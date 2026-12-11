#include "HBVehicleContact.h"
#include <math.h>
#include <float.h>
static int hb12_finite(float x) { return x==x && x<=FLT_MAX && x>=-FLT_MAX; }
static int hb12_vec(const float a[3]) {
 return hb12_finite(a[0]) && hb12_finite(a[1]) && hb12_finite(a[2]);
}
static float hb12_dot(const float a[3],const float b[3]) {
 return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}
static int hb12_unit(const float a[3],float n[3]) {
 float len; int i;
 if(!hb12_vec(a))return 0;
 len=sqrtf(hb12_dot(a,a));if(!hb12_finite(len)||len<0.5f)return 0;
 for(i=0;i<3;i++)n[i]=a[i]/len;
 return 1;
}
/* Ray through the actual surface sample, clipped to oriented hull in local space.
 * Reject a sample outside the slice; no extrapolation of an infinite face. */
float hbv12_local_depth(const float p[3],const float normal[3],const float h[3],float ceiling) {
 float n[3],lo=-FLT_MAX,hi=FLT_MAX;int i;
 if(!hb12_vec(p)||!hb12_vec(h)||!hb12_unit(normal,n)||!hb12_finite(ceiling)||ceiling<0)return -1;
 for(i=0;i<3;i++){
  float a,b,t;
  if(h[i]<=0)return -1;
  if(fabsf(n[i])<1e-6f){if(fabsf(p[i])>h[i]+0.001f)return -1;continue;}
  a=(-h[i]-p[i])/n[i];b=(h[i]-p[i])/n[i];
  if(a>b){t=a;a=b;b=t;}
  if(a>lo)lo=a;if(b<hi)hi=b;
  if(lo>hi+0.001f)return -1;
 }
 if(hi<-0.001f||lo>0.001f)return -1;
 if(lo>=0)return 0;
 return -lo<ceiling?-lo:ceiling;
}
/* Radius-aware support on an actual upward-facing patch. */
float hbv12_wheel_length(const float delta[3],const float down0[3],const float normal[3],float radius,float max_length) {
 float d[3],n[3],align,l;
 if(!hb12_vec(delta)||!hb12_unit(down0,d)||!hb12_unit(normal,n)||!hb12_finite(radius)||!hb12_finite(max_length)||radius<=0||max_length<=0)return -1;
 align=-hb12_dot(d,n);if(n[2]<0.35f||align<0.45f)return -1;
 l=(hb12_dot(delta,n)-radius)/align;
 if(!hb12_finite(l)||l<0||l>max_length)return -1;
 return l;
}
/* Position-only recovery budget. Never add velocity, never bypass existing
 * manifold correction; only increase budget for coherent, slow, deep contact. */
float hbv12_recovery_limit(float base,float depth,float speed,int coherent) {
 float extra;
 if(!hb12_finite(base)||base<=0||!hb12_finite(depth)||!hb12_finite(speed)||speed<0||!coherent||depth<0.20f||speed>1.5f)return base;
 extra=(depth-0.20f)*0.10f;
 if(extra>0.025f)extra=0.025f;
 return base+extra;
}
