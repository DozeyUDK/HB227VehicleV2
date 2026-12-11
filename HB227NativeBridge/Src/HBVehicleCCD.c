#include "HBVehicleCCD.h"
#include <math.h>
#include <float.h>
#define HBCCD_STACK 128
#define HBCCD_BUDGET 8192
typedef struct HBCCD_Interval { int node,outside;float lo,hi; } HBCCD_Interval;
static int hc_finite(float x){return x==x && x<=FLT_MAX && x>=-FLT_MAX;}
static float hc_dot(const float a[3],const float b[3]){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static float hc_min(float a,float b){return a<b?a:b;}
static float hc_max(float a,float b){return a>b?a:b;}
/* Clip [lo,hi] by d0+(d1-d0)*t >= bound. */
static int hc_clip(float d0,float d1,float bound,float* lo,float* hi){
 float slope=d1-d0,t;
 if(fabsf(slope)<1e-8f)return d0>=bound;
 t=(bound-d0)/slope;
 if(slope>0)*lo=hc_max(*lo,t);else *hi=hc_min(*hi,t);
 return *lo<=*hi;
}
float hbccd_sweep(HBCCD_Read read,void* context,int count,int outside,
 const float a[3],const float b[3],const HBCCD_Hull* hull,int* visits){
 HBCCD_Interval stack[HBCCD_STACK],cur,next[2],tmp;
 HBCCD_Node node;int top=0,i,j,ok[2],v=0;float best=2,d0,d1,r,n2;
 if(visits)*visits=0;
 if(!read||!a||!b||count<0)return -2;
 for(i=0;i<3;i++)if(!hc_finite(a[i])||!hc_finite(b[i]))return -2;
 if(!count)return outside?-1.f:0.f;
 cur.node=0;cur.outside=outside;cur.lo=0;cur.hi=1;stack[top++]=cur;
 while(top){
  cur=stack[--top];if(cur.lo>=best)continue;
  if(cur.node==-1){if(!cur.outside)best=cur.lo;continue;}
  if(cur.node<0||cur.node>=count||++v>HBCCD_BUDGET){if(visits)*visits=v;return -2;}
  if(!read(context,cur.node,&node)){if(visits)*visits=v;return -2;}
  n2=hc_dot(node.n,node.n);
  if(!hc_finite(n2)||n2<0.5f||n2>1.5f||!hc_finite(node.w))return -2;
  d0=hc_dot(node.n,a)-node.w;d1=hc_dot(node.n,b)-node.w;
  if(!hc_finite(d0)||!hc_finite(d1))return -2;
  r=0;
  if(hull){
   r=hull->margin*sqrtf(n2);
   for(j=0;j<3;j++)r+=hull->half[j]*fabsf(hc_dot(node.n,hull->axis[j]));
   if(!hc_finite(r)||r<0)return -2;
  }
  next[0]=cur;next[0].node=node.back;next[0].outside=cur.outside&&!node.csg;
  next[1]=cur;next[1].node=node.front;next[1].outside=cur.outside||node.csg;
  ok[0]=hc_clip(-d0,-d1,-r,&next[0].lo,&next[0].hi);
  ok[1]=hc_clip(d0,d1,-r,&next[1].lo,&next[1].hi);
  if(ok[0]&&ok[1]&&next[0].lo<next[1].lo){tmp=next[0];next[0]=next[1];next[1]=tmp;}
  /* The swap occurs only when both branches are valid. Near branch pops first. */
  for(i=0;i<2;i++)if(ok[i]){
   if(top>=HBCCD_STACK){if(visits)*visits=v;return -2;}
   stack[top++]=next[i];
  }
 }
 if(visits)*visits=v;
 return best<=1?best:-1.f;
}
int hbccd_hull(HBCCD_Hull* h,const float q0[4],const float q1[4],const float half[3]){
 float a[4],b[4],s=0,t=0,d=0,r=0,w,x,y,z;int i;
 if(!h||!q0||!q1||!half)return 0;
 for(i=0;i<4;i++){s+=q0[i]*q0[i];t+=q1[i]*q1[i];}
 if(!hc_finite(s)||!hc_finite(t)||s<1e-8f||t<1e-8f)return 0;
 for(i=0;i<4;i++){a[i]=q0[i]/sqrtf(s);b[i]=q1[i]/sqrtf(t);d+=a[i]*b[i];}
 for(i=0;i<3;i++){if(!hc_finite(half[i])||half[i]<0)return 0;h->half[i]=half[i];r+=half[i]*half[i];}
 if(!hc_finite(r))return 0;
 w=a[0];x=a[1];y=a[2];z=a[3];
 h->axis[0][0]=1-2*(y*y+z*z);h->axis[0][1]=2*(x*y+w*z);h->axis[0][2]=2*(x*z-w*y);
 h->axis[1][0]=2*(x*y-w*z);h->axis[1][1]=1-2*(x*x+z*z);h->axis[1][2]=2*(y*z+w*x);
 h->axis[2][0]=2*(x*z+w*y);h->axis[2][1]=2*(y*z-w*x);h->axis[2][2]=1-2*(x*x+y*y);
 /* Bound displacement of any point along shortest endpoint quaternion arc. */
 d=hc_min(1,fabsf(d));h->margin=2*sqrtf(r)*sqrtf(hc_max(0,1-d*d));
 return hc_finite(h->margin);
}
