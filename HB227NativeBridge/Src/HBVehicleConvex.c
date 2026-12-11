#include "HBVehicleConvex.h"
#include <math.h>
#include <float.h>
#define HCV_PLANES 64
#define HCV_DEPTH 128
#define HCV_WORK 200000
typedef struct HCV_Plane {double n[3],b;} HCV_Plane;
typedef struct HCV_Query {
 HBCCD_Read read;void* context;int count,work,boundary;
 double center[3],axis[3][3],half[3],eps;
 HCV_Plane p[HCV_PLANES];
} HCV_Query;
static double hcv_dot(const double* a,const double* b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void hcv_cross(const double* a,const double* b,double* c){
 c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];
}
static int hcv_finite(double a){return a==a&&a<=DBL_MAX&&a>=-DBL_MAX;}
static int hcv_accept(HCV_Query* q,int n,const double* x,double shift){
 int i;
 for(i=0;i<n;i++)if(hcv_dot(q->p[i].n,x)>q->p[i].b+shift+1e-8)return 0;
 return 1;
}
/* A bounded nonempty polytope has an extreme point. Enumerate triples
 * of its active planes in local box coordinates, using doubles.
 * The same point must satisfy EVERY halfspace of the BSP leaf. */
static int hcv_feasible(HCV_Query* q,int n,double shift){
 int i,j,k,m;double d,ab[3],bc[3],ca[3],x[3]={0,0,0};
 if(hcv_accept(q,n,x,shift))return 1;
 for(i=0;i<n-2;i++)for(j=i+1;j<n-1;j++){
  hcv_cross(q->p[i].n,q->p[j].n,ab);
  for(k=j+1;k<n;k++){
   if(++q->work>HCV_WORK)return -2;
   d=hcv_dot(ab,q->p[k].n);
   if(fabs(d)<1e-12)continue;
   hcv_cross(q->p[j].n,q->p[k].n,bc);
   hcv_cross(q->p[k].n,q->p[i].n,ca);
   for(m=0;m<3;m++)x[m]=((q->p[i].b+shift)*bc[m]+(q->p[j].b+shift)*ca[m]+(q->p[k].b+shift)*ab[m])/d;
   if(hcv_accept(q,n,x,shift))return 1;
  }
 }
 return 0;
}
static int hcv_walk(HCV_Query* q,int node,int outside,int n,int depth){
 HBCCD_Node s;HCV_Plane p;double len,d,r,extra;int i,j,side,k,result;
 if(++q->work>HCV_WORK||depth>HCV_DEPTH)return -2;
 if(node==-1){
  if(outside)return 0;
  result=hcv_feasible(q,n,-q->eps);
  if(result==1)return 2;
  if(result<0)return result;
  result=hcv_feasible(q,n,q->eps);
  if(result==1){q->boundary=1;return 0;}
  return result;
 }
 if(node<0||node>=q->count||!q->read(q->context,node,&s))return -2;
 len=sqrt((double)s.n[0]*s.n[0]+(double)s.n[1]*s.n[1]+(double)s.n[2]*s.n[2]);
 if(!hcv_finite(len)||len<0.7||len>1.3||!hcv_finite(s.w))return -2;
 d=s.w;
 for(i=0;i<3;i++)d-=s.n[i]*q->center[i];
 d/=len;r=0;extra=q->eps;
 for(i=0;i<3;i++){
  p.n[i]=0;for(j=0;j<3;j++)p.n[i]+=s.n[j]*q->axis[i][j]/len;
  r+=fabs(p.n[i])*q->half[i];extra+=fabs(p.n[i])*q->eps;
 }
 /* Back: n*x <= d. Front: -n*x <= -d.
  * Skip only planes redundant even for the inflated box and strict band. */
 for(side=0;side<2;side++){
  p.b=side?-d:d;
  if(p.b < -r-extra)continue;
  k=n;
  if(p.b<r+extra){
   if(n>=HCV_PLANES)return -2;
   q->p[n]=p;
   if(side)for(i=0;i<3;i++)q->p[n].n[i]=-p.n[i];
   k++;
  }
  result=hcv_walk(q,side?s.front:s.back,side?(outside||s.csg):(outside&&!s.csg),k,depth+1);
  if(result!=0)return result;
 }
 return 0;
}
static int hcv_shape(HBCCD_Read read,void* context,int count,int outside,
 const float center[3],const HBCCD_Hull* hull,float tolerance,int tire,int* work){
 HCV_Query q;int i,j,res,n=6;
 if(work)*work=0;
 if(!read||!center||!hull||count<0||!hcv_finite(tolerance)||tolerance<=0)return -2;
 q.read=read;q.context=context;q.count=count;q.work=0;q.boundary=0;q.eps=tolerance;
 for(i=0;i<3;i++){
  if(!hcv_finite(center[i])||!hcv_finite(hull->half[i])||hull->half[i]<=tolerance)return -2;
  q.center[i]=center[i];q.half[i]=hull->half[i];
  for(j=0;j<3;j++){q.axis[i][j]=hull->axis[i][j];if(!hcv_finite(q.axis[i][j]))return -2;}
  for(j=0;j<3;j++){q.p[2*i].n[j]=i==j?1.0:0.0;q.p[2*i+1].n[j]=i==j?-1.0:0.0;}
  q.p[2*i].b=q.p[2*i+1].b=q.half[i];
 }
 if(count==0)return outside?0:2;
  if(tire){
  double angle,r=q.half[0],support;
  if(fabs(q.half[0]-q.half[2])>1e-5)return -2;
  support=tire==1?r*cos(3.141592653589793/12):r;
  for(i=0;i<12;i++){
   angle=(i+0.5)*2*3.141592653589793/12;
   q.p[n].n[0]=cos(angle);q.p[n].n[1]=0;q.p[n].n[2]=sin(angle);q.p[n].b=support;n++;
  }
 }
 res=hcv_walk(&q,0,outside,n,0);
 if(work)*work=q.work;
 return res==0?q.boundary:res;
}

int hbconvex_pose(HBCCD_Read read,void* context,int count,int outside,
 const float center[3],const HBCCD_Hull* hull,float tolerance,int* work){
 return hcv_shape(read,context,count,outside,center,hull,tolerance,0,work);
}
int hbconvex_tire(HBCCD_Read read,void* context,int count,int outside,
 const float center[3],const HBCCD_Hull* hull,float tolerance,int inner,int* work){
 return hcv_shape(read,context,count,outside,center,hull,tolerance,inner?1:2,work);
}