#include "HBVehicleMotion.h"
#include <math.h>
#include <float.h>
typedef struct HBM_Query {
 HBCCD_Read read;void* context;int count,outside,calls,budget,uncertain;
 double a[3],b[3],q0[4],q1[4],angle,radius;
 float half[3],eps,best;
} HBM_Query;
static int hbm_finite(double a){return a==a&&a<=DBL_MAX&&a>=-DBL_MAX;}
static int hbm_quat(const float* in,double* out){
 double n=0;int i;for(i=0;i<4;i++){out[i]=in[i];n+=out[i]*out[i];}
 if(!hbm_finite(n)||n<1e-12)return 0;
 n=sqrt(n);for(i=0;i<4;i++)out[i]/=n;return 1;
}
static void hbm_at(HBM_Query* q,double t,float* p,float* rot){
 double v[4],w0,w1,n=0;int i;
 for(i=0;i<3;i++)p[i]=(float)(q->a[i]+t*(q->b[i]-q->a[i]));
 if(q->angle<1e-8){w0=1-t;w1=t;}
 else {w0=sin((1-t)*q->angle)/sin(q->angle);w1=sin(t*q->angle)/sin(q->angle);}
 for(i=0;i<4;i++){v[i]=w0*q->q0[i]+w1*q->q1[i];n+=v[i]*v[i];}
 n=sqrt(n);for(i=0;i<4;i++)rot[i]=(float)(v[i]/n);
}
static int hbm_pose(HBM_Query* q,double t,double span){
 float p[3],rot[4];HBCCD_Hull h;double d,rotmargin;int i,j;
 if(q->calls>=q->budget)return -2;
 q->calls++;hbm_at(q,t,p,rot);
 if(!hbccd_hull(&h,rot,rot,q->half))return -2;
 /* span is half interval duration. Rotated points move <= 2R*sin(angle*span).
  * angle here is quaternion arc angle = half the physical rotation. */
 if(span>0){
  rotmargin=2*q->radius*sin(q->angle*span)+0.01;
  for(i=0;i<3;i++){
   d=0;for(j=0;j<3;j++)d+=(q->b[j]-q->a[j])*h.axis[i][j];
   h.half[i]+=(float)(fabs(d)*span+rotmargin);
  }
 }
 return hbconvex_pose(q->read,q->context,q->count,q->outside,p,&h,q->eps,0);
}
static void hbm_search(HBM_Query* q,double lo,double hi,int depth){
 double m=0.5*(lo+hi);int r;
 if(lo>=q->best)return;
 r=hbm_pose(q,m,0.5*(hi-lo));
 if(r==0)return;
 if(r==-2){q->uncertain=1;return;}
 r=hbm_pose(q,m,0);
 if(r==2&&m<q->best)q->best=(float)m;
 if(r==-2){q->uncertain=1;return;}
 if(depth>=7||q->calls>=q->budget){q->uncertain=1;return;}
 hbm_search(q,lo,m,depth+1);
 hbm_search(q,m,hi,depth+1);
}
float hbmotion_query(HBCCD_Read read,void* context,int count,int outside,
 const float a[3],const float b[3],const float q0[4],const float q1[4],
 const float half[3],float tolerance,int max_calls,int* calls,int* uncertain){
 HBM_Query q;double dot=0,dist=0;int i,r;
 if(calls)*calls=0;if(uncertain)*uncertain=0;
 if(!read||!a||!b||!q0||!q1||!half||count<0||max_calls<3||max_calls>128||!hbm_finite(tolerance)||tolerance<=0)return -2.f;
 q.read=read;q.context=context;q.count=count;q.outside=outside;q.calls=0;q.budget=max_calls;q.uncertain=0;q.best=2.f;q.eps=tolerance;q.radius=0;
 if(!hbm_quat(q0,q.q0)||!hbm_quat(q1,q.q1))return -2.f;
 for(i=0;i<4;i++)dot+=q.q0[i]*q.q1[i];
 if(dot<0){for(i=0;i<4;i++)q.q1[i]=-q.q1[i];dot=-dot;}
 q.angle=acos(dot>1?1:dot);
 for(i=0;i<3;i++){
  if(!hbm_finite(a[i])||!hbm_finite(b[i])||!hbm_finite(half[i])||half[i]<=tolerance)return -2.f;
  q.a[i]=a[i];q.b[i]=b[i];q.half[i]=half[i];q.radius+=(double)half[i]*half[i];
  dist+=(q.a[i]-q.b[i])*(q.a[i]-q.b[i]);
 }
 q.radius=sqrt(q.radius);
 r=hbm_pose(&q,0,0);
 if(r==2){q.best=0;goto done;}
 if(r==-2){q.uncertain=1;goto done;}
 if(dist<1e-12&&q.angle<1e-8){q.uncertain=(r!=0);goto done;}
 r=hbm_pose(&q,1,0);
 if(r==2)q.best=1;
 if(r==-2)q.uncertain=1;
 hbm_search(&q,0,1,0);
done:
 if(calls)*calls=q.calls;if(uncertain)*uncertain=q.uncertain;
 return q.best<=1?q.best:(q.uncertain?-2.f:-1.f);
}

typedef struct HBM_Compound {
 HBM_Query base;
 const HBM_Part* parts;
 int partCount,blocked,hitPart;
 double fractionTolerance,safe,best;
} HBM_Compound;
static int hbm_compound_pose(HBM_Compound* c,double t,double span,int* part){
 HBM_Query* q=&c->base;float p[3],rot[4],center[3];HBCCD_Hull h;
 int i,j,k,r,unknown=0,boundary=0;double radius,offset,delta,margin,d;
 hbm_at(q,t,p,rot);
 if(part)*part=-1;
 for(k=0;k<c->partCount;k++){
  const HBM_Part* s=&c->parts[k];
  if(q->calls>=q->budget)return -2;
  if(!hbccd_hull(&h,rot,rot,s->half))return -2;
  radius=offset=0;
  for(i=0;i<3;i++){radius+=(double)s->half[i]*s->half[i];offset+=(double)s->offset[i]*s->offset[i];}
  /* Bound all point displacement including the rotating part center. */
  margin=2*(sqrt(radius)+sqrt(offset))*sin(q->angle*span);
  for(i=0;i<3;i++){
   delta=0;for(j=0;j<3;j++)delta+=(double)s->offset[j]*h.axis[j][i];
   center[i]=(float)(p[i]+delta);
  }
  if(span>0){
   for(i=0;i<3;i++){
    d=0;for(j=0;j<3;j++)d+=(q->b[j]-q->a[j])*h.axis[i][j];
    h.half[i]+=(float)(fabs(d)*span+margin+
      16*FLT_EPSILON*(1+fabs(center[0])+fabs(center[1])+fabs(center[2])+sqrt(radius)+sqrt(offset)));
   }
  }
  q->calls++;
  r=hbconvex_pose(q->read,q->context,q->count,q->outside,center,&h,q->eps,0);
  if(r==2){if(part)*part=k;return 2;}
  if(r==-2)unknown=1;else if(r==1)boundary=1;
 }
 return unknown?-2:boundary?1:0;
}
static void hbm_compound_witness(HBM_Compound* c,double t){
 int part=-1,r;
 if(t>=c->best||c->base.calls>=c->base.budget)return;
 r=hbm_compound_pose(c,t,0,&part);
 if(r==2){c->best=t;c->hitPart=part;}
}
static void hbm_compound_search(HBM_Compound* c,double lo,double hi,int depth){
 double m=0.5*(lo+hi);int r;
 if(lo>=c->best)return;
 if(c->base.calls>=c->base.budget){c->blocked=1;return;}
 r=hbm_compound_pose(c,m,0.5*(hi-lo),0);
 if(r==0){if(!c->blocked)c->safe=hi;return;}
 hbm_compound_witness(c,m);
 if(hi-lo<=c->fractionTolerance||depth>=24||c->base.calls>=c->base.budget){
  hbm_compound_witness(c,lo);hbm_compound_witness(c,hi);
  c->blocked=1;return;
 }
 hbm_compound_search(c,lo,m,depth+1);
 hbm_compound_search(c,m,hi,depth+1);
}
int hbmotion_compound_query(HBCCD_Read read,void* context,int count,int outside,
 const float a[3],const float b[3],const float q0[4],const float q1[4],
 const HBM_Part* parts,int partCount,float tolerance,float fractionTolerance,
 int max_calls,HBM_Result* out){
 HBM_Compound c;HBM_Query* q=&c.base;double dot=0;int i,k,r,part=-1;
 if(!out)return -2;
 out->safeFraction=0;out->hitFraction=-1;out->calls=0;out->uncertain=1;out->hitPart=-1;
 if(!read||!a||!b||!q0||!q1||!parts||count<0||partCount<1||partCount>HBM_COMPOUND_PARTS||
  max_calls<1||max_calls>8192||!hbm_finite(tolerance)||tolerance<=0||
  !hbm_finite(fractionTolerance)||fractionTolerance<=0||fractionTolerance>1)return -2;
 q->read=read;q->context=context;q->count=count;q->outside=outside;q->calls=0;
 q->budget=max_calls;q->eps=tolerance;
 if(!hbm_quat(q0,q->q0)||!hbm_quat(q1,q->q1))return -2;
 for(i=0;i<4;i++)dot+=q->q0[i]*q->q1[i];
 if(dot<0){for(i=0;i<4;i++)q->q1[i]=-q->q1[i];dot=-dot;}
 q->angle=acos(dot>1?1:dot);
 for(i=0;i<3;i++){
  if(!hbm_finite(a[i])||!hbm_finite(b[i]))return -2;
  q->a[i]=a[i];q->b[i]=b[i];
  for(k=0;k<partCount;k++)if(!hbm_finite(parts[k].offset[i])||
   !hbm_finite(parts[k].half[i])||parts[k].half[i]<=tolerance)return -2;
 }
 c.parts=parts;c.partCount=partCount;c.blocked=0;c.hitPart=-1;
 c.fractionTolerance=fractionTolerance;c.safe=0;c.best=2;
 r=hbm_compound_pose(&c,0,0,&part);
 if(r==2){c.best=0;c.hitPart=part;goto done;}
 if(r!=0)c.blocked=1;
 hbm_compound_witness(&c,1);
 hbm_compound_search(&c,0,1,0);
done:
 out->safeFraction=(float)c.safe;out->hitFraction=c.best<=1?(float)c.best:-1;
 out->calls=q->calls;out->uncertain=c.blocked;out->hitPart=c.hitPart;
 if(c.best<=1)return 1;
 return !c.blocked&&c.safe==1?0:-2;
}