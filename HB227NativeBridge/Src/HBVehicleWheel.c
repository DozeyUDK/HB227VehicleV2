#include "HBVehicleWheel.h"
#include <math.h>
#include <float.h>
typedef struct HBW_Query {
 HBCCD_Read read;void* ctx;int count,outside,budget,calls,uncertain;
 const HBV3_State *a,*b;
 float local0[3],local1[3],radius,width,steer0,steer1,best;
 double com,local,offset,angle,shape,steer;
} HBW_Query;
static double hw_len(const float* p){return sqrt((double)p[0]*p[0]+(double)p[1]*p[1]+(double)p[2]*p[2]);}
static int hw_finite(double x){return x==x&&x<=DBL_MAX&&x>=-DBL_MAX;}
static int hw_pose(HBW_Query* q,float t,float span){
 HBV3_State s;HBCCD_Hull h;float p[3],rot[4],half[3]={q->radius,q->width,q->radius},l[3],c,z,x,y;
 double margin;int i,j;
 if(q->calls>=q->budget)return -2;
 q->calls++;
 if(!hbvc_pose(q->a,q->b,t,&s))return -2;
 rot[0]=s.quat_w;rot[1]=s.quat_x;rot[2]=s.quat_y;rot[3]=s.quat_z;
 p[0]=s.pos_x_m*52.5f;p[1]=s.pos_y_m*52.5f;p[2]=s.pos_z_m*52.5f;
 if(!hbccd_hull(&h,rot,rot,half))return -2;
 for(i=0;i<3;i++)l[i]=q->local0[i]+t*(q->local1[i]-q->local0[i]);
 for(j=0;j<3;j++)for(i=0;i<3;i++)p[j]+=l[i]*h.axis[i][j];
 c=cosf(q->steer0+t*(q->steer1-q->steer0));z=sinf(q->steer0+t*(q->steer1-q->steer0));
 for(j=0;j<3;j++){x=h.axis[0][j];y=h.axis[1][j];h.axis[0][j]=c*x+z*y;h.axis[1][j]=c*y-z*x;}
 if(span<=0)return hbconvex_tire(q->read,q->ctx,q->count,q->outside,p,&h,0.05f,1,0);
 /* Center travel, suspension translation, body rotation of the offset,
  * and independent steering/body rotation of the finite cylinder. */
 margin=(q->com+q->local)*span+2*(q->offset+q->shape)*sin(q->angle*span)
  +2*q->shape*sin(q->steer*span*0.5)+0.01;
 if(!hw_finite(margin)||margin>1e6)return -2;
 for(i=0;i<3;i++)h.half[i]+=(float)margin;
 return hbconvex_pose(q->read,q->ctx,q->count,q->outside,p,&h,0.05f,0);
}
static void hw_search(HBW_Query* q,float lo,float hi,int depth){
 float mid=(lo+hi)*0.5f;int r;
 if(lo>=q->best)return;
 r=hw_pose(q,mid,(hi-lo)*0.5f);
 if(r==0)return;
 if(r<0){q->uncertain=1;return;}
 r=hw_pose(q,mid,0);
 if(r==2&&mid<q->best)q->best=mid;
 if(r<0||depth>=5||q->calls>=q->budget){q->uncertain=1;return;}
 hw_search(q,lo,mid,depth+1);hw_search(q,mid,hi,depth+1);
}
float hbwheel_sweep(HBCCD_Read read,void* ctx,int count,int outside,const HBV3_State* a,const HBV3_State* b,
 const float local0[3],const float local1[3],float radius,float width,float steer0,float steer1,int budget,int* calls,int* uncertain){
 HBW_Query q;float d[3];double x[4],y[4],aa=0,bb=0,dot=0,l0,l1;int i,r;
 if(calls)*calls=0;if(uncertain)*uncertain=0;
 if(!read||!a||!b||!local0||!local1||!hw_finite(radius)||!hw_finite(width)||radius<=0.05f||width<=0.05f||
  !hw_finite(steer0)||!hw_finite(steer1)||fabsf(steer1-steer0)>3.14f||budget<3||budget>64)return -2.f;
 q.read=read;q.ctx=ctx;q.count=count;q.outside=outside;q.budget=budget;q.calls=0;q.uncertain=0;q.a=a;q.b=b;
 q.radius=radius;q.width=width;q.steer0=steer0;q.steer1=steer1;q.best=2;
 x[0]=a->quat_w;x[1]=a->quat_x;x[2]=a->quat_y;x[3]=a->quat_z;
 y[0]=b->quat_w;y[1]=b->quat_x;y[2]=b->quat_y;y[3]=b->quat_z;
 for(i=0;i<4;i++){aa+=x[i]*x[i];bb+=y[i]*y[i];dot+=x[i]*y[i];}
 if(!hw_finite(aa)||!hw_finite(bb)||aa<1e-12||bb<1e-12)return -2.f;
 dot=fabs(dot/sqrt(aa*bb));q.angle=acos(dot>1?1:dot);
 d[0]=(b->pos_x_m-a->pos_x_m)*52.5f;d[1]=(b->pos_y_m-a->pos_y_m)*52.5f;d[2]=(b->pos_z_m-a->pos_z_m)*52.5f;q.com=hw_len(d);
 for(i=0;i<3;i++){q.local0[i]=local0[i];q.local1[i]=local1[i];d[i]=local1[i]-local0[i];}
 q.local=hw_len(d);l0=hw_len(local0);l1=hw_len(local1);q.offset=l0>l1?l0:l1;
 q.shape=sqrt((double)radius*radius+(double)width*width);q.steer=fabs((double)steer1-steer0);
 if(!hw_finite(q.com)||!hw_finite(q.local)||!hw_finite(q.offset))return -2.f;
 r=hw_pose(&q,0,0);if(r==2){q.best=0;goto done;}if(r<0){q.uncertain=1;goto done;}
 r=hw_pose(&q,1,0);if(r==2)q.best=1;else if(r<0)q.uncertain=1;
 hw_search(&q,0,1,0);
done:
 if(calls)*calls=q.calls;if(uncertain)*uncertain=q.uncertain;
 return q.best<=1?q.best:(q.uncertain?-2.f:-1.f);
}
