#include "HBVehicleConstraint.h"
#include <math.h>
#include <float.h>
static int vc_finite(double x){return x==x&&x<=DBL_MAX&&x>=-DBL_MAX;}
static double vc_dot(const double* a,const double* b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void vc_cross(const double* a,const double* b,double* c){c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];}
static void vc_rotate(const double* q,const double* v,double* r){
 double u[3]={q[1],q[2],q[3]},t[3],s[3];int i;
 vc_cross(u,v,t);vc_cross(u,t,s);
 for(i=0;i<3;i++)r[i]=v[i]+2*(q[0]*t[i]+s[i]);
}
int hbvc_project(const HBV3_Config* c,HBV3_State* s,const float p[3],const float n[3],float* accumulated){
 double q[4],qi[4],N[3],r[3],w[3],v[3],rxn[3],local[3],world[3],wxr[3],len,k,vn,J,next;
 int i;
 if(!c||!s||!p||!n||!accumulated||!vc_finite(*accumulated)||*accumulated<0||c->mass_kg<=0||c->inertia_x_kgm2<=0||c->inertia_y_kgm2<=0||c->inertia_z_kgm2<=0)return -1;
 q[0]=s->quat_w;q[1]=s->quat_x;q[2]=s->quat_y;q[3]=s->quat_z;
 len=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);
 if(!vc_finite(len)||len<1e-8)return -1;
 for(i=0;i<4;i++){q[i]/=len;qi[i]=i?-q[i]:q[i];}
 for(i=0;i<3;i++)N[i]=n[i];
 len=sqrt(vc_dot(N,N));if(!vc_finite(len)||len<0.5)return -1;
 for(i=0;i<3;i++)N[i]/=len;
 r[0]=p[0]-s->pos_x_m;r[1]=p[1]-s->pos_y_m;r[2]=p[2]-s->pos_z_m;
 w[0]=s->ang_x_radps;w[1]=s->ang_y_radps;w[2]=s->ang_z_radps;
 v[0]=s->vel_x_mps;v[1]=s->vel_y_mps;v[2]=s->vel_z_mps;
 vc_cross(w,r,wxr);vn=vc_dot(v,N)+vc_dot(wxr,N);
 if(!vc_finite(vn))return -1;
 if(vn>=-1e-5&&*accumulated==0)return 0;
 vc_cross(r,N,rxn);vc_rotate(qi,rxn,local);
 local[0]/=c->inertia_x_kgm2;local[1]/=c->inertia_y_kgm2;local[2]/=c->inertia_z_kgm2;
 vc_rotate(q,local,world);k=1.0/c->mass_kg+vc_dot(rxn,world);
 if(!vc_finite(k)||k<=0)return -1;
 next=*accumulated-vn/k;if(next<0)next=0;J=next-*accumulated;
 if(!vc_finite(J)||fabs(J)>1e8)return -1;if(fabs(J)<1e-5)return 0;
  if(!HBV3_ApplyImpulseAtPoint(c,s,(float)(J*N[0]),(float)(J*N[1]),(float)(J*N[2]),p[0],p[1],p[2]))return -1;
 *accumulated=(float)next;return 1;
}
int hbvc_normal(const HBV3_Config* c,HBV3_State* s,const float p[3],const float n[3]){
 float lambda=0;return hbvc_project(c,s,p,n,&lambda);
}
int hbvc_pose(const HBV3_State* a,const HBV3_State* b,float t,HBV3_State* out){
 HBV3_State s;double q[4],r[4],v[4],d=0,n=0,l=0,m=0,ang,x,y;int i;
 if(!a||!b||!out||!vc_finite(t)||t<0||t>1)return 0;
 q[0]=a->quat_w;q[1]=a->quat_x;q[2]=a->quat_y;q[3]=a->quat_z;
 r[0]=b->quat_w;r[1]=b->quat_x;r[2]=b->quat_y;r[3]=b->quat_z;
 for(i=0;i<4;i++){l+=q[i]*q[i];m+=r[i]*r[i];}
 if(!vc_finite(l)||!vc_finite(m)||l<1e-12||m<1e-12)return 0;
 l=sqrt(l);m=sqrt(m);for(i=0;i<4;i++){q[i]/=l;r[i]/=m;d+=q[i]*r[i];}
 if(d<0){d=-d;for(i=0;i<4;i++)r[i]=-r[i];}
 ang=acos(d>1?1:d);x=1-t;y=t;
 if(ang>1e-8){x=sin((1-t)*ang)/sin(ang);y=sin(t*ang)/sin(ang);}
 for(i=0;i<4;i++){v[i]=x*q[i]+y*r[i];n+=v[i]*v[i];}
 n=sqrt(n);s=*b;
 s.quat_w=(float)(v[0]/n);s.quat_x=(float)(v[1]/n);s.quat_y=(float)(v[2]/n);s.quat_z=(float)(v[3]/n);
 s.pos_x_m=a->pos_x_m+t*(b->pos_x_m-a->pos_x_m);
 s.pos_y_m=a->pos_y_m+t*(b->pos_y_m-a->pos_y_m);
 s.pos_z_m=a->pos_z_m+t*(b->pos_z_m-a->pos_z_m);
 return HBV3_SetStateValidated(out,&s);
}
