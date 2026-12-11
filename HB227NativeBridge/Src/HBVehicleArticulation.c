#include "HBVehicleArticulation.h"
#include <math.h>
#include <float.h>
#include <string.h>
#define HBA_N 12
#define HBA_R (HBA_MAX_ROWS+2*HBA_MAX_WHEELS)
static int ha_fin(double x){return x==x&&x<=DBL_MAX&&x>=-DBL_MAX;}
static double ha_dot(const double*a,const double*b,int n){double r=0;int i;for(i=0;i<n;i++)r+=a[i]*b[i];return r;}
static void ha_cross(const double*a,const double*b,double*c){c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];}
static void ha_rot(const double*q,const double*v,double*r){double u[3]={q[1],q[2],q[3]},t[3],s[3];int i;ha_cross(u,v,t);ha_cross(u,t,s);for(i=0;i<3;i++)r[i]=v[i]+2*(q[0]*t[i]+s[i]);}
static int ha_chol(double m[HBA_N][HBA_N],int n){int i,j,k;for(i=0;i<n;i++)for(j=0;j<=i;j++){double x=m[i][j];for(k=0;k<j;k++)x-=m[i][k]*m[j][k];if(i==j){if(!ha_fin(x)||x<=1e-10)return 0;m[i][j]=sqrt(x);}else m[i][j]=x/m[j][j];}return 1;}
static void ha_inv(double l[HBA_N][HBA_N],const double*b,double*x,int n){int i,j;double y[HBA_N];for(i=0;i<n;i++){double v=b[i];for(j=0;j<i;j++)v-=l[i][j]*y[j];y[i]=v/l[i][i];}for(i=n-1;i>=0;i--){double v=y[i];for(j=i+1;j<n;j++)v-=l[j][i]*x[j];x[i]=v/l[i][i];}}
typedef struct HARow {double j[HBA_N],d[HBA_N],k,sv,depth,lambda,split;int stop,disabled;} HARow;
static int ha_row(HARow*r,double m[HBA_N][HBA_N],int n){ha_inv(m,r->j,r->d,n);r->k=ha_dot(r->j,r->d,n);return ha_fin(r->k)&&r->k>1e-12;}
static double ha_clip(double x,double lo,double hi){return x<lo?lo:(x>hi?hi:x);}
int hba_jounce_predict(float q,float qd,float target,float lo,float hi,float dt,int supported,float* new_q,float* new_qd){
 double acc,rate,next,gap,factor;
 if(!new_q||!new_qd||!ha_fin(q)||!ha_fin(qd)||!ha_fin(target)||!ha_fin(lo)||!ha_fin(hi)||lo>hi||!ha_fin(dt)||dt<=0||dt>.05f)return -1;
 q=(float)ha_clip(q,lo,hi);target=(float)ha_clip(target,lo,hi);
 gap=qd<0?q-lo:hi-q;
 factor=1+1.5*ha_clip(1-gap/.055,0,1)*ha_clip(1-gap/.055,0,1);
 acc=ha_clip((target-q)*160-qd*24*factor,-80,80);
 rate=ha_clip(qd+acc*dt,-3,3);
 next=ha_clip(q+rate*dt,lo,hi);
 if(supported&&next>target){next=target;rate=fmin(0,rate);}
 *new_q=(float)next;*new_qd=(float)rate;
 return (next<=lo+1e-6&&rate<0)||(next>=hi-1e-6&&rate>0);
}
/* Prescribed steering rotates noncentral spheres about the body up axis.
 * The sphere is isotropic; only motion of its centre contributes here. */
int hba_steer_velocity(const HBV3_State*s,const HBA_Wheel*w,const float sphere[3],float rate,float out[3]){
 double q[4],up[3]={0,0,1},axis[3],arm[3],v[3],len;int i;
 if(!s||!w||!sphere||!out||!ha_fin(rate))return 0;
 q[0]=s->quat_w;q[1]=s->quat_x;q[2]=s->quat_y;q[3]=s->quat_z;
 len=sqrt(ha_dot(q,q,4));if(!ha_fin(len)||len<1e-8)return 0;
 for(i=0;i<4;i++)q[i]/=len;
 ha_rot(q,up,axis);
 arm[0]=sphere[0]-s->pos_x_m-w->offset[0];arm[1]=sphere[1]-s->pos_y_m-w->offset[1];arm[2]=sphere[2]-s->pos_z_m-w->offset[2];
 ha_cross(axis,arm,v);
 for(i=0;i<3;i++){if(!ha_fin(v[i]*rate)||fabs(v[i]*rate)>FLT_MAX)return 0;out[i]=(float)(v[i]*rate);}
 return 1;
}
static int ha_at_stop(double q,double bound){return fabs(q-bound)<=1e-6;}
int hba_endpoint_stop_needed(const HBA_Wheel*w,int nw){int i;for(i=0;i<nw;i++)if((ha_at_stop(w[i].q,w[i].min_q)&&w[i].qd<0)||(ha_at_stop(w[i].q,w[i].max_q)&&w[i].qd>0))return 1;return 0;}
/* Exact local two-row LCP. Other accumulated impulses are held fixed.
 * Singular or ill-conditioned blocks fall back to scalar PGS. */
static int ha_block(HARow*a,HARow*b,double*v,int n){
 double k=ha_dot(a->j,b->d,n),det=a->k*b->k-k*k;
 double g=ha_dot(a->j,v,n)-a->sv-a->k*a->lambda-k*b->lambda;
 double h=ha_dot(b->j,v,n)-b->sv-k*a->lambda-b->k*b->lambda;
 double x=0,y=0,dx,dy;int j;
 if(!ha_fin(det)||det<=1e-10*a->k*b->k)return 0;
 if(g>=0&&h>=0){}
 else if(g<0&&h-k*g/a->k>=0)x=-g/a->k;
 else if(h<0&&g-k*h/b->k>=0)y=-h/b->k;
 else{x=(k*h-b->k*g)/det;y=(k*g-a->k*h)/det;if(x< -1e-8||y< -1e-8)return 0;x=fmax(0,x);y=fmax(0,y);}
 dx=x-a->lambda;dy=y-b->lambda;
 if(!ha_fin(dx)||!ha_fin(dy)||fabs(dx)>1e8||fabs(dy)>1e8)return -1;
 for(j=0;j<n;j++)v[j]+=dx*a->d[j]+dy*b->d[j];
 a->lambda=x;b->lambda=y;return 1;
}
static double ha_residual(const HARow*r,const double*v,int nn,int n,double* violation){
 double maxr=0,maxv=0;int i;
 for(i=0;i<nn;i++){
  double g;if(r[i].disabled)continue;g=ha_dot(r[i].j,v,n)-r[i].sv;
  double e=r[i].lambda>1e-5?fabs(g):fmax(0,-g);
  maxr=fmax(maxr,e);maxv=fmax(maxv,fmax(0,-g));
 }
 if(violation)*violation=maxv;return maxr;
}
static int ha_solve(const HBV3_Config*c,HBV3_State*s,HBA_Wheel*w,int nw,const HBA_Row*rows,int nr,float dt,HBA_Result*out,HBA_Trace*trace,int maxpass,int endpoint,int apply_split){
 double m[HBA_N][HBA_N]={{0}},auditM[HBA_N][HBA_N],before[HBA_N],v[HBA_N]={0},p[HBA_N]={0},q[4],axis[6][3],mass,scale,len,rot[3][3],in[3];HARow r[HBA_R];HBV3_State st;HBA_Wheel ww[6];HBA_Result result={0,0,0,0,0};int n=6+nw,i,j,k,l,nn=0,pass;
 if(trace){memset(trace,0,sizeof(*trace));}if(maxpass<16||maxpass>128)return 0;
 if(!c||!s||!w||!out||nw<1||nw>6||nr<0||nr>HBA_MAX_ROWS||(nr&&!rows)||!ha_fin(dt)||dt<=0||dt>.05f)return 0;
 st=*s;memcpy(ww,w,nw*sizeof(*w));memset(r,0,sizeof(r));mass=c->mass_kg;
 for(i=0;i<nw;i++){if(!ha_fin(w[i].mass)||w[i].mass<=0||!ha_fin(w[i].q)||!ha_fin(w[i].qd)||!ha_fin(w[i].min_q)||!ha_fin(w[i].max_q)||w[i].min_q>w[i].max_q||w[i].q<w[i].min_q-1e-5||w[i].q>w[i].max_q+1e-5)return 0;mass-=w[i].mass;for(j=0;j<3;j++){axis[i][j]=w[i].axis[j];if(!ha_fin(w[i].offset[j]))return 0;}len=sqrt(ha_dot(axis[i],axis[i],3));if(!ha_fin(len)||fabs(len-1)>1e-3)return 0;}
 if(!ha_fin(mass)||mass<c->mass_kg*.4||mass<=0)return 0;
 scale=mass/c->mass_kg;in[0]=c->inertia_x_kgm2*scale;in[1]=c->inertia_y_kgm2*scale;in[2]=c->inertia_z_kgm2*scale;
 q[0]=s->quat_w;q[1]=s->quat_x;q[2]=s->quat_y;q[3]=s->quat_z;len=sqrt(ha_dot(q,q,4));if(!ha_fin(len)||len<1e-8)return 0;for(i=0;i<4;i++)q[i]/=len;
 for(i=0;i<3;i++){double e[3]={0,0,0};e[i]=1;ha_rot(q,e,rot[i]);if(!ha_fin(in[i])||in[i]<=0)return 0;m[i][i]=mass;}
 for(i=0;i<3;i++)for(j=0;j<3;j++)for(k=0;k<3;k++)m[3+i][3+j]+=in[k]*rot[k][i]*rot[k][j];
 /* Translational kinetic energy of each unsprung mass: m B^T B. */
 for(i=0;i<nw;i++){double b[3][HBA_N]={{0}},o[3];for(j=0;j<3;j++){o[j]=w[i].offset[j];b[j][j]=1;b[j][6+i]=axis[i][j];}
  b[0][4]=o[2];b[0][5]=-o[1];b[1][3]=-o[2];b[1][5]=o[0];b[2][3]=o[1];b[2][4]=-o[0];
  for(j=0;j<n;j++)for(k=0;k<n;k++)for(l=0;l<3;l++)m[j][k]+=w[i].mass*b[l][j]*b[l][k];
 }
 if(trace)memcpy(auditM,m,sizeof(m));if(!ha_chol(m,n))return 0;
 v[0]=st.vel_x_mps;v[1]=st.vel_y_mps;v[2]=st.vel_z_mps;v[3]=st.ang_x_radps;v[4]=st.ang_y_radps;v[5]=st.ang_z_radps;
 for(i=0;i<nw;i++)v[6+i]=w[i].qd;
 for(i=0;i<n;i++)if(!ha_fin(v[i]))return 0;if(trace)memcpy(before,v,sizeof(v));
 for(i=0;i<nr;i++){double a[3],normal[3],cross[3],surface[3];int wi=rows[i].wheel;
  if(wi<-1||wi>=nw||!ha_fin(rows[i].depth)||rows[i].depth<0)return 0;
  a[0]=rows[i].point[0]-st.pos_x_m;a[1]=rows[i].point[1]-st.pos_y_m;a[2]=rows[i].point[2]-st.pos_z_m;
  for(j=0;j<3;j++){normal[j]=rows[i].normal[j];surface[j]=(double)rows[i].surface[j]-rows[i].kinematic[j];if(!ha_fin(a[j])||!ha_fin(surface[j]))return 0;}
  len=sqrt(ha_dot(normal,normal,3));if(!ha_fin(len)||len<.5)return 0;for(j=0;j<3;j++)normal[j]/=len;
  ha_cross(a,normal,cross);for(j=0;j<3;j++){r[nn].j[j]=normal[j];r[nn].j[3+j]=cross[j];}
  if(wi>=0)r[nn].j[6+wi]=ha_dot(normal,axis[wi],3);
  r[nn].sv=ha_dot(normal,surface,3);r[nn].depth=rows[i].depth;
  if(rows[i].depth>result.max_depth)result.max_depth=rows[i].depth;
  if(!ha_row(&r[nn++],m,n))return 0;
 }
 /* Travel stops: allow velocity only until the corresponding bound. */
 for(i=0;i<nw;i++)for(j=0;j<2;j++){double gap=j?w[i].max_q-w[i].q:w[i].q-w[i].min_q;r[nn].j[6+i]=j?-1:1;r[nn].sv=-gap/dt;r[nn].depth=-gap;r[nn].stop=1;if(!ha_row(&r[nn++],m,n))return 0;}
 if(trace)for(i=0;i<nn;i++){
  HBA_TraceRow*T=&trace->rows[i];memset(T,0,sizeof(*T));
  for(j=0;j<n;j++)T->j[j]=(float)r[i].j[j];
  T->k=(float)r[i].k;T->jv_before=(float)ha_dot(r[i].j,v,n);
  T->wheel=i<nr?rows[i].wheel:(i-nr)/2;T->kind=i<nr?0:1+(i-nr)%2;
 }
 /* Separate generalized displacement solve, not added to kinetic velocity.
  * Limit each requested correction and total translation/rotation. */
 if(apply_split)for(pass=0;pass<12;pass++)for(i=0;i<nn;i++){double target=r[i].stop?r[i].depth:ha_clip((r[i].depth-.006)*.55,0,.045);double next=fmax(0,r[i].split+(target-ha_dot(r[i].j,p,n))/r[i].k),imp=next-r[i].split;if(!ha_fin(imp))return 0;for(j=0;j<n;j++)p[j]+=imp*r[i].d[j];r[i].split=next;}
 len=sqrt(ha_dot(p,p,3));scale=len>.06?.06/len:1;len=sqrt(ha_dot(p+3,p+3,3));if(len*scale>.025)scale=.025/len;
 for(i=0;i<nw;i++){double d=p[6+i]*scale;if(d>0&&w[i].q+d>w[i].max_q)scale=fmin(scale,(w[i].max_q-w[i].q)/p[6+i]);if(d<0&&w[i].q+d<w[i].min_q)scale=fmin(scale,(w[i].min_q-w[i].q)/p[6+i]);}
 scale=apply_split?ha_clip(scale,0,1):0;for(i=0;i<n;i++)p[i]*=scale;
 /* Already advanced endpoint: only binding stops, including stops reached
  * by split. If the split is rejected the caller re-solves without it. */
 if(endpoint)for(i=0;i<nw;i++)for(j=0;j<2;j++){
  HARow* t=&r[nr+2*i+j];double bound=j?w[i].max_q:w[i].min_q;
  t->sv=0;t->disabled=!ha_at_stop(w[i].q,bound)&&!ha_at_stop(w[i].q+p[6+i],bound);
 }
 for(pass=0;pass<maxpass;pass++){
  for(i=0;i<nn;i++){double d,next,imp;if(r[i].disabled)continue;
   if(endpoint&&i<nr&&rows[i].wheel>=0){
    int lo=nr+2*rows[i].wheel,hi=lo+1,pair=-1,ok;
    if(!r[lo].disabled)pair=lo;
    if(!r[hi].disabled&&(pair<0||ha_dot(r[i].j,r[hi].d,n)<ha_dot(r[i].j,r[lo].d,n)))pair=hi;
    if(pair>=0){ok=ha_block(&r[i],&r[pair],v,n);if(ok<0)return 0;if(ok>0)continue;}
   }
   d=r[i].sv-ha_dot(r[i].j,v,n);next=fmax(0,r[i].lambda+d/r[i].k);imp=next-r[i].lambda;if(!ha_fin(imp)||fabs(imp)>1e8)return 0;for(j=0;j<n;j++)v[j]+=imp*r[i].d[j];r[i].lambda=next;}
  if(pass>=15&&(trace||maxpass>16)){
   double viol,res=ha_residual(r,v,nn,n,&viol);
   if(trace){if(pass==15)trace->residual16=(float)res;trace->passes=pass+1;trace->residualFinal=(float)res;trace->maxViolation=(float)viol;}
   if(res<=.02)break;
  }
 }

 if(trace)for(i=0;i<nn;i++){double target=r[i].stop?r[i].depth:ha_clip((r[i].depth-.006)*.55,0,.045);trace->splitResidual=(float)fmax(trace->splitResidual,fmax(0,target-ha_dot(r[i].j,p,n)));}
 st.vel_x_mps=(float)v[0];st.vel_y_mps=(float)v[1];st.vel_z_mps=(float)v[2];st.ang_x_radps=(float)v[3];st.ang_y_radps=(float)v[4];st.ang_z_radps=(float)v[5];
 st.pos_x_m+=(float)p[0];st.pos_y_m+=(float)p[1];st.pos_z_m+=(float)p[2];
 {double d[3]={p[3]*.5,p[4]*.5,p[5]*.5},u[3]={q[1],q[2],q[3]},x[3];ha_cross(d,u,x);st.quat_w=(float)(q[0]-ha_dot(d,u,3));st.quat_x=(float)(q[1]+q[0]*d[0]+x[0]);st.quat_y=(float)(q[2]+q[0]*d[1]+x[1]);st.quat_z=(float)(q[3]+q[0]*d[2]+x[2]);}
 for(i=0;i<nw;i++){ww[i].q=(float)ha_clip(w[i].q+p[6+i],w[i].min_q,w[i].max_q);ww[i].qd=(float)v[6+i];if(fabs(p[6+i])>result.max_q_correction)result.max_q_correction=(float)fabs(p[6+i]);}
 for(i=0;i<nr;i++){if(r[i].lambda>1e-5)result.impulses++;if(r[i].split*scale>1e-5)result.position_rows++;}
 result.max_translation=(float)sqrt(ha_dot(p,p,3));if(!HBV3_SetStateValidated(s,&st))return 0;memcpy(w,ww,nw*sizeof(*w));*out=result;
 if(trace){
  for(i=0;i<nn;i++){
   HBA_TraceRow*T=&trace->rows[i];T->lambda=(float)r[i].lambda;T->split=(float)(r[i].split*scale);T->target=(float)r[i].sv;T->enabled=!r[i].disabled;T->jv_after=(float)ha_dot(r[i].j,v,n);
  }
  /* Frozen-pose energy and generalized momentum audit, independent of
   * the Cholesky solve. First six momenta are world P and L about origin.
   * Position-only corrections and servo work are intentionally excluded. */
  {
   double diff[6]={0},work=0,ke0=0,ke1=0;
   for(i=0;i<n;i++){
    double p0=ha_dot(auditM[i],before,n),p1=ha_dot(auditM[i],v,n);
    ke0+=.5*before[i]*p0;ke1+=.5*v[i]*p1;
    if(i<6)diff[i]=p1-p0;
   }
   for(i=0;i<nn;i++){
    work+=.5*r[i].lambda*(ha_dot(r[i].j,before,n)+ha_dot(r[i].j,v,n));
    for(j=0;j<6;j++)diff[j]-=r[i].lambda*r[i].j[j];
   }
   trace->kineticBefore=ke0;trace->kineticAfter=ke1;trace->impulseWork=work;
   trace->energyError=(ke1-ke0)-work;
   trace->linearError=sqrt(ha_dot(diff,diff,3));trace->angularError=sqrt(ha_dot(diff+3,diff+3,3));
  }
  trace->count=nn;
 }
 return 1;
}

int hba_solve_trace_limit(const HBV3_Config*c,HBV3_State*s,HBA_Wheel*w,int nw,const HBA_Row*rows,int nr,float dt,HBA_Result*out,HBA_Trace*trace,int maxpass){return ha_solve(c,s,w,nw,rows,nr,dt,out,trace,maxpass,0,1);}
int hba_solve_endpoint_trace_limit(const HBV3_Config*c,HBV3_State*s,HBA_Wheel*w,int nw,const HBA_Row*rows,int nr,float dt,HBA_Result*out,HBA_Trace*trace,int maxpass,int apply_split){return ha_solve(c,s,w,nw,rows,nr,dt,out,trace,maxpass,1,apply_split!=0);}
int hba_solve_trace(const HBV3_Config*c,HBV3_State*s,HBA_Wheel*w,int nw,const HBA_Row*rows,int nr,float dt,HBA_Result*out,HBA_Trace*trace){return hba_solve_trace_limit(c,s,w,nw,rows,nr,dt,out,trace,16);}
int hba_solve(const HBV3_Config*c,HBV3_State*s,HBA_Wheel*w,int nw,const HBA_Row*rows,int nr,float dt,HBA_Result*out){return hba_solve_trace(c,s,w,nw,rows,nr,dt,out,NULL);}
