#include "HBVehicleUnified.h"
#include <math.h>
#include <float.h>
#include <string.h>
#define HU_N HBU_DOF
#define HU_R (HBU_CONTACTS+2*HBU_WHEELS)
static int hu_fin(double x){return x==x&&x<=DBL_MAX&&x>=-DBL_MAX;}
static double hu_dot(const double*a,const double*b,int n){double r=0;int i;for(i=0;i<n;i++)r+=a[i]*b[i];return r;}
static double hu_norm(const double*a,int n){return sqrt(hu_dot(a,a,n));}
static double hu_clip(double x,double a,double b){return fmax(a,fmin(b,x));}
static int hu_unit(double*v,int n){double x=hu_norm(v,n);int i;if(!hu_fin(x)||x<1e-12)return 0;for(i=0;i<n;i++)v[i]/=x;return 1;}
static void hu_cross(const double*a,const double*b,double*c){c[0]=a[1]*b[2]-a[2]*b[1];c[1]=a[2]*b[0]-a[0]*b[2];c[2]=a[0]*b[1]-a[1]*b[0];}
static void hu_rot(const double*q,const double*v,double*r){double t[3],s[3];int i;hu_cross(q+1,v,t);hu_cross(q+1,t,s);for(i=0;i<3;i++)r[i]=v[i]+2*(q[0]*t[i]+s[i]);}
static void hu_advance(double*q,const double*w,double h){
 double speed=hu_norm(w,3),a=.5*h*speed,k=speed>1e-12?sin(a)/speed:.5*h;
 double d[3]={w[0]*k,w[1]*k,w[2]*k},r[4],x[3],cs=cos(a);int i;
 hu_cross(d,q+1,x);r[0]=cs*q[0]-hu_dot(d,q+1,3);
 for(i=0;i<3;i++)r[i+1]=cs*q[i+1]+q[0]*d[i]+x[i];
 if(hu_unit(r,4))memcpy(q,r,sizeof(r));
}
static int hu_chol(double a[HU_N][HU_N],int n){
 int i,j,k;for(i=0;i<n;i++)for(j=0;j<=i;j++){double x=a[i][j];for(k=0;k<j;k++)x-=a[i][k]*a[j][k];if(i==j){if(!hu_fin(x)||x<=1e-10)return 0;a[i][j]=sqrt(x);}else a[i][j]=x/a[j][j];}return 1;
}
static void hu_solve(double a[HU_N][HU_N],const double*b,double*x,int n){
 double y[HU_N];int i,j;for(i=0;i<n;i++){double v=b[i];for(j=0;j<i;j++)v-=a[i][j]*y[j];y[i]=v/a[i][i];}
 for(i=n-1;i>=0;i--){double v=y[i];for(j=i+1;j<n;j++)v-=a[j][i]*x[j];x[i]=v/a[i][i];}
}
static void hu_matvec(double a[HU_N][HU_N],const double*v,double*p,int n){int i;for(i=0;i<n;i++)p[i]=hu_dot(a[i],v,n);}
static void hu_pack(const HBU_Model*m,const HBU_State*s,double*v){int i;for(i=0;i<3;i++){v[i]=s->vel[i];v[3+i]=s->omega[i];}for(i=0;i<m->count;i++){v[6+i]=s->qd[i];v[6+m->count+i]=s->spin[i];}}
static void hu_unpack(const HBU_Model*m,HBU_State*s,const double*v){int i;for(i=0;i<3;i++){s->vel[i]=v[i];s->omega[i]=v[3+i];}for(i=0;i<m->count;i++){s->qd[i]=v[6+i];s->spin[i]=v[6+m->count+i];}}
static int hu_state_valid(const HBU_Model*m,const HBU_State*s){
 int i;if(!m||!s||m->count<1||m->count>HBU_WHEELS||fabs(hu_norm(s->rot,4)-1)>1e-6)return 0;
 for(i=0;i<4;i++)if(!hu_fin(s->rot[i]))return 0;
 for(i=0;i<3;i++)if(!hu_fin(s->pos[i])||!hu_fin(s->vel[i])||!hu_fin(s->omega[i]))return 0;
 for(i=0;i<m->count;i++)if(!hu_fin(s->q[i])||!hu_fin(s->qd[i])||!hu_fin(s->spin[i])||!hu_fin(s->spinAngle[i])||!hu_fin(s->steer[i])||s->q[i]<m->wheel[i].lo-1e-8||s->q[i]>m->wheel[i].hi+1e-8)return 0;
 return 1;
}
static void hu_wheel(const HBU_Wheel*w,const HBU_State*s,int i,double*r,double*a){
 double local[3];int j;for(j=0;j<3;j++)local[j]=w->mount[j]+w->axis[j]*s->q[i];hu_rot(s->rot,local,r);hu_rot(s->rot,w->axis,a);
}
int hbu_configure_drive(HBU_Model*out,const HBV3_Config*c,const HBV3_SuspensionConfig*cfg,const double*mass,const double*radius,const double*inertia,int count){
 HBU_Model m;double check[HU_N][HU_N]={{0}};int i,j,k;
 if(!out||!c||!cfg||!mass||!radius||count<1||count>HBU_WHEELS||!hu_fin(c->mass_kg)||c->mass_kg<=0)return 0;
 memset(&m,0,sizeof(m));m.count=count;m.totalMass=m.sprungMass=c->mass_kg;
 m.sprungI[0][0]=c->inertia_x_kgm2;m.sprungI[1][1]=c->inertia_y_kgm2;m.sprungI[2][2]=c->inertia_z_kgm2;
 m.gravity[0]=c->gravity_x;m.gravity[1]=c->gravity_y;m.gravity[2]=c->gravity_z;
 m.linearDamping=c->linear_damping;m.angularDamping=c->angular_damping;
 if(!hu_fin(m.linearDamping)||!hu_fin(m.angularDamping)||m.linearDamping<0||m.angularDamping<0)return 0;
 for(j=0;j<3;j++)if(!hu_fin(m.gravity[j]))return 0;
 for(i=0;i<count;i++){
  HBU_Wheel*w=&m.wheel[i];double r[3],r2;
  if(!HBV3_ValidateSuspensionConfig(cfg+i)||!hu_fin(mass[i])||mass[i]<=0||!hu_fin(radius[i])||radius[i]<=0)return 0;
  w->mount[0]=cfg[i].attachment_x_m;w->mount[1]=cfg[i].attachment_y_m;w->mount[2]=cfg[i].attachment_z_m;
  w->axis[0]=cfg[i].axis_x_down;w->axis[1]=cfg[i].axis_y_down;w->axis[2]=cfg[i].axis_z_down;
  if(!hu_unit(w->axis,3))return 0;
  w->mass=mass[i];w->radius=radius[i];w->spinInertia=inertia?inertia[i]:.5*mass[i]*radius[i]*radius[i];if(!hu_fin(w->spinInertia)||w->spinInertia<=1e-6)return 0;w->rest=cfg[i].rest_length_m;w->lo=cfg[i].min_length_m;w->hi=cfg[i].max_length_m;
  w->spring=cfg[i].spring_n_per_m;w->compression=cfg[i].damper_compression_ns_per_m;w->rebound=cfg[i].damper_rebound_ns_per_m;w->bump=cfg[i].bump_stop_n_per_m;
  m.sprungMass-=w->mass;m.sprungI[1][1]-=w->spinInertia;
  for(j=0;j<3;j++)r[j]=w->mount[j]+w->axis[j]*w->rest;
  r2=hu_dot(r,r,3);
  /* Calibrate the full sprung tensor so locked nominal inertia equals
   * the configured reference tensor, including asymmetric off-diagonals. */
  for(j=0;j<3;j++)for(k=0;k<3;k++)m.sprungI[j][k]-=w->mass*((j==k?r2:0)-r[j]*r[k]);
 }
 if(m.sprungMass<=.4*m.totalMass)return 0;
 for(j=0;j<3;j++)for(k=0;k<3;k++)check[j][k]=m.sprungI[j][k];
 if(!hu_chol(check,3))return 0;*out=m;return 1;
}
int hbu_configure(HBU_Model*out,const HBV3_Config*c,const HBV3_SuspensionConfig*cfg,const double*mass,const double*radius,int count){
 return hbu_configure_drive(out,c,cfg,mass,radius,0,count);
}
static void hu_axle(const HBU_State*s,int i,double*a){double b[3]={-sin(s->steer[i]),cos(s->steer[i]),0};hu_rot(s->rot,b,a);}
int hbu_init(HBU_State*out,const HBU_Model*m,const HBV3_State*b,const double*q){
 HBU_State s;int i;if(!out||!m||!b||m->count<1||m->count>HBU_WHEELS)return 0;memset(&s,0,sizeof(s));
 s.pos[0]=b->pos_x_m;s.pos[1]=b->pos_y_m;s.pos[2]=b->pos_z_m;s.vel[0]=b->vel_x_mps;s.vel[1]=b->vel_y_mps;s.vel[2]=b->vel_z_mps;
 s.omega[0]=b->ang_x_radps;s.omega[1]=b->ang_y_radps;s.omega[2]=b->ang_z_radps;
 s.rot[0]=b->quat_w;s.rot[1]=b->quat_x;s.rot[2]=b->quat_y;s.rot[3]=b->quat_z;if(!hu_unit(s.rot,4))return 0;
 for(i=0;i<m->count;i++)s.q[i]=q?q[i]:m->wheel[i].rest;
 if(!hu_state_valid(m,&s))return 0;*out=s;return 1;
}
int hbu_export(const HBU_State*s,HBV3_State*out){
 HBV3_State b;if(!s||!out)return 0;
 b.pos_x_m=(float)s->pos[0];b.pos_y_m=(float)s->pos[1];b.pos_z_m=(float)s->pos[2];b.vel_x_mps=(float)s->vel[0];b.vel_y_mps=(float)s->vel[1];b.vel_z_mps=(float)s->vel[2];
 b.ang_x_radps=(float)s->omega[0];b.ang_y_radps=(float)s->omega[1];b.ang_z_radps=(float)s->omega[2];b.quat_w=(float)s->rot[0];b.quat_x=(float)s->rot[1];b.quat_y=(float)s->rot[2];b.quat_z=(float)s->rot[3];
 return HBV3_SetStateValidated(out,&b);
}
int hbu_mass_matrix(const HBU_Model*m,const HBU_State*s,double M[HU_N][HU_N]){
 double R[3][3];int n,i,j,k,l;if(!M||!hu_state_valid(m,s))return 0;n=6+2*m->count;memset(M,0,HU_N*HU_N*sizeof(double));
 for(i=0;i<3;i++){double e[3]={0,0,0};e[i]=1;hu_rot(s->rot,e,R[i]);M[i][i]=m->sprungMass;}
 for(i=0;i<3;i++)for(j=0;j<3;j++)for(k=0;k<3;k++)for(l=0;l<3;l++)M[3+i][3+j]+=R[k][i]*m->sprungI[k][l]*R[l][j];
 for(i=0;i<m->count;i++){
  double r[3],a[3],axle[3],spinJ[HU_N]={0},B[3][HU_N]={{0}};hu_wheel(m->wheel+i,s,i,r,a);hu_axle(s,i,axle);
  for(j=0;j<3;j++){B[j][j]=1;B[j][6+i]=a[j];}
  B[0][4]=r[2];B[0][5]=-r[1];B[1][3]=-r[2];B[1][5]=r[0];B[2][3]=r[1];B[2][4]=-r[0];
  for(j=0;j<3;j++)spinJ[3+j]=axle[j];spinJ[6+m->count+i]=1;
  for(j=0;j<n;j++)for(k=0;k<n;k++){for(l=0;l<3;l++)M[j][k]+=m->wheel[i].mass*B[l][j]*B[l][k];M[j][k]+=m->wheel[i].spinInertia*spinJ[j]*spinJ[k];}
 }
 return 1;
}
int hbu_momentum(const HBU_Model*m,const HBU_State*s,double P[3],double L[3],double*ke){
 double M[HU_N][HU_N],v[HU_N]={0},p[HU_N],x[3];int i,n;
 if(!P||!L||!ke||!hbu_mass_matrix(m,s,M))return 0;n=6+2*m->count;hu_pack(m,s,v);hu_matvec(M,v,p,n);
 hu_cross(s->pos,p,x);for(i=0;i<3;i++){P[i]=p[i];L[i]=p[3+i]+x[i];}*ke=.5*hu_dot(p,v,n);return 1;
}
typedef struct HU_Row{double J[HU_N],D[HU_N],K,target,lambda,gap;int wheel;}HU_Row;
static int hu_row(HU_Row*r,double chol[HU_N][HU_N],int n){hu_solve(chol,r->J,r->D,n);r->K=hu_dot(r->J,r->D,n);return hu_fin(r->K)&&r->K>1e-12;}
typedef struct HU_Friction{HU_Row a,b;double k,mu,regA,regB;}HU_Friction;
typedef struct HU_Brake{HU_Row row;double limit;}HU_Brake;
static void hu_direction(const HBU_Model*m,int w,const double*arm,const double*a,const double*spinV,const double*dir,HU_Row*r){
 double cross[3];int i;hu_cross(arm,dir,cross);
 for(i=0;i<3;i++){r->J[i]=dir[i];r->J[3+i]=cross[i];}
 if(w>=0){r->J[6+w]=hu_dot(dir,a,3);r->J[6+m->count+w]=hu_dot(dir,spinV,3);}
}
static int hu_contact(const HBU_Model*m,const HBU_State*s,const HBU_Contact*c,const double*rate,double t,HU_Row*r,HU_Friction*fr){
 double a[3]={0,0,0},arm[3],normal[3],x[3],axle[3]={0,0,0},tire[3],spinV[3]={0,0,0},steerV[3]={0,0,0},surface[3],up[3]={0,0,1};int i,w=c->wheel;
 if(w< -1||w>=m->count||!hu_fin(c->mu)||c->mu<0||c->mu>3)return 0;memset(r,0,sizeof(*r));r->wheel=w;
 for(i=0;i<3;i++){normal[i]=c->normal[i];if(!hu_fin(c->point[i])||!hu_fin(c->surface[i]))return 0;}
 if(!hu_unit(normal,3))return 0;
 if(w>=0){
  hu_wheel(m->wheel+w,s,w,arm,a);hu_axle(s,w,axle);
    if(c->proxyRadius>0){
   double q[3],cs=cos(s->steer[w]),sn=sin(s->steer[w]);
   if(!hu_fin(c->proxyRadius)||c->proxyRadius>m->wheel[w].radius)return 0;
   q[0]=cs*c->local[0]-sn*c->local[1];q[1]=sn*c->local[0]+cs*c->local[1];q[2]=c->local[2];
   hu_rot(s->rot,q,tire);
   for(i=0;i<3;i++)tire[i]-=c->proxyRadius*normal[i];
  }else for(i=0;i<3;i++)tire[i]=-m->wheel[w].radius*normal[i];
  for(i=0;i<3;i++)arm[i]+=tire[i];
  hu_cross(axle,tire,spinV);hu_rot(s->rot,up,x);hu_cross(x,tire,steerV);
  for(i=0;i<3;i++)steerV[i]*=rate?rate[w]:0;
 }else hu_rot(s->rot,c->local,arm);
 for(i=0;i<3;i++){x[i]=s->pos[i]+arm[i]-c->point[i]-t*c->surface[i];surface[i]=c->surface[i]-steerV[i];}
 r->gap=hu_dot(normal,x,3);r->target=hu_dot(normal,surface,3);
 hu_direction(m,w,arm,a,spinV,normal,r);
 if(fr){
  double tangent[3],side[3];memset(fr,0,sizeof(*fr));fr->mu=c->mu;
  if(fr->mu>0){
   if(w>=0)hu_cross(axle,normal,tangent);
   else{double base[3]={0,0,0};base[fabs(normal[0])<.8?0:1]=1;hu_cross(base,normal,tangent);}
   if(!hu_unit(tangent,3)){double base[3]={0,0,0};base[fabs(normal[0])<.8?0:1]=1;hu_cross(base,normal,tangent);if(!hu_unit(tangent,3))return 0;}
   hu_cross(normal,tangent,side);
   hu_direction(m,w,arm,a,spinV,tangent,&fr->a);hu_direction(m,w,arm,a,spinV,side,&fr->b);
   fr->a.target=hu_dot(tangent,surface,3);fr->b.target=hu_dot(side,surface,3);
  }
 }
 return hu_fin(r->gap)&&hu_fin(r->target);
}
static int hu_pair(HU_Row*a,HU_Row*b,double*v,int n){
 double k=hu_dot(a->J,b->D,n),det=a->K*b->K-k*k,g,h,x=0,y=0,dx,dy;int i;
 if(k>=0||det<=1e-10*a->K*b->K)return 0;
 g=hu_dot(a->J,v,n)-a->target-a->K*a->lambda-k*b->lambda;
 h=hu_dot(b->J,v,n)-b->target-k*a->lambda-b->K*b->lambda;
 if(g>=0&&h>=0){}
 else if(g<0&&h-k*g/a->K>=0)x=-g/a->K;
 else if(h<0&&g-k*h/b->K>=0)y=-h/b->K;
 else{x=(k*h-b->K*g)/det;y=(k*g-a->K*h)/det;if(x< -1e-8||y< -1e-8)return 0;x=fmax(0,x);y=fmax(0,y);}
 dx=x-a->lambda;dy=y-b->lambda;if(!hu_fin(dx)||!hu_fin(dy)||fabs(dx)>1e9||fabs(dy)>1e9)return -1;
 for(i=0;i<n;i++)v[i]+=dx*a->D[i]+dy*b->D[i];a->lambda=x;b->lambda=y;return 1;
}
/* Solve the local 2D friction minimization over the true Coulomb disk,
 * using the full 2x2 effective mass. A radial clip alone is not exact
 * when longitudinal/spin and lateral effective masses differ. */
static int hu_friction(HU_Friction*f,double cap,double*v,int n){
 HU_Row*a=&f->a,*b=&f->b;double k=f->k,g,h,det,x=0,y=0,dx,dy,lo=0,hi,mid,ka=a->K+f->regA,kb=b->K+f->regB;int i,j;
 if(f->mu<=0)return 1;
 g=hu_dot(a->J,v,n)-a->target-a->K*a->lambda-k*b->lambda;
 h=hu_dot(b->J,v,n)-b->target-k*a->lambda-b->K*b->lambda;
 det=ka*kb-k*k;if(!(det>1e-12*ka*kb))return 0;
 if(cap>1e-12){
  x=(k*h-kb*g)/det;y=(k*g-ka*h)/det;
  if(x*x+y*y>cap*cap){
   hi=hypot(g,h)/cap;
   for(j=0;j<40;j++){mid=.5*(lo+hi);det=(ka+mid)*(kb+mid)-k*k;
    x=(k*h-(kb+mid)*g)/det;y=(k*g-(ka+mid)*h)/det;
    if(x*x+y*y>cap*cap)lo=mid;else hi=mid;}
   det=(ka+hi)*(kb+hi)-k*k;x=(k*h-(kb+hi)*g)/det;y=(k*g-(ka+hi)*h)/det;
  }
 }
 dx=x-a->lambda;dy=y-b->lambda;if(!hu_fin(dx)||!hu_fin(dy)||fabs(dx)>1e9||fabs(dy)>1e9)return 0;
 for(i=0;i<n;i++)v[i]+=dx*a->D[i]+dy*b->D[i];a->lambda=x;b->lambda=y;return 1;
}
static double hu_friction_error(const HU_Friction*f,double cap,const double*v,int n){
 const HU_Row*a=&f->a,*b=&f->b;double k,g,h,x,y,mag,step;
 if(f->mu<=0||cap<=1e-12)return 0;
 g=hu_dot(a->J,v,n)-a->target+f->regA*a->lambda;h=hu_dot(b->J,v,n)-b->target+f->regB*b->lambda;
 k=fmax(a->K+f->regA,b->K+f->regB)+fabs(f->k);step=1/k;
 x=a->lambda-step*g;y=b->lambda-step*h;mag=hypot(x,y);
 if(mag>cap){x*=cap/mag;y*=cap/mag;}return hypot(x-a->lambda,y-b->lambda)*k;
}
static int hu_brake(HU_Brake*b,double*v,int n){
 HU_Row*r=&b->row;double x=hu_clip(r->lambda-hu_dot(r->J,v,n)/r->K,-b->limit,b->limit),imp=x-r->lambda;int i;
 if(!hu_fin(imp)||fabs(imp)>1e9)return 0;for(i=0;i<n;i++)v[i]+=imp*r->D[i];r->lambda=x;return 1;
}
static int hu_project(HU_Row*r,HU_Friction*f,HU_Brake*b,int nw,int nc,int nr,double*v,int n,int*passes,double*res){
 int pass,i,j;double err=0;
 for(pass=0;pass<256;pass++){
  for(i=0;i<nr;i++){
   double x,imp;if(i<nc&&r[i].wheel>=0){int lo=nc+2*r[i].wheel,hi=lo+1,k=hu_dot(r[i].J,r[lo].D,n)<hu_dot(r[i].J,r[hi].D,n)?lo:hi,ok=hu_pair(r+i,r+k,v,n);if(ok<0)return 0;if(ok>0)continue;}
   x=fmax(0,r[i].lambda+(r[i].target-hu_dot(r[i].J,v,n))/r[i].K);imp=x-r[i].lambda;
   if(!hu_fin(imp)||fabs(imp)>1e9)return 0;
   for(j=0;j<n;j++)v[j]+=imp*r[i].D[j];r[i].lambda=x;
  }
  for(i=0;i<nc;i++)if(!hu_friction(f+i,f[i].mu*r[i].lambda,v,n))return 0;
  for(i=0;i<nw;i++)if(b[i].limit>0&&!hu_brake(b+i,v,n))return 0;
  err=0;for(i=0;i<nr;i++){double g=hu_dot(r[i].J,v,n)-r[i].target;err=fmax(err,r[i].lambda>1e-7?fabs(g):fmax(0,-g));}
  for(i=0;i<nc;i++)err=fmax(err,hu_friction_error(f+i,f[i].mu*r[i].lambda,v,n));
  for(i=0;i<nw;i++)if(b[i].limit>0){HU_Row*q=&b[i].row;double g=hu_dot(q->J,v,n);err=fmax(err,fabs(q->lambda-hu_clip(q->lambda-g/q->K,-b[i].limit,b[i].limit))*q->K);}
  if(err<1e-7)break;
 }
 *passes=pass<256?pass+1:256;*res=err;return hu_fin(err)&&err<=.02;
}
/* Position-only recovery. Hold generalized momentum fixed (transport
 * angular momentum to the corrected origin). Reject any correction
 * worsening a sampled gap beyond tolerance, including new contacts. */
static int hu_split(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,double t){
 int i,j,k,pass,n=6+2*m->count,nr=nc+2*m->count;
 double M[HU_N][HU_N],v[HU_N]={0},p[HU_N],d[HU_N],x[3],delta[3],scale,peak;
 HU_Row r[HU_R];HBU_State trial;
 if(!nc)return 1;
 for(pass=0;pass<2;pass++){
  if(!hbu_mass_matrix(m,s,M))return 0;hu_pack(m,s,v);hu_matvec(M,v,p,n);
  if(!hu_chol(M,n))return 0;memset(r,0,sizeof(r));memset(d,0,sizeof(d));peak=0;
  for(i=0;i<nc;i++){
   if(!hu_contact(m,s,c+i,0,t,r+i,0))return 0;
   r[i].target=fmin(.015,.25*fmax(0,-r[i].gap-.003));peak=fmax(peak,r[i].target);
   if(!hu_row(r+i,M,n))return 0;
  }
  if(peak<=0)return 1;
  for(i=0;i<m->count;i++)for(j=0;j<2;j++){
   HU_Row*z=r+nc+2*i+j;z->J[6+i]=j?-1:1;
   z->target=-(j?m->wheel[i].hi-s->q[i]:s->q[i]-m->wheel[i].lo);
   if(!hu_row(z,M,n))return 0;
  }
  for(k=0;k<32;k++)for(i=0;i<nr;i++){
   double a=fmax(0,r[i].lambda+(r[i].target-hu_dot(r[i].J,d,n))/r[i].K),imp=a-r[i].lambda;
   for(j=0;j<n;j++)d[j]+=imp*r[i].D[j];r[i].lambda=a;
  }
  scale=1;
  if(hu_norm(d,3)>.015)scale=fmin(scale,.015/hu_norm(d,3));
  if(hu_norm(d+3,3)>.015)scale=fmin(scale,.015/hu_norm(d+3,3));
  for(i=0;i<m->count;i++)if(d[6+i]>0)scale=fmin(scale,(m->wheel[i].hi-s->q[i])/d[6+i]);else if(d[6+i]<0)scale=fmin(scale,(m->wheel[i].lo-s->q[i])/d[6+i]);
  scale=hu_clip(scale,0,1);if(scale<1e-8)return 1;
  for(i=0;i<n;i++)d[i]*=scale;
  trial=*s;
  for(i=0;i<3;i++){delta[i]=d[i];trial.pos[i]+=delta[i];}
  hu_advance(trial.rot,d+3,1);
  for(i=0;i<m->count;i++)trial.q[i]=hu_clip(trial.q[i]+d[6+i],m->wheel[i].lo,m->wheel[i].hi);
  for(i=0;i<nc;i++){HU_Row z;if(!hu_contact(m,&trial,c+i,0,t,&z,0))return 0;if(z.gap<fmin(0,r[i].gap)-.0001)return 1;}
  hu_cross(delta,p,x);for(i=0;i<3;i++)p[3+i]-=x[i];
  if(!hbu_mass_matrix(m,&trial,M)||!hu_chol(M,n))return 0;hu_solve(M,p,v,n);hu_unpack(m,&trial,v);
  if(!hu_state_valid(m,&trial))return 0;*s=trial;
 }
 return 1;
}
/* Speed governor applies only dissipative brake torque through wheel DOFs.
 * No direct velocity clamp, no extra chassis force, no brake on air wheels. */
static void hu_govern(const HBU_Model*m,const HBU_State*s,const HBU_Contact*c,int nc,HBU_Control*ctrl){
 double fwd[3],e[3]={1,0,0},speed,limit,over,accel;int i,n=0,ground[HBU_WHEELS]={0};
 if(m->roadSpeed<=0)return;
 hu_rot(s->rot,e,fwd);speed=hu_dot(s->vel,fwd,3);
 limit=speed<0?2.5:m->roadSpeed;over=fabs(speed)-limit;
 if(over<=.15)return;
 for(i=0;i<nc;i++)if(c[i].wheel>=0&&c[i].wheel<m->count){
  double axis[3],normal[3];HU_Row row;
  memcpy(normal,c[i].normal,sizeof(normal));if(!hu_unit(normal,3))continue;
  hu_rot(s->rot,m->wheel[c[i].wheel].axis,axis);
  if(hu_dot(axis,normal,3)<-.5&&hu_contact(m,s,c+i,0,0,&row,0)&&row.gap<.025&&!ground[c[i].wheel]){ground[c[i].wheel]=1;n++;}
 }
 if(!n)return;
 accel=fmin(2.5,2.0*(over-.15));
 for(i=0;i<m->count;i++)if(ground[i]){
  if(ctrl[i].driveTorque*speed>0)ctrl[i].driveTorque=0;
  ctrl[i].brakeTorque+=m->totalMass*accel*m->wheel[i].radius/n;
 }
}
static int hu_substep(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,const HBU_Control*ctrl,const double*rate,const double*F,const double*T,double t,double h,HBU_Report*out){
 double M[HU_N][HU_N],C[HU_N][HU_N],v[HU_N]={0},p[HU_N],Q[HU_N]={0},pTarget[HU_N],newP[HU_N],expectedL[3],delta[3],x[3],R[3][3];
 HU_Row rows[HU_R];HU_Friction fr[HBU_CONTACTS];HU_Brake brake[HBU_WHEELS];int n=6+2*m->count,nr=nc+2*m->count,i,j,k,l,passes;double residual;
 HBU_Control governed[HBU_WHEELS];
 if(ctrl&&m->roadSpeed>0){memcpy(governed,ctrl,m->count*sizeof(*ctrl));hu_govern(m,s,c,nc,governed);ctrl=governed;}
 if(!hbu_mass_matrix(m,s,M))return 0;memcpy(C,M,sizeof(C));if(!hu_chol(C,n))return 0;hu_pack(m,s,v);hu_matvec(M,v,p,n);
 /* Physical linear and angular momenta are integrated directly. Slider
  * conjugate momenta use Qq + partial T/partial q. No separate rigid impulse. */
 for(i=0;i<3;i++){double e[3]={0,0,0};e[i]=1;hu_rot(s->rot,e,R[i]);Q[i]=m->sprungMass*(m->gravity[i]-m->linearDamping*v[i])+F[i]-m->aero*hu_norm(v,3)*v[i];Q[3+i]=T[i];}
 for(i=0;i<3;i++)for(j=0;j<3;j++)for(k=0;k<3;k++)for(l=0;l<3;l++)Q[3+i]-=m->angularDamping*R[k][i]*m->sprungI[k][l]*R[l][j]*v[3+j];
 for(i=0;i<m->count;i++){
  const HBU_Wheel*w=m->wheel+i;double r[3],a[3],f[3],vr[3],vh[3],wa[3],torque[3];
  hu_wheel(w,s,i,r,a);hu_cross(s->omega,r,vr);hu_cross(s->omega,a,wa);
  for(j=0;j<3;j++){vh[j]=s->vel[j]+vr[j]+a[j]*s->qd[i];f[j]=w->mass*m->gravity[j];Q[j]+=f[j];}
  hu_cross(r,f,torque);for(j=0;j<3;j++)Q[3+j]+=torque[j];
  Q[6+i]=hu_dot(a,f,3)+w->spring*fmax(0,w->rest-s->q[i])-(s->qd[i]<0?w->compression:w->rebound)*s->qd[i]+w->mass*hu_dot(vh,wa,3);
    if(m->bumpZone>0){double zone=fmin(m->bumpZone,.25*(w->hi-w->lo));Q[6+i]+=w->bump*fmax(0,w->lo+zone-s->q[i]);}
  Q[6+m->count+i]=ctrl?ctrl[i].driveTorque:0; /* internal motor torque */
 }
  /* Elastic/damped axle stabilizers act internally on suspension DOFs. */
 for(i=0;i+1<m->count;i+=2)if(m->antiRoll[i/2]>0){
  double bar=m->antiRoll[i/2]*(s->q[i+1]-s->q[i])+m->antiRollDamping*(s->qd[i+1]-s->qd[i]);
  bar=hu_clip(bar,-m->antiRollMax,m->antiRollMax);Q[6+i]+=bar;Q[6+i+1]-=bar;
 }
 for(i=0;i<n;i++)pTarget[i]=p[i]+h*Q[i];hu_solve(C,pTarget,v,n);
 memset(rows,0,sizeof(rows));memset(fr,0,sizeof(fr));memset(brake,0,sizeof(brake));
 for(i=0;i<nc;i++){if(!hu_contact(m,s,c+i,rate,t,rows+i,fr+i))return 0;rows[i].target-=fmax(0,rows[i].gap)/h;if(!hu_row(rows+i,C,n))return 0;
  if(fr[i].mu>0){if(!hu_row(&fr[i].a,C,n)||!hu_row(&fr[i].b,C,n))return 0;fr[i].k=hu_dot(fr[i].a.J,fr[i].b.D,n);
  if(c[i].wheel>=0){
   /* Frozen nominal-load linearization of load-scaled slip law;
    * actual Coulomb cap still uses solved normal impulse. */
   double load=m->totalMass*hu_norm(m->gravity,3)/m->count;
   double speed=hu_norm(s->vel,3);
   if(m->tireLongCoeff>0&&load>1)fr[i].regA=fmax(1.5,speed)/(m->tireLongCoeff*load*h);
   if(m->tireLateralCoeff>0&&load>1)fr[i].regB=fmax(.75,speed)/(m->tireLateralCoeff*load*h);
  }}}
 for(i=0;i<m->count;i++)for(j=0;j<2;j++){HU_Row*r=rows+nc+2*i+j;r->J[6+i]=j?-1:1;r->gap=j?m->wheel[i].hi-s->q[i]:s->q[i]-m->wheel[i].lo;r->target=-fmax(0,r->gap)/h;if(!hu_row(r,C,n))return 0;}
 for(i=0;i<m->count;i++)if(ctrl&&ctrl[i].brakeTorque>0){brake[i].limit=ctrl[i].brakeTorque*h;brake[i].row.J[6+m->count+i]=1;if(!hu_row(&brake[i].row,C,n))return 0;}
  passes=0;residual=-1;
 if(!hu_project(rows,fr,brake,m->count,nc,nr,v,n,&passes,&residual)){
  /* Explicit degraded contact mode. Rebuild velocity from free momentum,
   * discard ALL trial impulses, and solve normal/stop/brake constraints.
   * Never accept a residual merely because the budget is exhausted. */
  if(residual<0||!hu_fin(residual)){out->failure=1;out->failureValue=residual;return 0;}
  hu_solve(C,pTarget,v,n);
  for(i=0;i<nr;i++)rows[i].lambda=0;
  for(i=0;i<nc;i++){fr[i].mu=0;fr[i].a.lambda=fr[i].b.lambda=0;}
  for(i=0;i<m->count;i++)brake[i].row.lambda=0;
  if(!hu_project(rows,fr,brake,m->count,nc,nr,v,n,&passes,&residual)){out->failure=1;out->failureValue=residual;out->passes=passes;return 0;}
  out->frictionFallbacks++;
 }
 out->passes=out->passes>passes?out->passes:passes;out->residual=fmax(out->residual,residual);
 for(i=0;i<nr;i++){if(i<nc)out->normalImpulse[i]+=rows[i].lambda;for(j=0;j<n;j++)pTarget[j]+=rows[i].J[j]*rows[i].lambda;}
 for(i=0;i<nc;i++)if(fr[i].mu>0){
  HU_Row*a=&fr[i].a,*b=&fr[i].b;double impulse=hypot(a->lambda,b->lambda),cap=fr[i].mu*rows[i].lambda;
  out->frictionImpulse[i]+=impulse;if(cap>1e-10)out->maxFrictionUtil=fmax(out->maxFrictionUtil,impulse/cap);
  if(rows[i].lambda>1e-9)out->maxSlip=fmax(out->maxSlip,hypot(hu_dot(a->J,v,n)-a->target,hu_dot(b->J,v,n)-b->target));
  for(j=0;j<n;j++)pTarget[j]+=a->J[j]*a->lambda+b->J[j]*b->lambda;
 }
 for(i=0;i<m->count;i++)pTarget[6+m->count+i]+=brake[i].row.lambda;
 /* Integrate configuration once, transport L to the new reference origin,
  * and reconstruct ALL velocities from the new shared mass matrix. */
 for(i=0;i<3;i++){delta[i]=h*v[i];s->pos[i]+=delta[i];}
 hu_advance(s->rot,v+3,h);
 for(i=0;i<m->count;i++){double q=s->q[i]+h*v[6+i];if(q<m->wheel[i].lo-(.020001*h+1e-8)||q>m->wheel[i].hi+(.020001*h+1e-8)){out->failure=2;out->failedWheel=i;out->failureValue=q-hu_clip(q,m->wheel[i].lo,m->wheel[i].hi);return 0;}s->q[i]=hu_clip(q,m->wheel[i].lo,m->wheel[i].hi);s->spinAngle[i]=remainder(s->spinAngle[i]+h*v[6+m->count+i],6.283185307179586);s->steer[i]+=rate[i]*h;}
 hu_cross(delta,pTarget,x);for(i=0;i<3;i++){pTarget[3+i]-=x[i];expectedL[i]=pTarget[3+i];}
 if(!hbu_mass_matrix(m,s,M))return 0;memcpy(C,M,sizeof(C));if(!hu_chol(C,n))return 0;hu_solve(C,pTarget,v,n);hu_unpack(m,s,v);hu_matvec(M,v,newP,n);
 for(i=0;i<3;i++)x[i]=newP[i]-pTarget[i];out->linearError=fmax(out->linearError,hu_norm(x,3));
 for(i=0;i<3;i++)x[i]=newP[3+i]-expectedL[i];out->angularError=fmax(out->angularError,hu_norm(x,3));
 if(!hu_split(m,s,c,nc,t+h))return 0;for(i=0;i<nc;i++){HU_Row row;if(!hu_contact(m,s,c+i,rate,t+h,&row,0))return 0;out->maxPen=fmax(out->maxPen,fmax(0,-row.gap));}
 return hu_state_valid(m,s);
}
/* Failed trials are discarded; both half steps must succeed. */
static int hu_retry(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,const HBU_Control*ctrl,const double*rate,const double*F,const double*T,double t,double h,HBU_Report*out,int depth){
 HBU_State trial=*s;HBU_Report report=*out;
 if(hu_substep(m,&trial,c,nc,ctrl,rate,F,T,t,h,&report)){
  report.substeps++;*s=trial;*out=report;return 1;
 }
 if(depth>=4){out->failure=report.failure?report.failure:3;out->failureValue=report.failureValue;out->failedWheel=report.failedWheel;out->passes=report.passes;return 0;}
 trial=*s;report=*out;report.retries++;
 if(!hu_retry(m,&trial,c,nc,ctrl,rate,F,T,t,h*.5,&report,depth+1)||
    !hu_retry(m,&trial,c,nc,ctrl,rate,F,T,t+h*.5,h*.5,&report,depth+1)){*out=report;return 0;}
 *s=trial;*out=report;return 1;
}
static int hu_same_contact(const HBU_Contact*a,const HBU_Contact*b){
 double delta[3],anchor[3];int i;if(a->wheel!=b->wheel)return 0;
 for(i=0;i<3;i++){delta[i]=a->point[i]-b->point[i];anchor[i]=a->local[i]-b->local[i];}
 return hu_dot(a->normal,b->normal,3)>.999&&fabs(hu_dot(a->normal,delta,3))<.002&&hu_norm(anchor,3)<.005;
}
int hbu_step_drive_swept(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,const HBU_Control*ctrl,const double F[3],const double T[3],double dt,HBU_Report*out,HBU_Sweep sweep,void* context){
 HBU_State next;HBU_Report report;HBU_Contact working[HBU_CONTACTS];int count=nc;double p[3],l[3],rate[HBU_WHEELS]={0},h=.004,limit;int i,steps;
 if(!out||!F||!T||!hu_state_valid(m,s)||nc<0||nc>HBU_CONTACTS||(nc&&!c)||!hu_fin(dt)||dt<=0||dt>.05)return 0;
 for(i=0;i<3;i++)if(!hu_fin(F[i])||!hu_fin(T[i]))return 0;
 memset(&report,0,sizeof(report));if(nc)memcpy(working,c,nc*sizeof(*c));next=*s;if(!hbu_momentum(m,&next,p,l,&report.kineticBefore))return 0;
 for(i=0;i<m->count;i++){const HBU_Wheel*w=m->wheel+i;
  if(ctrl){if(!hu_fin(ctrl[i].steer)||fabs(ctrl[i].steer)>3.141593||!hu_fin(ctrl[i].driveTorque)||!hu_fin(ctrl[i].brakeTorque)||ctrl[i].brakeTorque<0)return 0;rate[i]=(ctrl[i].steer-s->steer[i])/dt;}
  limit=fmax(w->compression,w->rebound)/w->mass;if(limit>0)h=fmin(h,.4/limit);if(w->spring>0)h=fmin(h,.25/sqrt((w->spring+(m->bumpZone>0?w->bump:0)+2*m->antiRoll[i/2])/w->mass));}
 steps=(int)ceil(dt/h);if(steps<1||steps>64)return 0;h=dt/steps;report.substeps=0;
  for(i=0;i<steps;i++){
  HBU_State start=next,pre;HBU_Report before=report;HBU_Contact contact,check;double fraction=0,unused;int status,j;
  if(!hu_retry(m,&next,working,count,ctrl,rate,F,T,i*h,h,&report,0))goto failed;
  if(!sweep)continue;
  report.ccdChecks++;
  memset(&contact,0,sizeof(contact));status=sweep(context,&start,&next,&contact,&fraction);
  if(status==0)continue;
  if(status!=1||!hu_fin(fraction)||fraction<0||fraction>1||contact.wheel!=-1){report.ccdUnknown++;continue;}
  for(j=0;j<count;j++)if(hu_same_contact(working+j,&contact))break;
  if(j<count||count>=HBU_CONTACTS){report.ccdUnknown++;continue;}
  /* Rewind ALL state/impulses and split physical time at the certified
   * prefix. If the shorter trajectory itself is not clear, replay the
   * whole substep with a speculative contact instead. */
  next=start;report=before;report.ccdChecks++;
  fraction=fraction>.02&&fraction<.98?fraction:0;
  if(fraction>0){
   if(!hu_retry(m,&next,working,count,ctrl,rate,F,T,i*h,h*fraction,&report,0))goto failed;
   report.ccdChecks++;
   if(sweep(context,&start,&next,&check,&unused)!=0){
    next=start;report=before;report.ccdChecks+=2;fraction=0;
   }
  }
  pre=next;working[count++]=contact;
  if(!hu_retry(m,&next,working,count,ctrl,rate,F,T,(i+fraction)*h,h*(1-fraction),&report,0))goto failed;
  report.ccdApplied++;report.ccdChecks++;
  if(sweep(context,&pre,&next,&check,&unused)!=0)report.ccdUnknown++;
 }
  if(!hbu_momentum(m,&next,p,l,&report.kineticAfter))return 0;*s=next;*out=report;return 1;
failed:
 if(!report.failure)report.failure=3;*out=report;return 0;
}


int hbu_step_drive(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,const HBU_Control*ctrl,const double F[3],const double T[3],double dt,HBU_Report*out){
 return hbu_step_drive_swept(m,s,c,nc,ctrl,F,T,dt,out,0,0);
}
int hbu_step(const HBU_Model*m,HBU_State*s,const HBU_Contact*c,int nc,const double F[3],const double T[3],double dt,HBU_Report*out){
 return hbu_step_drive(m,s,c,nc,0,F,T,dt,out);
}
int hbu_impulse_at_point(const HBU_Model*m,HBU_State*s,const double impulse[3],const double point[3]){
 double M[HU_N][HU_N],v[HU_N]={0},p[HU_N],r[3],L[3];HBU_State next;int i,n;
 if(!impulse||!point||!hbu_mass_matrix(m,s,M))return 0;n=6+2*m->count;next=*s;hu_pack(m,s,v);hu_matvec(M,v,p,n);
 for(i=0;i<3;i++){if(!hu_fin(impulse[i])||!hu_fin(point[i]))return 0;r[i]=point[i]-s->pos[i];p[i]+=impulse[i];}
 hu_cross(r,impulse,L);for(i=0;i<3;i++)p[3+i]+=L[i];
 if(!hu_chol(M,n))return 0;hu_solve(M,p,v,n);hu_unpack(m,&next,v);if(!hu_state_valid(m,&next))return 0;*s=next;return 1;
}
