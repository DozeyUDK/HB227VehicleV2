#include "HBVehicleVolume.h"
#include <math.h>
#include <float.h>
#include <string.h>
static int hv_finite(double x){return x==x&&x<=DBL_MAX&&x>=-DBL_MAX;}
static double hv_dot(const double*a,const double*b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static void hv_sub(const double*a,const double*b,double*r){int i;for(i=0;i<3;i++)r[i]=a[i]-b[i];}
static void hv_cross(const double*a,const double*b,double*r){r[0]=a[1]*b[2]-a[2]*b[1];r[1]=a[2]*b[0]-a[0]*b[2];r[2]=a[0]*b[1]-a[1]*b[0];}
static int hv_unit(double*v){double l=sqrt(hv_dot(v,v));int i;if(!hv_finite(l)||l<1e-12)return 0;for(i=0;i<3;i++)v[i]/=l;return 1;}
int hbvol_sphere_triangle(const float center[3],float radius,const float a[3],const float b[3],const float c[3],const float outward[3],int two_sided,HBVolContact*out){
 double p[3],v[3][3],ab[3],ac[3],ap[3],n[3],face[3],q[3],d[3],best=DBL_MAX,signed_d,dist;int i,j;
 if(!center||!a||!b||!c||!outward||!out||!hv_finite(radius)||radius<=0)return -1;
 memset(out,0,sizeof(*out));
 for(i=0;i<3;i++){p[i]=center[i];v[0][i]=a[i];v[1][i]=b[i];v[2][i]=c[i];n[i]=outward[i];if(!hv_finite(p[i])||!hv_finite(v[0][i])||!hv_finite(v[1][i])||!hv_finite(v[2][i]))return -1;}
 hv_sub(v[1],v[0],ab);hv_sub(v[2],v[0],ac);hv_cross(ab,ac,face);
 if(!hv_unit(face)||!hv_unit(n)||fabs(hv_dot(face,n))<0.999)return -1;
 hv_sub(p,v[0],ap);signed_d=hv_dot(ap,n);
 /* Face candidate using projected barycentric coordinates. */
 {double x[3],u,w,aa=hv_dot(ab,ab),bb=hv_dot(ab,ac),cc=hv_dot(ac,ac),den=aa*cc-bb*bb;
 if(den<=1e-24||!hv_finite(den))return -1;
 for(i=0;i<3;i++)x[i]=ap[i]-signed_d*n[i];
 u=(hv_dot(x,ab)*cc-hv_dot(x,ac)*bb)/den;
 w=(hv_dot(x,ac)*aa-hv_dot(x,ab)*bb)/den;
 if(u>=0&&w>=0&&u+w<=1){for(i=0;i<3;i++)q[i]=p[i]-signed_d*n[i];best=signed_d*signed_d;}
 }
 /* All three finite segments include vertex regions. */
 for(j=0;j<3;j++){double e[3],f[3],x[3],diff[3],t,l,ds;hv_sub(v[(j+1)%3],v[j],e);hv_sub(p,v[j],f);l=hv_dot(e,e);if(l<1e-24)continue;t=hv_dot(f,e)/l;if(t<0)t=0;if(t>1)t=1;for(i=0;i<3;i++){x[i]=v[j][i]+t*e[i];diff[i]=p[i]-x[i];}ds=hv_dot(diff,diff);if(ds<best){best=ds;for(i=0;i<3;i++)q[i]=x[i];}}
 if(!hv_finite(best)||best>=(double)radius*radius)return 0;
 if(!two_sided&&signed_d<-1e-6)return -2;
 dist=sqrt(best);for(i=0;i<3;i++)d[i]=p[i]-q[i];
 if(dist>1e-9){for(i=0;i<3;i++)d[i]/=dist;}else{for(i=0;i<3;i++)d[i]=n[i];}
 out->solver.point_x_m=(float)q[0];out->solver.point_y_m=(float)q[1];out->solver.point_z_m=(float)q[2];
 out->solver.nx=(float)d[0];out->solver.ny=(float)d[1];out->solver.nz=(float)d[2];out->solver.penetration_m=radius-(float)dist;
 return 1;
}
int hbvol_wheel_spheres(const float center[3],const float roll[3],const float up[3],float radius,float half_width,float centers[9][3],float* sphere_radius){
 double r[3],u[3],s,t;int i,j;
 if(!center||!roll||!up||!centers||!sphere_radius||!hv_finite(radius)||!hv_finite(half_width)||radius<=0||half_width<=0)return 0;
 for(i=0;i<3;i++){r[i]=roll[i];u[i]=up[i];if(!hv_finite(center[i]))return 0;}
 if(!hv_unit(r)||!hv_unit(u)||fabs(hv_dot(r,u))>1e-4)return 0;
 s=half_width<radius*0.5?half_width:radius*0.5;t=radius-s;*sphere_radius=(float)s;
 for(j=0;j<9;j++){double a=(j-1)*0.7853981633974483;for(i=0;i<3;i++)centers[j][i]=(float)(center[i]+(j?t*(cos(a)*r[i]+sin(a)*u[i]):0));}
 return 9;
}
