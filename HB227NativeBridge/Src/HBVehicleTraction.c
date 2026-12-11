#include "HBVehicleTraction.h"
#include <math.h>
#include <float.h>
static float hb125_clamp(float x,float lo,float hi){return x<lo?lo:(x>hi?hi:x);}
static int hb125_finite(float x){return x==x && x<=FLT_MAX && x>=-FLT_MAX;}
/* A driven wheel can reverse chassis motion. Passive brakes cannot. */
float hbv125_long_force(float fx,float v,float gas,float brake,float limit){
 if(!hb125_finite(fx)||!hb125_finite(v)||!hb125_finite(gas)||!hb125_finite(brake)||!hb125_finite(limit))return 0;
 if(brake<0.1f && fabsf(gas)>0.05f && fx*gas>0)return fx;
 if(limit>=0 && fx*v<0 && fabsf(fx)>limit)return v>0?-limit:limit;
 return fx;
}
/* Maintain bounded axle capacity during a low-speed direction reversal.
 * Does not increase the engine torque or Coulomb limit. */
float hbv125_traction_scale(float slip,float road,float demand){
 float scale,floor;
 if(!hb125_finite(slip)||!hb125_finite(road)||!hb125_finite(demand))return 0;
 scale=hb125_clamp(1.0f-(slip-0.8f)/3.2f,0,1);
 if(road<0 && road>-1.0f && demand>0.5f){
  floor=0.55f*(1.0f-fabsf(road))*hb125_clamp((demand-0.5f)*2,0,1);
  if(scale<floor)scale=floor;
 }
 return scale;
}
/* Blend radial projection and a lateral-first projection inside the same
 * convex friction disk. No grip multiplier or artificial yaw torque. */
void hbv125_friction(float *fx,float *fy,float cap,float priority){
 float x,y,mag,radx,rady,lat,longcap;
 if(!hb125_finite(*fx)||!hb125_finite(*fy)||!hb125_finite(cap)||cap<=0){*fx=0;*fy=0;return;}
 x=*fx;y=*fy;mag=sqrtf(x*x+y*y);
 if(mag<=cap)return;
 radx=x*cap/mag;rady=y*cap/mag;
 lat=hb125_clamp(y,-cap,cap);
 longcap=sqrtf(hb125_clamp(cap*cap-lat*lat,0,cap*cap));
 priority=hb125_clamp(priority,0,1);
 *fx=radx+(hb125_clamp(x,-longcap,longcap)-radx)*priority;
 *fy=rady+(lat-rady)*priority;
}
float hbv125_steer(float speed,float wheelbase,float max_angle,float low_accel,float high_accel,float gain){
 float a,t,r;
 if(!hb125_finite(speed)||!hb125_finite(wheelbase)||!hb125_finite(max_angle)||!hb125_finite(low_accel)||!hb125_finite(high_accel)||!hb125_finite(gain))return 0;
 if(wheelbase<=0.01f||low_accel<=0||max_angle<=0||max_angle>=1.55f)return max_angle;
 a=low_accel;
 if(high_accel>a)a+=(high_accel-a)*hb125_clamp((fabsf(speed)*3.6f-25)/19,0,1);
 /* Progressive increase only above walking speed. */
 a*=1+(hb125_clamp(gain,1,1.30f)-1)*hb125_clamp((fabsf(speed)-2)/4,0,1);
 t=tanf(max_angle);r=speed*speed*t/(a*wheelbase);
 return atanf(t/sqrtf(1+r*r));
}
