#ifndef HB_VEHICLE_HANDLING_H
#define HB_VEHICLE_HANDLING_H
#include <math.h>
#include <float.h>
static inline float h14_clamp(float x,float a,float b){return x<a?a:x>b?b:x;}
static inline int h14_finite(float x){return x==x&&x<=FLT_MAX&&x>=-FLT_MAX;}
/* Ordinary travel unchanged; soft progressive jounce with bounded bump force. */
static inline void h14_jounce(float d,float k,float load,float* bump,float* damper){
 float u,cap,f;
 if(d<=0||load<=0||!h14_finite(d)||!h14_finite(load))return;
 u=d/(d+0.035f);
 f=k*d*(0.35f+0.65f*u);
 cap=3.0f*load;
 *bump=cap*f/(cap+f);
 if(*damper>cap)*damper=*damper+(cap-*damper)*u;
}
static inline float h14_ack(float a,float wheelbase,float lateral,float blend){
 float t,den,target;
 if(!h14_finite(a)||!h14_finite(wheelbase)||!h14_finite(lateral)||wheelbase<=0.01f||fabsf(a)>1.2f)return a;
 t=tanf(a);den=1-lateral*t/wheelbase;
 target=atan2f(t,h14_clamp(den,0.2f,2.f));
 return a+h14_clamp(blend,0,1)*(target-a);
}
/* Relax growth only; never retain an opposite-sign or excessive force. */
static inline float h14_relax(float old,float target,float speed,float dt){
 float tau,alpha;
 if(!h14_finite(target)||!h14_finite(old)||!h14_finite(speed)||!h14_finite(dt)||dt<=0)return target;
 if(old*target<0)old=0;
 if(fabsf(old)>=fabsf(target))return target;
 tau=h14_clamp(0.22f/(fabsf(speed)+1.f),0.025f,0.1f);
 alpha=1-expf(-dt/tau);
 return old+(target-old)*alpha;
}
#endif
