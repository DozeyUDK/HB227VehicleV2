#ifndef HB_VEHICLE_WHEEL_H
#define HB_VEHICLE_WHEEL_H
#include "HBVehicleMotion.h"
#include "HBVehicleConstraint.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Sampled finite tyre sweep, enclosing uncertain intervals with a box.
 * UU local wheel centres and dimensions; core body positions are SI.
 * -1 clear, -2 unresolved, [0,1] confirmed overlap sample. */
float hbwheel_sweep(HBCCD_Read,void*,int,int,const HBV3_State*,const HBV3_State*,
 const float[3],const float[3],float,float,float,float,int,int*,int*);
#ifdef __cplusplus
}
#endif
#endif
