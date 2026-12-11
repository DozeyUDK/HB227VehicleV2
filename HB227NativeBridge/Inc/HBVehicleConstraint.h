#ifndef HB_VEHICLE_CONSTRAINT_H
#define HB_VEHICLE_CONSTRAINT_H
#include "HBVehicleCore3D.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Static world normal-only impulse. Zero restitution; no tangential brake. */
int hbvc_normal(const HBV3_Config*,HBV3_State*,const float point[3],const float normal[3]);
int hbvc_project(const HBV3_Config*,HBV3_State*,const float point[3],const float normal[3],float* accumulated);
/* Interpolate pose only, retain integrated velocities. */
int hbvc_pose(const HBV3_State*,const HBV3_State*,float,HBV3_State*);
#ifdef __cplusplus
}
#endif
#endif
