#ifndef HB_VEHICLE_CONVEX_H
#define HB_VEHICLE_CONVEX_H
#include "HBVehicleCCD.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Static oriented-box vs BSP solid cells. UU units.
 * 0 clear, 1 boundary band, 2 strict overlap, -2 unknown.
 * Independent halfspace support tests are only broadphase. */
int hbconvex_pose(HBCCD_Read read,void* context,int count,int outside,
 const float center[3],const HBCCD_Hull* hull,float tolerance,int* work);
int hbconvex_tire(HBCCD_Read,void*,int,int,const float[3],const HBCCD_Hull*,float,int,int*);
#ifdef __cplusplus
}
#endif
#endif
