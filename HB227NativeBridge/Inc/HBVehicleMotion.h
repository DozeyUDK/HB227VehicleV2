#ifndef HB_VEHICLE_MOTION_H
#define HB_VEHICLE_MOTION_H
#include "HBVehicleConvex.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Continuous interval enclosure along linear translation and shortest
 * quaternion arc. Return a CONFIRMED sample fraction, not exact TOI.
 * -1: cleared by enclosures; -2: unresolved; [0,1]: strict overlap.
 * An overlap sample may coexist with earlier unresolved intervals.
 * Calls/uncertain are telemetry. No state mutation. */
#define HBM_COMPOUND_PARTS 8
typedef struct HBM_Part {float offset[3],half[3];} HBM_Part;
typedef struct HBM_Result {
 float safeFraction,hitFraction;
 int calls,uncertain,hitPart;
} HBM_Result;
/* Union of body-local OBBs, not an enclosing box. Earliest confirmed
 * overlap sample and contiguous conservatively clear prefix.
 * 1 witnessed hit, 0 whole arc cleared, -2 unresolved/invalid.
 * Even with a hit, the interval between safeFraction and hitFraction
 * may contain an earlier collision; never treat it as an exact TOI.
 * fractionTolerance sets terminal interval width, not spatial tolerance. */
int hbmotion_compound_query(HBCCD_Read,void*,int,int,
 const float[3],const float[3],const float[4],const float[4],
 const HBM_Part*,int,float,float,int,HBM_Result*);
float hbmotion_query(HBCCD_Read read,void* context,int count,int outside,
 const float a[3],const float b[3],const float q0[4],const float q1[4],
 const float half[3],float tolerance,int max_calls,int* calls,int* uncertain);
#ifdef __cplusplus
}
#endif
#endif
