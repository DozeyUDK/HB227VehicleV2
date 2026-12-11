#ifndef HB_VEHICLE_CCD_H
#define HB_VEHICLE_CCD_H
#ifdef __cplusplus
extern "C" {
#endif
/* BSP plane convention: n dot p - w. Front is child 1.
 * Query is read-only. -2 unknown, -1 clear, [0,1] earliest candidate.
 * Radius bounds per-plane support; box traversal is conservative, not exact. */
typedef struct HBCCD_Node { float n[3],w; int front,back,csg; } HBCCD_Node;
typedef int (*HBCCD_Read)(void*,int,HBCCD_Node*);
typedef struct HBCCD_Hull { float axis[3][3],half[3],margin; } HBCCD_Hull;
float hbccd_sweep(HBCCD_Read read,void* context,int count,int outside,
 const float a[3],const float b[3],const HBCCD_Hull* hull,int* visits);
int hbccd_hull(HBCCD_Hull* hull,const float q0[4],const float q1[4],const float half[3]);
#ifdef __cplusplus
}
#endif
#endif
