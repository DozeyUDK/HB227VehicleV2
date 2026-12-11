#ifndef HB_VEHICLE_VOLUME_H
#define HB_VEHICLE_VOLUME_H
#include "HBVehicleCore3D.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Geometry independent contact, SI units. The supplied outward normal
 * is authoritative for one-sided surfaces. Backside/deep-solid recovery
 * is deliberately not inferred from an isolated triangle. */
typedef enum HBVolKind { HBVOL_BSP=1, HBVOL_MESH=2, HBVOL_TERRAIN=3, HBVOL_MOVER=4 } HBVolKind;
typedef struct HBVolContact {
 HBV3_Contact solver;
 int geometry, wheel, sphere;
 unsigned int collider, primitive;
} HBVolContact;
/* 1 overlap, 0 clear, -1 invalid/degenerate, -2 overlapping backface.
 * The closest point includes face, edge and vertex regions. */
int hbvol_sphere_triangle(const float center[3],float radius,
 const float a[3],const float b[3],const float c[3],const float outward[3],
 int two_sided, HBVolContact* out);
/* Nine contained spheres (central + eight radial), not a full tyre hull.
 * Steering rotates the axle/frame; wheel spin does not affect the proxy. */
int hbvol_wheel_spheres(const float center[3],const float roll[3],const float up[3],
 float radius,float half_width,float centers[9][3],float* sphere_radius);
#ifdef __cplusplus
}
#endif
#endif
