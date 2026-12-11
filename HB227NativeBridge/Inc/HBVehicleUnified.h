#ifndef HB_VEHICLE_UNIFIED_H
#define HB_VEHICLE_UNIFIED_H
#include "HBVehicleCore3D.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Experimental unified articulated model. Origin is sprung chassis COM;
 * locked reference inertia is about that SAME origin, not assembly COM.
 * SI, world twist, body-space attachment/slider axes, double state. */
#define HBU_WHEELS 6
#define HBU_DOF 18
#define HBU_CONTACTS 24
typedef struct HBU_Wheel {
 double mount[3],axis[3],mass,radius,spinInertia,rest,lo,hi,spring,compression,rebound,bump;
} HBU_Wheel;
typedef struct HBU_Model {
 int count;double totalMass,sprungMass,sprungI[3][3],gravity[3],linearDamping,angularDamping;
 double antiRoll[3],antiRollDamping,antiRollMax,tireLongCoeff,tireLateralCoeff,aero,bumpZone,roadSpeed; HBU_Wheel wheel[HBU_WHEELS];
} HBU_Model;
typedef struct HBU_State {
 double pos[3],rot[4],vel[3],omega[3],q[HBU_WHEELS],qd[HBU_WHEELS],spin[HBU_WHEELS],spinAngle[HBU_WHEELS],steer[HBU_WHEELS];
} HBU_State;
/* One external owner per surface patch. wheel>=0: spherical tire proxy;
 * wheel=-1: local hull anchor. Plane point and velocity are world-space.
 * Plane is frozen within outer step; kinematic translation is integrated. */
typedef struct HBU_Contact {
  /* For wheel rows proxyRadius>0: local is proxy-sphere centre offset
  * in the steered wheel frame. Otherwise ideal central sphere. */
 double point[3],normal[3],surface[3],local[3],mu,proxyRadius;
 int wheel;
} HBU_Contact;
/* Verified static-world contact along the candidate substep. 0 clear,
 * 1 witnessed contact + safe-prefix fraction, -1 unresolved. */
typedef int (*HBU_Sweep)(void*,const HBU_State*,const HBU_State*,HBU_Contact*,double*);
typedef struct HBU_Control {double steer,driveTorque,brakeTorque;} HBU_Control;
typedef struct HBU_Report {
 int substeps,passes,failure,failedWheel,retries,frictionFallbacks,ccdChecks,ccdApplied,ccdUnknown; double failureValue;
 double residual,maxPen,normalImpulse[HBU_CONTACTS],frictionImpulse[HBU_CONTACTS],maxFrictionUtil,maxSlip,linearError,angularError,kineticBefore,kineticAfter;
} HBU_Report;
int hbu_configure(HBU_Model*,const HBV3_Config*,const HBV3_SuspensionConfig*,const double*,const double*,int);
int hbu_configure_drive(HBU_Model*,const HBV3_Config*,const HBV3_SuspensionConfig*,const double*,const double*,const double*,int);
int hbu_impulse_at_point(const HBU_Model*,HBU_State*,const double[3],const double[3]);
int hbu_step_drive_swept(const HBU_Model*,HBU_State*,const HBU_Contact*,int,const HBU_Control*,const double[3],const double[3],double,HBU_Report*,HBU_Sweep,void*);
int hbu_step_drive(const HBU_Model*,HBU_State*,const HBU_Contact*,int,const HBU_Control*,const double[3],const double[3],double,HBU_Report*);
int hbu_init(HBU_State*,const HBU_Model*,const HBV3_State*,const double*);
int hbu_export(const HBU_State*,HBV3_State*);
int hbu_mass_matrix(const HBU_Model*,const HBU_State*,double[HBU_DOF][HBU_DOF]);
int hbu_momentum(const HBU_Model*,const HBU_State*,double[3],double[3],double*);
int hbu_step(const HBU_Model*,HBU_State*,const HBU_Contact*,int,const double[3],const double[3],double,HBU_Report*);
#ifdef __cplusplus
}
#endif
#endif
