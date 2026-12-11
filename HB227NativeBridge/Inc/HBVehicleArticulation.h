#ifndef HB_VEHICLE_ARTICULATION_H
#define HB_VEHICLE_ARTICULATION_H
#include "HBVehicleCore3D.h"
#ifdef __cplusplus
extern "C" {
#endif
#define HBA_MAX_WHEELS 6
#define HBA_MAX_ROWS 24
/* Reduced coordinates: sprung chassis 6 DOF and one translation per wheel.
 * Wheel translational masses are explicitly coupled into M, spin excluded.
 * Config mass is total; inertia is approximated as sprung fraction of box inertia.
 * Wheel offset/axis are world vectors from COM in metres and unit vector. */
typedef struct HBA_Wheel {
 float offset[3],axis[3],mass,q,qd,min_q,max_q;
} HBA_Wheel;
typedef struct HBA_Row {
 float point[3],normal[3],surface[3],kinematic[3],depth;
 int wheel; /* -1 chassis contact */
} HBA_Row;
typedef struct HBA_Result {
 int impulses,position_rows;
 float max_depth,max_translation,max_q_correction;
} HBA_Result;
/* Atomic normal-only PGS with travel stops and separate capped positional solve.
 * No normal restitution; no friction or persistent impulses in this prototype. */
/* Damped servo with progressive braking close to a geometric travel stop.
 * Returns predicted position, bounded rate, and whether a stop was reached.
 * Incoming velocity is kept at the stop so the coupled PGS can resolve it. */
int hba_jounce_predict(float q,float qd,float target,float lo,float hi,float dt,int supported,float* new_q,float* new_qd);
#define HBA_TRACE_MAX (HBA_MAX_ROWS+2*HBA_MAX_WHEELS)
typedef struct HBA_TraceRow {
 float j[12],k,lambda,split,jv_before,jv_after,target;
 int wheel,kind,enabled;
} HBA_TraceRow;
typedef struct HBA_Trace {int count,passes;float residual16,residualFinal,maxViolation,splitResidual;double kineticBefore,kineticAfter,impulseWork,energyError,linearError,angularError; HBA_TraceRow rows[HBA_TRACE_MAX];} HBA_Trace;
/* Endpoint projection: q is already predicted/compressed; no second speculative travel step. */
int hba_steer_velocity(const HBV3_State*,const HBA_Wheel*,const float sphere[3],float steerRate,float velocity[3]); int hba_endpoint_stop_needed(const HBA_Wheel*,int);
int hba_solve_endpoint_trace_limit(const HBV3_Config*,HBV3_State*,HBA_Wheel*,int,const HBA_Row*,int,float,HBA_Result*,HBA_Trace*,int,int);
int hba_solve_trace_limit(const HBV3_Config*,HBV3_State*,HBA_Wheel*,int,const HBA_Row*,int,float,HBA_Result*,HBA_Trace*,int);
int hba_solve_trace(const HBV3_Config*,HBV3_State*,HBA_Wheel*,int,const HBA_Row*,int,float,HBA_Result*,HBA_Trace*);
int hba_solve(const HBV3_Config*,HBV3_State*,HBA_Wheel*,int,const HBA_Row*,int,float,HBA_Result*);
#ifdef __cplusplus
}
#endif
#endif
