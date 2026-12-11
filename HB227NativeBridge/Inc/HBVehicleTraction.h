#ifndef HB_VEHICLE_TRACTION_H
#define HB_VEHICLE_TRACTION_H
#ifdef __cplusplus
extern "C" {
#endif
float hbv125_long_force(float fx,float v,float gas,float brake,float limit);
float hbv125_traction_scale(float slip,float signed_road,float demand);
void hbv125_friction(float *fx,float *fy,float cap,float lateral_priority);
float hbv125_steer(float speed,float wheelbase,float max_angle,float low_accel,float high_accel,float gain);
#ifdef __cplusplus
}
#endif
#endif
