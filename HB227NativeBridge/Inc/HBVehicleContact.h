#ifndef HB_VEHICLE_CONTACT_H
#define HB_VEHICLE_CONTACT_H
#ifdef __cplusplus
extern "C" {
#endif
/* Geometry helpers: all lengths in the same caller-selected unit. */
float hbv12_local_depth(const float p[3], const float n[3], const float h[3], float ceiling);
float hbv12_wheel_length(const float delta[3], const float down[3], const float n[3], float radius, float max_length);
float hbv12_recovery_limit(float base, float depth, float speed, int coherent);
#ifdef __cplusplus
}
#endif
#endif
