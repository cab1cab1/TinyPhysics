#pragma once
#include <stdint.h>
#if defined(TINYPHYSICS_STATIC)
 #define TP_C_API
#elif defined(_WIN32)
 #if defined(TINYPHYSICS_EXPORTS)
  #define TP_C_API __declspec(dllexport)
 #else
  #define TP_C_API __declspec(dllimport)
 #endif
#else
 #define TP_C_API __attribute__((visibility("default")))
#endif
#ifdef __cplusplus
extern "C" {
#endif
#define TP_C_API_VERSION_MAJOR 1
#define TP_C_API_VERSION_MINOR 0
#define TP_C_API_VERSION_PATCH 0
typedef struct tp_world tp_world;
typedef struct tp_vec2{float x,y;}tp_vec2;
typedef struct tp_body_state{uint32_t id;tp_vec2 position,velocity;int is_static;float angle,angular_velocity;int is_sleeping;uint32_t collision_group,collision_mask;int shape;float radius,mass,restitution,friction;}tp_body_state;
typedef struct tp_contact_state{uint32_t body_a,body_b;tp_vec2 normal,point;float depth;}tp_contact_state;
TP_C_API tp_world*tp_world_create(float gx,float gy);
TP_C_API void tp_world_destroy(tp_world*);
TP_C_API void tp_world_set_gravity(tp_world*,float gx,float gy);
TP_C_API uint32_t tp_world_create_circle(tp_world*,float x,float y,float radius,float mass,int is_static);
TP_C_API uint32_t tp_world_create_box(tp_world*,float x,float y,float hx,float hy,float mass,int is_static);
TP_C_API void tp_world_apply_torque(tp_world*,uint32_t id,float torque);
TP_C_API void tp_world_set_angle(tp_world*,uint32_t id,float angle);
TP_C_API void tp_world_step(tp_world*,float dt);
TP_C_API void tp_world_advance(tp_world*,float frame_time);
TP_C_API void tp_world_set_fixed_timestep(tp_world*,float dt);
TP_C_API void tp_world_wake(tp_world*,uint32_t id);
TP_C_API void tp_world_sleep(tp_world*,uint32_t id);
TP_C_API void tp_world_set_collision_filter(tp_world*,uint32_t id,uint32_t group,uint32_t mask);
TP_C_API uint32_t tp_world_contact_count(const tp_world*);
TP_C_API int tp_world_get_contact(const tp_world*,uint32_t index,tp_contact_state*);
TP_C_API int tp_world_destroy_body(tp_world*,uint32_t id);
TP_C_API void tp_world_apply_force(tp_world*,uint32_t id,float fx,float fy);
TP_C_API void tp_world_apply_impulse(tp_world*,uint32_t id,float ix,float iy);
TP_C_API void tp_world_set_material(tp_world*,uint32_t id,float restitution,float friction);
TP_C_API void tp_world_set_mass(tp_world*,uint32_t id,float mass,int is_static);
TP_C_API void tp_world_set_solver_iterations(tp_world*,int iterations);
TP_C_API int tp_world_save_scene(const tp_world*,const char*path);
TP_C_API int tp_world_load_scene(tp_world*,const char*path);
TP_C_API uint32_t tp_world_broad_phase_candidate_count(const tp_world*);
TP_C_API uint32_t tp_world_broad_phase_cell_count(const tp_world*);
TP_C_API uint32_t tp_world_body_count(const tp_world*);
TP_C_API int tp_world_get_body(const tp_world*,uint32_t index,tp_body_state*);
#ifdef __cplusplus
}
#endif
