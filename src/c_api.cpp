#include "tinyphysics/c_api.h"
#include "tinyphysics/physics.hpp"
#include <new>
struct tp_world{tp::World value;tp_world(float x,float y):value({{x,y},6}){}};
extern "C"{
tp_world*tp_world_create(float x,float y){return new(std::nothrow)tp_world(x,y);}
void tp_world_destroy(tp_world*w){delete w;}
void tp_world_set_gravity(tp_world*w,float x,float y){if(w)w->value.setGravity({x,y});}
uint32_t tp_world_create_circle(tp_world*w,float x,float y,float r,float m,int s){return w?w->value.createCircle({x,y},r,m,s!=0):0;}
uint32_t tp_world_create_box(tp_world*w,float x,float y,float hx,float hy,float m,int s){return w?w->value.createBox({x,y},{hx,hy},m,s!=0):0;}
void tp_world_apply_torque(tp_world*w,uint32_t id,float torque){if(w)w->value.applyTorque(id,torque);}
void tp_world_set_angle(tp_world*w,uint32_t id,float angle){if(w)w->value.setAngle(id,angle);}
void tp_world_step(tp_world*w,float dt){if(w)w->value.step(dt);}
void tp_world_advance(tp_world*w,float frame_time){if(w)w->value.advance(frame_time);}
void tp_world_set_fixed_timestep(tp_world*w,float dt){if(w)w->value.setFixedTimestep(dt);}
void tp_world_wake(tp_world*w,uint32_t id){if(w)w->value.wake(id);}
void tp_world_sleep(tp_world*w,uint32_t id){if(w)w->value.sleep(id);}
void tp_world_set_collision_filter(tp_world*w,uint32_t id,uint32_t group,uint32_t mask){if(auto*b=w?w->value.getBody(id):nullptr){b->collisionGroup=group;b->collisionMask=mask;}}
int tp_world_destroy_body(tp_world*w,uint32_t id){return w&&w->value.destroyBody(id)?1:0;}
void tp_world_apply_force(tp_world*w,uint32_t id,float fx,float fy){if(w)w->value.applyForce(id,{fx,fy});}
void tp_world_apply_impulse(tp_world*w,uint32_t id,float ix,float iy){if(w)w->value.applyImpulse(id,{ix,iy});}
void tp_world_set_material(tp_world*w,uint32_t id,float restitution,float friction){if(w)w->value.setMaterial(id,restitution,friction);}
void tp_world_set_mass(tp_world*w,uint32_t id,float mass,int is_static){if(w)w->value.setMass(id,mass,is_static!=0);}
void tp_world_set_solver_iterations(tp_world*w,int iterations){if(w)w->value.setSolverIterations(iterations);}
int tp_world_save_scene(const tp_world*w,const char*path){return w&&path&&w->value.saveScene(path)?1:0;}
int tp_world_load_scene(tp_world*w,const char*path){return w&&path&&w->value.loadScene(path)?1:0;}
uint32_t tp_world_broad_phase_candidate_count(const tp_world*w){return w?static_cast<uint32_t>(w->value.broadPhaseCandidateCount()):0;}
uint32_t tp_world_broad_phase_cell_count(const tp_world*w){return w?static_cast<uint32_t>(w->value.broadPhaseCellCount()):0;}
uint32_t tp_world_body_count(const tp_world*w){return w?static_cast<uint32_t>(w->value.bodyCount()):0;}
int tp_world_get_body(const tp_world*w,uint32_t i,tp_body_state*out){if(!w||!out||i>=w->value.bodies().size())return 0;const auto&b=w->value.bodies()[i];out->id=b.id;out->position={b.position.x,b.position.y};out->velocity={b.velocity.x,b.velocity.y};out->is_static=b.isStatic?1:0;out->angle=b.angle;out->angular_velocity=b.angularVelocity;out->is_sleeping=b.isSleeping?1:0;out->collision_group=b.collisionGroup;out->collision_mask=b.collisionMask;out->shape=b.shape==tp::Shape::Circle?0:1;out->radius=b.radius;out->mass=b.mass;out->restitution=b.restitution;out->friction=b.friction;return 1;}
uint32_t tp_world_contact_count(const tp_world*w){return w?static_cast<uint32_t>(w->value.contacts().size()):0;}
int tp_world_get_contact(const tp_world*w,uint32_t i,tp_contact_state*out){if(!w||!out||i>=w->value.contacts().size())return 0;const auto&c=w->value.contacts()[i];out->body_a=c.bodyA;out->body_b=c.bodyB;out->normal={c.normal.x,c.normal.y};out->point={c.point.x,c.point.y};out->depth=c.depth;return 1;}
}
