#include <tinyphysics/c_api.h>
#include <cstdio>

int main(){
 tp_world*world=tp_world_create(0,-9.81f);
 if(!world)return 1;
 uint32_t floor=tp_world_create_box(world,0,-2,4,.5f,1,1);
 uint32_t ball=tp_world_create_circle(world,0,1,.5f,1,0);
 tp_world_set_fixed_timestep(world,1.f/120.f);
 tp_world_apply_impulse(world,ball,2,0);
 tp_world_advance(world,1.f/60.f);
 tp_body_state state{};
 tp_world_get_body(world,1,&state);
 std::printf("body=%u x=%.3f y=%.3f\n",state.id,state.position.x,state.position.y);
 tp_world_destroy_body(world,floor);
 tp_world_destroy(world);
 return 0;
}
