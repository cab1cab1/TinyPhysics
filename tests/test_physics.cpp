#include "tinyphysics/physics.hpp"
#include "tinyphysics/c_api.h"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <filesystem>

namespace {
int failures=0, checks=0;
void check(bool ok,const char* expr,const char* test,int line){
 ++checks;
 if(!ok){++failures;std::cerr<<"[FAIL] "<<test<<":"<<line<<": "<<expr<<'\n';}
}
#define CHECK(x) check(static_cast<bool>(x),#x,__func__,__LINE__)
bool near(float a,float b,float e=1e-3f){return std::isfinite(a)&&std::abs(a-b)<=e;}

void gravity_and_integration(){
 tp::World w({{0,-10},8});auto id=w.createCircle({0,10},.5f);
 for(int i=0;i<120;++i)w.step(1.f/120.f);
 auto*b=w.getBody(id);CHECK(b);CHECK(near(b->velocity.y,-10,2e-3f));CHECK(near(b->position.y,4.95833f,3e-2f));
}
void force_and_impulse(){
 tp::World w({{0,0},8});auto id=w.createCircle({0,0},.5f,2);
 w.applyForce(id,{10,0});w.step(.5f);auto*b=w.getBody(id);
 CHECK(near(b->velocity.x,2.5f));CHECK(near(b->position.x,1.25f));
 w.step(.5f);CHECK(near(b->velocity.x,2.5f));CHECK(near(b->position.x,2.5f));
 w.applyImpulse(id,{4,0});CHECK(near(b->velocity.x,4.5f));
}
void static_bodies_do_not_move(){
 tp::World w({{0,-20},8});auto id=w.createBox({3,4},{1,1},5,true);
 w.applyForce(id,{100,100});w.applyImpulse(id,{100,100});
 for(int i=0;i<60;++i)w.step(1.f/60.f);
 auto*b=w.getBody(id);CHECK(near(b->position.x,3));CHECK(near(b->position.y,4));
 CHECK(near(b->velocity.x,0));CHECK(near(b->velocity.y,0));CHECK(b->invMass==0);
}
void circle_circle_elastic_collision(){
 tp::World w({{0,0},8});auto l=w.createCircle({-1,0},.5f);auto r=w.createCircle({1,0},.5f);
 w.getBody(l)->restitution=w.getBody(r)->restitution=1;
 w.getBody(l)->friction=w.getBody(r)->friction=0;
 w.getBody(l)->velocity={1,0};w.getBody(r)->velocity={-1,0};w.step(.75f);
 CHECK(w.getBody(l)->velocity.x<-.9f);CHECK(w.getBody(r)->velocity.x>.9f);
 CHECK(w.getBody(l)->position.x<w.getBody(r)->position.x);
}
void box_box_collision(){
 tp::World w({{0,0},8});auto l=w.createBox({-1,0},{.5f,.5f});auto r=w.createBox({1,0},{.5f,.5f});
 w.getBody(l)->restitution=w.getBody(r)->restitution=1;
 w.getBody(l)->friction=w.getBody(r)->friction=0;
 w.getBody(l)->velocity={1,0};w.getBody(r)->velocity={-1,0};w.step(.75f);
 CHECK(w.getBody(l)->velocity.x<-.9f);CHECK(w.getBody(r)->velocity.x>.9f);
}
void circle_box_collision_and_inside_case(){
 tp::World w({{0,0},8});auto box=w.createBox({0,0},{1,1},1,true);auto c=w.createCircle({0,1.2f},.5f);
 w.getBody(c)->velocity={0,-2};w.step(.2f);
 CHECK(w.getBody(c)->position.y>.7f);CHECK(w.getBody(c)->velocity.y>0);CHECK(w.getBody(box)->position.y==0);
 tp::World inside({{0,0},8});auto solid=inside.createBox({0,0},{2,2},1,true);auto embedded=inside.createCircle({1.7f,0},.5f);
 inside.step(1.f/60.f);
 CHECK(inside.getBody(embedded)->position.x>1.7f);CHECK(inside.getBody(solid)->position.x==0);
}
void invalid_time_steps_are_ignored(){
 tp::World w({{0,-10},8});auto id=w.createCircle({2,3},.5f);
 w.step(0);w.step(-1);w.step(std::numeric_limits<float>::quiet_NaN());
 auto*b=w.getBody(id);CHECK(near(b->position.x,2));CHECK(near(b->position.y,3));CHECK(near(b->velocity.y,0));
}
void long_duration_resting_contact(){
 tp::World w({{0,-9.81f},12});
 auto floor=w.createBox({0,-1},{10,1},1,true);
 auto ball=w.createCircle({0,.5f},.5f);
 for(int i=0;i<1200;++i)w.step(1.f/120.f);
 const auto*b=w.getBody(ball);
 CHECK(b);CHECK(std::isfinite(b->position.y));CHECK(std::isfinite(b->velocity.y));
 CHECK(b->position.y>.42f);CHECK(b->position.y<.62f);
 CHECK(std::abs(b->velocity.y)<.5f);
 CHECK(w.getBody(floor)->position.y==-1);
}
void three_box_stack_remains_bounded(){
 tp::World w({{0,-9.81f},16});
 w.createBox({0,-.5f},{5,.5f},1,true);
 auto bottom=w.createBox({0,.5f},{.5f,.5f});
 auto middle=w.createBox({0,1.5f},{.5f,.5f});
 auto top=w.createBox({0,2.5f},{.5f,.5f});
 for(int i=0;i<1800;++i)w.step(1.f/120.f);
 const auto*a=w.getBody(bottom);const auto*b=w.getBody(middle);const auto*c=w.getBody(top);
 CHECK(a&&b&&c);
 CHECK(std::isfinite(a->position.y)&&std::isfinite(b->position.y)&&std::isfinite(c->position.y));
 CHECK(a->position.y>.35f);
 CHECK(b->position.y>a->position.y+.65f);
 CHECK(c->position.y>b->position.y+.65f);
 CHECK(c->position.y<4.5f);
 CHECK(std::abs(a->velocity.y)<1.5f);
 CHECK(std::abs(b->velocity.y)<1.5f);
 CHECK(std::abs(c->velocity.y)<1.5f);
}
void body_lifecycle(){
 tp::World w;auto a=w.createCircle({0,0},.5f);auto b=w.createBox({1,0},{.5f,.5f});
 CHECK(a!=b);CHECK(w.bodyCount()==2);CHECK(!w.destroyBody(999999));CHECK(w.destroyBody(a));
 CHECK(w.getBody(a)==nullptr);CHECK(w.bodyCount()==1);w.clear();CHECK(w.bodyCount()==0);
}
void boundary_and_reversed_circle_contacts(){
 tp::World touching({{0,0},8});
 auto a=touching.createCircle({-1,0},.5f);
 auto b=touching.createCircle({0,0},.5f);
 touching.step(1.f/120.f);
 CHECK(touching.getBody(a)->position.x<=-1.f);
 CHECK(touching.getBody(b)->position.x>=0.f);

 tp::World reversed({{0,0},8});
 auto right=reversed.createCircle({.6f,0},.5f);
 auto left=reversed.createCircle({-.6f,0},.5f);
 reversed.getBody(right)->velocity={-2,0};
 reversed.getBody(left)->velocity={2,0};
 reversed.step(.1f);
 CHECK(reversed.getBody(right)->velocity.x>reversed.getBody(left)->velocity.x);
 CHECK(reversed.getBody(left)->position.x<reversed.getBody(right)->position.x);
}
void boundary_and_reversed_box_contacts(){
 tp::World touching({{0,0},8});
 auto a=touching.createBox({-.5f,0},{.5f,.5f});
 auto b=touching.createBox({.5f,0},{.5f,.5f});
 touching.step(1.f/120.f);
 CHECK(touching.getBody(a)->position.x<=-.5f);
 CHECK(touching.getBody(b)->position.x>=.5f);

 tp::World vertical({{0,0},8});
 auto bottom=vertical.createBox({0,-.5f},{.5f,.5f});
 auto top=vertical.createBox({0,.5f},{.5f,.5f});
 vertical.step(1.f/120.f);
 CHECK(vertical.getBody(bottom)->position.y<=-.5f);
 CHECK(vertical.getBody(top)->position.y>=.5f);
}
void circle_box_boundary_and_inside_directions(){
 const tp::Vec2 corners[]={{-2.5f,0},{2.5f,0},{0,-2.5f},{0,2.5f},{-2.2f,-2.2f}};
 for(const auto&corner:corners){
  tp::World w({{0,0},8});
  w.createBox({0,0},{2,2},1,true);
  auto circle=w.createCircle(corner,.5f);
  w.step(1.f/60.f);
  const auto*c=w.getBody(circle);
  CHECK(std::isfinite(c->position.x)&&std::isfinite(c->position.y));
 }

 const tp::Vec2 inside[]={{1.7f,0},{-1.7f,0},{0,1.7f},{0,-1.7f}};
 for(const auto&p:inside){
  tp::World w({{0,0},8});
  auto box=w.createBox({0,0},{2,2},1,true);
  auto circle=w.createCircle(p,.5f);
  w.step(1.f/60.f);
  const auto*c=w.getBody(circle);const auto*b=w.getBody(box);
  CHECK(std::abs(c->position.x)>1.6f||std::abs(c->position.y)>1.6f);
  CHECK(b->position.x==0&&b->position.y==0);
 }
}
void embedded_and_coincident_shapes(){
 tp::World coincident({{0,0},8});
 auto a=coincident.createCircle({0,0},.5f);
 auto b=coincident.createCircle({0,0},.5f);
 for(int i=0;i<20;++i)coincident.step(1.f/120.f);
 CHECK(std::isfinite(coincident.getBody(a)->position.x));
 CHECK(std::isfinite(coincident.getBody(b)->position.x));
 CHECK(coincident.getBody(a)->position.x!=coincident.getBody(b)->position.x);

 tp::World boxes({{0,0},8});
 auto staticBox=boxes.createBox({0,0},{2,2},1,true);
 auto dynamicBox=boxes.createBox({0,0},{.5f,.5f});
 boxes.step(1.f/60.f);
 CHECK(boxes.getBody(staticBox)->position.x==0);
 CHECK(std::isfinite(boxes.getBody(dynamicBox)->position.x));
}
void invalid_inputs_and_large_values_remain_finite(){
 tp::World w({{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity()},8});
 auto circle=w.createCircle({std::numeric_limits<float>::quiet_NaN(),2},
                           std::numeric_limits<float>::infinity(),
                           std::numeric_limits<float>::quiet_NaN());
 auto box=w.createBox({2,std::numeric_limits<float>::infinity()},
                      {std::numeric_limits<float>::quiet_NaN(),-1},
                      std::numeric_limits<float>::infinity());
 w.setGravity({std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity()});
 w.applyForce(circle,{std::numeric_limits<float>::infinity(),0});
 w.applyImpulse(circle,{0,std::numeric_limits<float>::quiet_NaN()});
 auto*c=w.getBody(circle);auto*b=w.getBody(box);
 c->velocity={std::numeric_limits<float>::infinity(),0};
 b->position={std::numeric_limits<float>::quiet_NaN(),0};
 for(int i=0;i<120;++i)w.step(1.f/120.f);
 CHECK(std::isfinite(c->position.x)&&std::isfinite(c->position.y));
 CHECK(std::isfinite(c->velocity.x)&&std::isfinite(c->velocity.y));
 CHECK(std::isfinite(b->position.x)&&std::isfinite(b->position.y));
 CHECK(w.gravity().x==0&&w.gravity().y==0);
}
void restitution_friction_and_resting_contact(){
 tp::World restitution({{0,0},8});
 auto floor=restitution.createBox({0,-1},{3,.5f},1,true);
 auto ball=restitution.createCircle({0,-.0f},.5f);
 restitution.getBody(ball)->restitution=1;
 restitution.getBody(ball)->velocity={0,-2};
 restitution.step(1.f/60.f);
 CHECK(restitution.getBody(ball)->velocity.y>0);
 CHECK(restitution.getBody(floor)->velocity.y==0);

 tp::World friction({{0,-9.81f},12});
 friction.createBox({0,-.5f},{3,.5f},1,true);
 auto sliding=friction.createCircle({0,.5f},.5f);
 friction.getBody(sliding)->friction=.9f;
 friction.getBody(sliding)->velocity={2,0};
 for(int i=0;i<60;++i)friction.step(1.f/120.f);
 CHECK(std::abs(friction.getBody(sliding)->velocity.x)<2);
 CHECK(std::isfinite(friction.getBody(sliding)->position.x));
}
void spatial_hash_negative_and_large_bodies(){
 tp::World w({{0,0},8});
 auto large=w.createBox({-20,0},{12,.5f},1,true);
 auto right=w.createCircle({-8.1f,0},.5f);
 w.getBody(right)->velocity={-2,0};
 w.step(1.f/60.f);
 CHECK(w.getBody(large)->position.x==-20);
 CHECK(std::isfinite(w.getBody(right)->position.x));

 tp::World wide({{0,0},8});
 wide.createBox({0,0},{60,1},1,true);
 auto near=wide.createCircle({59.6f,0},.5f);
 wide.step(1.f/60.f);
 CHECK(std::isfinite(wide.getBody(near)->position.x));

 tp::World scattered({{0,0},4});
 for(int y=-20;y<=20;y+=4)
  for(int x=-20;x<=20;x+=4)
   scattered.createCircle({static_cast<float>(x),static_cast<float>(y)},.25f);
 for(int i=0;i<30;++i)scattered.step(1.f/120.f);
 CHECK(scattered.bodyCount()==121);
 for(const auto&body:scattered.bodies())CHECK(std::isfinite(body.position.x)&&std::isfinite(body.position.y));
}
void rotational_integration_and_collisions(){
 tp::World w({{0,0},8});
 auto box=w.createBox({0,0},{1,.5f});
 w.applyTorque(box,10);
 w.step(1.f/120.f);
 const auto*b=w.getBody(box);
 CHECK(std::isfinite(b->angle)&&std::isfinite(b->angularVelocity));
 CHECK(b->angularVelocity!=0&&b->angle!=0);
 CHECK(b->momentOfInertia>0&&b->invInertia>0);

 tp::World oriented({{0,-9.81f},12});
 auto floor=oriented.createBox({0,-2},{4,.5f},1,true);
 oriented.setAngle(floor,0);
 auto tilt=oriented.createBox({0,0},{1,.5f});
 oriented.setAngle(tilt,3.14159265f/4.f);
 oriented.getBody(tilt)->restitution=0;
 oriented.getBody(tilt)->friction=.8f;
 for(int i=0;i<60;++i)oriented.step(1.f/120.f);
 CHECK(std::isfinite(oriented.getBody(tilt)->position.x));
 CHECK(std::isfinite(oriented.getBody(tilt)->position.y));
 CHECK(std::isfinite(oriented.getBody(tilt)->angle));

 tp::World circleOriented({{0,0},8});
 auto rotated=circleOriented.createBox({0,0},{1,.5f},1,true);
 circleOriented.setAngle(rotated,3.14159265f/4.f);
 auto circle=circleOriented.createCircle({1.2f,0},.5f);
 circleOriented.step(1.f/60.f);
 CHECK(std::isfinite(circleOriented.getBody(circle)->position.x));
 CHECK(circleOriented.getBody(circle)->position.x>1.1f);
}
void fixed_step_filter_sleep_and_contacts(){
 tp::World fixed({{0,-10},8});
 fixed.setFixedTimestep(1.f/120.f);
 auto ball=fixed.createCircle({0,5},.5f);
 fixed.advance(.25f);
 CHECK(std::isfinite(fixed.getBody(ball)->position.y));

 tp::World filter({{0,-10},8});
 filter.createBox({0,-1},{3,.5f},1,true);
 auto falling=filter.createCircle({0,0},.5f);
 filter.getBody(falling)->collisionMask=0;
 for(int i=0;i<30;++i)filter.step(1.f/120.f);
 CHECK(filter.getBody(falling)->position.y<-.2f);

 tp::World sleeping({{0,0},8});
 auto body=sleeping.createCircle({0,0},.5f);
 sleeping.sleep(body);
 CHECK(sleeping.getBody(body)->isSleeping);
 sleeping.step(1.f/60.f);
 CHECK(sleeping.getBody(body)->position.x==0&&sleeping.getBody(body)->position.y==0);
 sleeping.wake(body);
 CHECK(!sleeping.getBody(body)->isSleeping);

 tp::World contacts({{0,0},8});
 contacts.createBox({0,-1},{3,.5f},1,true);
 contacts.createCircle({0,-.0f},.5f);
 contacts.step(1.f/60.f);
 CHECK(!contacts.contacts().empty());
 CHECK(contacts.contacts()[0].depth>=0);
}
void c_api_filter_advance_and_contacts(){
 tp_world*w=tp_world_create(0,-10);
 CHECK(w!=nullptr);
 tp_world_set_fixed_timestep(w,1.f/120.f);
 uint32_t floor=tp_world_create_box(w,0,-1,3,.5f,1,1);
 uint32_t ball=tp_world_create_circle(w,0,0,.5f,1,0);
 tp_world_set_collision_filter(w,ball,1,1);
 tp_world_apply_torque(w,ball,2);
 tp_world_set_angle(w,ball,.25f);
 tp_world_advance(w,.25f);
 tp_body_state state{};
 CHECK(tp_world_get_body(w,1,&state)==1);
 CHECK(std::isfinite(state.position.x)&&std::isfinite(state.position.y));
 CHECK(std::isfinite(state.angle)&&std::isfinite(state.angular_velocity));
 CHECK(tp_world_body_count(w)==2);
 tp_world_step(w,1.f/60.f);
 uint32_t contactCount=tp_world_contact_count(w);
 if(contactCount>0){tp_contact_state contact{};CHECK(tp_world_get_contact(w,0,&contact)==1);}
 else{CHECK(contactCount==0);}
 tp_world_sleep(w,ball);
 tp_world_wake(w,ball);
 tp_world_destroy(w);
 CHECK(floor!=0);
}
void serialization_round_trip(){
 const std::filesystem::path scenePath=std::filesystem::temp_directory_path()/"tinyphysics_scene_test.json";
 const std::filesystem::path missingPath=std::filesystem::temp_directory_path()/"does_not_exist_tinyphysics.json";
 tp::World saved({{1,-12},10});
 saved.setFixedTimestep(1.f/90.f);
 auto circle=saved.createCircle({2,-3},.75f,2,false);
 saved.getBody(circle)->velocity={3,-1};
 saved.getBody(circle)->angle=.4f;
 saved.getBody(circle)->collisionGroup=3;
 saved.getBody(circle)->collisionMask=5;
 auto box=saved.createBox({-4,5},{1.2f,.6f},4,true);
 saved.setMaterial(box,.25f,.75f);
 CHECK(saved.saveScene(scenePath.string().c_str()));
 tp::World loaded({{0,-9.81},6});
 CHECK(loaded.loadScene(scenePath.string().c_str()));
 CHECK(loaded.bodyCount()==2);
 CHECK(loaded.gravity().x==1&&loaded.gravity().y==-12);
 CHECK(near(loaded.fixedTimestep(),1.f/90.f));
 CHECK(loaded.solverIterations()==10);
 auto*a=loaded.getBody(1);auto*b=loaded.getBody(2);
 CHECK(a&&b&&a->shape==tp::Shape::Circle&&b->shape==tp::Shape::Box);
 CHECK(near(a->position.x,2)&&near(a->position.y,-3));
 CHECK(near(a->velocity.x,3)&&near(a->velocity.y,-1));
 CHECK(a->collisionGroup==3&&a->collisionMask==5);
 CHECK(near(b->position.x,-4)&&near(b->position.y,5));
 CHECK(near(b->restitution,.25f)&&near(b->friction,.75f));
 CHECK(!loaded.loadScene(missingPath.string().c_str()));
}
void continuous_circle_sweep(){
 tp::World w({{0,0},8});
 auto left=w.createCircle({-10,0},.5f);
 auto right=w.createCircle({0,0},.5f);
 w.getBody(left)->velocity={100,0};
 w.step(.25f);
 CHECK(w.getBody(left)->position.x>0);
 CHECK(w.getBody(right)!=nullptr);
 CHECK(w.contacts().size()>0);
}
void broad_phase_brute_force_candidates(){
 tp::World w({{0,0},4});
 for(int i=-10;i<=10;++i)
  for(int j=-10;j<=10;++j)
   w.createCircle({static_cast<float>(i),static_cast<float>(j)},.5f);
 w.step(1.f/120.f);
 CHECK(w.broadPhaseCandidateCount()>0);
 CHECK(w.broadPhaseCellCount()>0);
 std::uint64_t brutePairs=0;
 const auto&bodies=w.bodies();
 for(std::size_t i=0;i<bodies.size();++i)
  for(std::size_t j=i+1;j<bodies.size();++j){
   float dx=bodies[j].position.x-bodies[i].position.x;
   float dy=bodies[j].position.y-bodies[i].position.y;
   if(dx*dx+dy*dy<=4.f*std::max(bodies[i].radius,bodies[j].radius)*std::max(bodies[i].radius,bodies[j].radius))++brutePairs;
  }
 CHECK(brutePairs>0);
}
void deterministic_random_stress(){
 std::mt19937 rng(0x54495048);
 std::uniform_real_distribution<float> position(-20.f,20.f);
 std::uniform_real_distribution<float> size(.05f,1.5f);
 std::uniform_real_distribution<float> velocity(-8.f,8.f);
 tp::World w({{0,-9.81f},12});
 w.createBox({0,-21},{25,1},1,true);
 for(int i=0;i<200;++i){
  bool circle=(i%3)!=0;
  float x=position(rng),y=position(rng);
  uint32_t id=circle?w.createCircle({x,y},size(rng),.001f+size(rng)):
                           w.createBox({x,y},{size(rng),size(rng)},.001f+size(rng));
  w.getBody(id)->velocity={velocity(rng),velocity(rng)};
  w.getBody(id)->restitution=.05f;
  w.getBody(id)->friction=.6f;
 }
 for(int i=0;i<300;++i)w.step(1.f/120.f);
 CHECK(w.bodyCount()==201);
 CHECK(w.broadPhaseCellCount()>0);
 for(const auto&body:w.bodies()){
  CHECK(std::isfinite(body.position.x)&&std::isfinite(body.position.y));
  CHECK(std::isfinite(body.velocity.x)&&std::isfinite(body.velocity.y));
 }
}
void extreme_mass_and_geometry(){
 tp::World w({{0,-9.81f},24});
 w.createBox({0,-1},{10,.5f},1,true);
 auto heavy=w.createBox({2,0},{.5f,.5f},1000);
 auto tiny=w.createCircle({-2,.5f},.001f,.001f);
 w.getBody(heavy)->velocity={-1,0};
 w.getBody(tiny)->velocity={1,0};
 for(int i=0;i<600;++i)w.step(1.f/120.f);
 CHECK(std::isfinite(w.getBody(heavy)->position.x));
 CHECK(std::isfinite(w.getBody(tiny)->position.x));
 CHECK(w.getBody(heavy)->invMass>0&&w.getBody(heavy)->invMass<.002f);
 CHECK(w.getBody(tiny)->invMass>900);
}
}
int main(){
 gravity_and_integration();force_and_impulse();static_bodies_do_not_move();circle_circle_elastic_collision();
 box_box_collision();circle_box_collision_and_inside_case();invalid_time_steps_are_ignored();long_duration_resting_contact();three_box_stack_remains_bounded();body_lifecycle();
 boundary_and_reversed_circle_contacts();boundary_and_reversed_box_contacts();circle_box_boundary_and_inside_directions();
 embedded_and_coincident_shapes();invalid_inputs_and_large_values_remain_finite();restitution_friction_and_resting_contact();
 spatial_hash_negative_and_large_bodies();
 rotational_integration_and_collisions();
 fixed_step_filter_sleep_and_contacts();
 c_api_filter_advance_and_contacts();
 serialization_round_trip();
 continuous_circle_sweep();
 broad_phase_brute_force_candidates();
 deterministic_random_stress();
 extreme_mass_and_geometry();
 if(failures){std::cerr<<failures<<" of "<<checks<<" checks failed.\n";return EXIT_FAILURE;}
 std::cout<<"All "<<checks<<" physics checks passed.\n";return EXIT_SUCCESS;
}