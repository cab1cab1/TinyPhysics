#include "tinyphysics/physics.hpp"
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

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
 std::cerr << "STACK positions=" << a->position.y << "," << b->position.y << "," << c->position.y << " velocities=" << a->velocity.y << "," << b->velocity.y << "," << c->velocity.y << '\n';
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
}
int main(){
 gravity_and_integration();force_and_impulse();static_bodies_do_not_move();circle_circle_elastic_collision();
 box_box_collision();circle_box_collision_and_inside_case();invalid_time_steps_are_ignored();long_duration_resting_contact();three_box_stack_remains_bounded();body_lifecycle();
 if(failures){std::cerr<<failures<<" of "<<checks<<" checks failed.\n";return EXIT_FAILURE;}
 std::cout<<"All "<<checks<<" physics checks passed.\n";return EXIT_SUCCESS;
}