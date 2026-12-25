#include "tinyphysics/physics.hpp"
#include <cassert>
#include <cmath>
int main(){tp::World w({{0,-10},8});auto floor=w.createBox({0,-2},{10,.5f},1,true);auto ball=w.createCircle({0,2},.5f);assert(floor!=ball&&w.bodyCount()==2);for(int i=0;i<240;++i)w.step(1.f/120.f);const auto*b=w.getBody(ball);assert(b&&std::isfinite(b->position.y));assert(b->position.y>-1.6f);assert(w.destroyBody(ball)&&w.bodyCount()==1);return 0;}
