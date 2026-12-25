#include <tinyphysics/physics.hpp>

int main(){
 tp::World world({{0,-9.81f},8});
 auto floor=world.createBox({0,-2},{4,.5f},1,true);
 auto ball=world.createCircle({0,1},.5f);
 world.applyImpulse(ball,{2,0});
 world.advance(1.f/60.f);
 return world.getBody(floor)&&world.getBody(ball)?0:1;
}
