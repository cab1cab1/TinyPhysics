#include "tinyphysics/physics.hpp"
#include <algorithm>
#include <cmath>
namespace tp { namespace {
float dot(Vec2 a,Vec2 b){return a.x*b.x+a.y*b.y;}
float len(Vec2 a){return std::sqrt(dot(a,a));}
Vec2 norm(Vec2 a){float l=len(a);return l>1e-7f?a*(1.0f/l):Vec2{1,0};}
struct Manifold{Vec2 n{};float depth{};bool hit{};};
Manifold collision(const Body&a,const Body&b){
 if(a.shape==Shape::Circle&&b.shape==Shape::Circle){
  Vec2 d=b.position-a.position;float r=a.radius+b.radius,d2=dot(d,d);
  if(d2>=r*r)return{};
  float dist=std::sqrt(std::max(d2,1e-12f));
  return{d*(1/dist),r-dist,true};
 }
 if(a.shape==Shape::Box&&b.shape==Shape::Box){
  Vec2 d=b.position-a.position;
  float ox=a.halfSize.x+b.halfSize.x-std::abs(d.x),oy=a.halfSize.y+b.halfSize.y-std::abs(d.y);
  if(ox<=0||oy<=0)return{};
  // Resolve along the axis with the smaller penetration depth.
  return{ox<oy?Vec2{d.x<0?-1.f:1.f,0}:Vec2{0,d.y<0?-1.f:1.f},std::min(ox,oy),true};
 }
 const bool swapped=a.shape==Shape::Box;
 const Body&circle=swapped?b:a;
 const Body&box=swapped?a:b;
 const Vec2 local=circle.position-box.position;
 Vec2 normal;
 float depth;
 const bool inside=std::abs(local.x)<=box.halfSize.x&&std::abs(local.y)<=box.halfSize.y;
 if(inside){
  const float dx=box.halfSize.x-std::abs(local.x),dy=box.halfSize.y-std::abs(local.y);
  // Correction moves the circle opposite the manifold normal, out through its nearest face.
  if(dx<dy){normal={local.x<0?1.f:-1.f,0};depth=circle.radius+dx;}
  else{normal={0,local.y<0?1.f:-1.f};depth=circle.radius+dy;}
 }else{
  Vec2 closest{
   std::clamp(circle.position.x,box.position.x-box.halfSize.x,box.position.x+box.halfSize.x),
   std::clamp(circle.position.y,box.position.y-box.halfSize.y,box.position.y+box.halfSize.y)
  };
  Vec2 delta=closest-circle.position;
  float distanceSquared=dot(delta,delta);
  if(distanceSquared>=circle.radius*circle.radius)return{};
  float distance=std::sqrt(std::max(distanceSquared,1e-12f));
  normal=delta*(1.0f/distance);
  depth=circle.radius-distance;
 }
 return{swapped?normal*-1.0f:normal,depth,true};
}
void resolve(Body&a,Body&b,const Manifold&m){
 float inv=a.invMass+b.invMass;if(!m.hit||inv<=0)return;
 Vec2 rv=b.velocity-a.velocity;float vn=dot(rv,m.n);
 if(vn<0){float e=std::min(a.restitution,b.restitution),j=-(1+e)*vn/inv;Vec2 impulse=m.n*j;
  a.velocity+=impulse*(-a.invMass);b.velocity+=impulse*b.invMass;
  rv=b.velocity-a.velocity;Vec2 t=rv-m.n*dot(rv,m.n);
  if(dot(t,t)>1e-10f){t=norm(t);float jt=-dot(rv,t)/inv,mu=std::sqrt(a.friction*b.friction);jt=std::clamp(jt,-j*mu,j*mu);Vec2 f=t*jt;a.velocity+=f*(-a.invMass);b.velocity+=f*b.invMass;}
 }
 constexpr float percent=.8f,slop=.005f;Vec2 corr=m.n*(std::max(m.depth-slop,0.f)*percent/inv);
 a.position+=corr*(-a.invMass);b.position+=corr*b.invMass;
}
}
World::World(WorldConfig c):config_(c){}
std::uint32_t World::createCircle(Vec2 p,float r,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Circle;b.position=p;b.radius=std::max(r,.001f);b.mass=std::max(m,.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;bodies_.push_back(b);return b.id;}
std::uint32_t World::createBox(Vec2 p,Vec2 h,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Box;b.position=p;b.halfSize={std::max(h.x,.001f),std::max(h.y,.001f)};b.mass=std::max(m,.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;bodies_.push_back(b);return b.id;}
bool World::destroyBody(std::uint32_t id){auto i=std::find_if(bodies_.begin(),bodies_.end(),[&](const Body&b){return b.id==id;});if(i==bodies_.end())return false;bodies_.erase(i);return true;}
Body*World::getBody(std::uint32_t id){for(auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
const Body*World::getBody(std::uint32_t id)const{for(const auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
void World::applyForce(std::uint32_t id,Vec2 f){if(auto*b=getBody(id);b&&!b->isStatic)b->force+=f;}
void World::applyImpulse(std::uint32_t id,Vec2 i){if(auto*b=getBody(id);b&&!b->isStatic)b->velocity+=i*b->invMass;}
void World::step(float dt){if(dt<=0||!std::isfinite(dt))return;for(auto&b:bodies_)if(!b.isStatic){b.velocity+=(config_.gravity+b.force*b.invMass)*dt;b.position+=b.velocity*dt;b.force={};}
 for(int k=0;k<std::max(1,config_.solverIterations);++k)for(std::size_t i=0;i<bodies_.size();++i)for(std::size_t j=i+1;j<bodies_.size();++j){auto&a=bodies_[i];auto&b=bodies_[j];if(a.isStatic&&b.isStatic)continue;auto m=collision(a,b);if(m.hit)resolve(a,b,m);}}
void World::clear(){bodies_.clear();nextId_=1;}
}
