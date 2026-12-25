#include "tinyphysics/physics.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
namespace tp { namespace {
float dot(Vec2 a,Vec2 b){return a.x*b.x+a.y*b.y;}
float len(Vec2 a){return std::sqrt(dot(a,a));}
Vec2 norm(Vec2 a){float l=len(a);return l>1e-7f?a*(1.0f/l):Vec2{1,0};}
float finiteOr(float value,float fallback){return std::isfinite(value)?value:fallback;}
Vec2 finiteOr(Vec2 value,Vec2 fallback){
 return {finiteOr(value.x,fallback.x),finiteOr(value.y,fallback.y)};
}
struct PairHash{
 std::size_t operator()(const std::pair<std::size_t,std::size_t>&pair)const noexcept{
  std::uint64_t lo=static_cast<std::uint64_t>(pair.first);
  std::uint64_t hi=static_cast<std::uint64_t>(pair.second);
  lo^=lo>>33;lo*=0xff51afd7ed558ccdULL;
  lo^=hi+(0x9e3779b97f4a7c15ULL+(lo<<6)+(lo>>2));
  return static_cast<std::size_t>(lo);
 }
};
struct BroadPhaseCell{
 std::int64_t x{};
 std::int64_t y{};
 bool operator==(const BroadPhaseCell&)const=default;
};
struct BroadPhaseCellHash{
 std::size_t operator()(const BroadPhaseCell&cell)const noexcept{
  std::uint64_t x=static_cast<std::uint64_t>(cell.x);
  std::uint64_t y=static_cast<std::uint64_t>(cell.y);
  x^=x>>33;x*=0xff51afd7ed558ccdULL;
  y^=y>>33;y*=0xc4ceb9fe1a85ec53ULL;
  return static_cast<std::size_t>(x^(y+0x9e3779b97f4a7c15ULL+(x<<6)+(x>>2)));
 }
};
class IBroadPhase{
public:
 virtual ~IBroadPhase()=default;
 virtual void rebuild(const std::vector<Body>&bodies)=0;
 virtual std::vector<std::pair<std::size_t,std::size_t>> candidates()const=0;
};
class SpatialHashBroadPhase:public IBroadPhase{
 static constexpr float cellSize_=2.f;
 static constexpr int maxSpannedCellsPerAxis_=64;
 std::unordered_map<BroadPhaseCell,std::vector<std::size_t>,BroadPhaseCellHash>cells_;
 std::vector<std::size_t>largeBodies_;
 std::vector<std::pair<std::size_t,std::size_t>>candidates_;
 static std::int64_t cellIndex(float coordinate){
  if(!std::isfinite(coordinate))return 0;
  double index=std::floor(static_cast<double>(coordinate)/cellSize_);
  return static_cast<std::int64_t>(std::clamp(index,-9000000000000000.0,9000000000000000.0));
 }
public:
 void rebuild(const std::vector<Body>&bodies)override{
  cells_.clear();largeBodies_.clear();candidates_.clear();
  std::unordered_set<std::pair<std::size_t,std::size_t>,PairHash>pairs;
  for(std::size_t i=0;i<bodies.size();++i){
   const Body&b=bodies[i];
   float halfX=b.shape==Shape::Circle?b.radius:b.halfSize.x;
   float halfY=b.shape==Shape::Circle?b.radius:b.halfSize.y;
   if(!std::isfinite(b.position.x)||!std::isfinite(b.position.y)||
      !std::isfinite(halfX)||!std::isfinite(halfY)||halfX<=0||halfY<=0)continue;
   float minX=b.position.x-halfX,maxX=b.position.x+halfX;
   float minY=b.position.y-halfY,maxY=b.position.y+halfY;
   if(!std::isfinite(minX)||!std::isfinite(maxX)||!std::isfinite(minY)||!std::isfinite(maxY))continue;
   std::int64_t minCx=cellIndex(minX),maxCx=cellIndex(maxX);
   std::int64_t minCy=cellIndex(minY),maxCy=cellIndex(maxY);
   std::uint64_t spanX=static_cast<std::uint64_t>(std::llabs(static_cast<long long>(maxCx-minCx)));
   std::uint64_t spanY=static_cast<std::uint64_t>(std::llabs(static_cast<long long>(maxCy-minCy)));
   if(spanX>maxSpannedCellsPerAxis_||spanY>maxSpannedCellsPerAxis_){
    largeBodies_.push_back(i);
   }else{
    for(std::int64_t y=minCy;y<=maxCy;++y)
     for(std::int64_t x=minCx;x<=maxCx;++x)
      cells_[{x,y}].push_back(i);
   }
  }
  for(const auto&entry:cells_)
   for(std::size_t a=0;a<entry.second.size();++a)
    for(std::size_t b=a+1;b<entry.second.size();++b){
     std::size_t first=std::min(entry.second[a],entry.second[b]);
     std::size_t second=std::max(entry.second[a],entry.second[b]);
     pairs.emplace(first,second);
    }
  for(std::size_t large:largeBodies_)
   for(std::size_t i=0;i<bodies.size();++i)
    if(i!=large)pairs.emplace(std::min(i,large),std::max(i,large));
  candidates_.assign(pairs.begin(),pairs.end());
 }
 std::vector<std::pair<std::size_t,std::size_t>>candidates()const override{return candidates_;}
};
struct Manifold{Vec2 n{};float depth{};bool hit{};};
Manifold collision(const Body&a,const Body&b){
 if(a.shape==Shape::Circle&&b.shape==Shape::Circle){
  if(!std::isfinite(a.radius)||!std::isfinite(b.radius)||a.radius<=0||b.radius<=0)return{};
  Vec2 d=b.position-a.position;
  if(!std::isfinite(d.x)||!std::isfinite(d.y))return{};
  float r=a.radius+b.radius,d2=dot(d,d);
  if(d2>r*r)return{};
  if(d2<=1e-12f)return{{1,0},r,true};
  float dist=std::sqrt(d2);
  return{d*(1/dist),r-dist,true};
 }
 if(a.shape==Shape::Box&&b.shape==Shape::Box){
  if(!std::isfinite(a.halfSize.x)||!std::isfinite(a.halfSize.y)||!std::isfinite(b.halfSize.x)||!std::isfinite(b.halfSize.y))return{};
  if(a.halfSize.x<=0||a.halfSize.y<=0||b.halfSize.x<=0||b.halfSize.y<=0)return{};
  Vec2 d=b.position-a.position;
  if(!std::isfinite(d.x)||!std::isfinite(d.y))return{};
  float ox=a.halfSize.x+b.halfSize.x-std::abs(d.x),oy=a.halfSize.y+b.halfSize.y-std::abs(d.y);
  if(ox<0||oy<0)return{};
  // Resolve along the axis with the smaller penetration depth.
  return{ox<oy?Vec2{d.x<0?-1.f:1.f,0}:Vec2{0,d.y<0?-1.f:1.f},std::min(ox,oy),true};
 }
 const bool swapped=a.shape==Shape::Box;
 const Body&circle=swapped?b:a;
 const Body&box=swapped?a:b;
 if(!std::isfinite(circle.radius)||circle.radius<=0||
    !std::isfinite(box.halfSize.x)||!std::isfinite(box.halfSize.y)||
    box.halfSize.x<=0||box.halfSize.y<=0)return{};
 const Vec2 local=circle.position-box.position;
 if(!std::isfinite(local.x)||!std::isfinite(local.y))return{};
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
  if(!std::isfinite(distanceSquared)||distanceSquared>circle.radius*circle.radius)return{};
  if(distanceSquared<=1e-12f){
   normal={local.x>=0?-1.f:1.f,0};
   depth=circle.radius;
  }else{
   float distance=std::sqrt(distanceSquared);
   normal=delta*(1.0f/distance);
   depth=circle.radius-distance;
  }
 }
 return{swapped?normal*-1.0f:normal,depth,true};
}
void resolve(Body&a,Body&b,const Manifold&m){
 float inv=a.invMass+b.invMass;if(!m.hit||inv<=0)return;
 Vec2 rv=b.velocity-a.velocity;float vn=dot(rv,m.n);
 float normalImpulse=0;
 if(vn<0){float e=std::min(finiteOr(a.restitution,0.f),finiteOr(b.restitution,0.f));normalImpulse=-(1+e)*vn/inv;Vec2 impulse=m.n*normalImpulse;
  a.velocity+=impulse*(-a.invMass);b.velocity+=impulse*b.invMass;
 }
 rv=b.velocity-a.velocity;Vec2 t=rv-m.n*dot(rv,m.n);
 if(dot(t,t)>1e-10f){
  t=norm(t);float jt=-dot(rv,t)/inv;
  float mu=std::sqrt(std::max(0.f,finiteOr(a.friction,0.f))*std::max(0.f,finiteOr(b.friction,0.f)));
 jt=std::clamp(jt,-normalImpulse*mu,normalImpulse*mu);
  Vec2 f=t*jt;a.velocity+=f*(-a.invMass);b.velocity+=f*b.invMass;
 }
 constexpr float percent=.8f,slop=.005f;Vec2 corr=m.n*(std::max(m.depth-slop,0.f)*percent/inv);
 a.position+=corr*(-a.invMass);b.position+=corr*b.invMass;
}
}
World::World(WorldConfig c):
 config_{{finiteOr(c.gravity.x,0),finiteOr(c.gravity.y,0)},
         std::max(1,c.solverIterations)}{}
std::uint32_t World::createCircle(Vec2 p,float r,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Circle;b.position=finiteOr(p,{0,0});b.radius=std::max(finiteOr(r,.001f),.001f);b.mass=std::max(finiteOr(m,.001f),.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;bodies_.push_back(b);return b.id;}
std::uint32_t World::createBox(Vec2 p,Vec2 h,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Box;b.position=finiteOr(p,{0,0});b.halfSize={std::max(finiteOr(h.x,.001f),.001f),std::max(finiteOr(h.y,.001f),.001f)};b.mass=std::max(finiteOr(m,.001f),.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;bodies_.push_back(b);return b.id;}
bool World::destroyBody(std::uint32_t id){auto i=std::find_if(bodies_.begin(),bodies_.end(),[&](const Body&b){return b.id==id;});if(i==bodies_.end())return false;bodies_.erase(i);return true;}
Body*World::getBody(std::uint32_t id){for(auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
const Body*World::getBody(std::uint32_t id)const{for(const auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
void World::setGravity(Vec2 gravity){
 config_.gravity=finiteOr(gravity,{0,0});
}
void World::applyForce(std::uint32_t id,Vec2 f){
 if(!std::isfinite(f.x)||!std::isfinite(f.y))return;
 if(auto*b=getBody(id);b&&!b->isStatic)b->force+=f;
}
void World::applyImpulse(std::uint32_t id,Vec2 i){
 if(!std::isfinite(i.x)||!std::isfinite(i.y))return;
 if(auto*b=getBody(id);b&&!b->isStatic)b->velocity+=i*b->invMass;
}
void World::step(float dt){
 if(dt<=0||!std::isfinite(dt))return;
 for(auto&b:bodies_){
  b.position=finiteOr(b.position,{0,0});
  b.velocity=finiteOr(b.velocity,{0,0});
  b.force=finiteOr(b.force,{0,0});
  b.restitution=std::clamp(finiteOr(b.restitution,0.f),0.f,1.f);
  b.friction=std::max(finiteOr(b.friction,0.f),0.f);
  b.radius=std::max(finiteOr(b.radius,.001f),.001f);
  b.halfSize={std::max(finiteOr(b.halfSize.x,.001f),.001f),std::max(finiteOr(b.halfSize.y,.001f),.001f)};
  b.mass=std::max(finiteOr(b.mass,.001f),.001f);
  b.invMass=b.isStatic?0:1/b.mass;
  if(!b.isStatic){
   b.velocity+=(config_.gravity+b.force*b.invMass)*dt;
   b.position+=b.velocity*dt;
   b.force={};
   if(!std::isfinite(b.position.x)||!std::isfinite(b.position.y)||!std::isfinite(b.velocity.x)||!std::isfinite(b.velocity.y)){
    b.position={0,0};b.velocity={};
   }
  }
 }
 SpatialHashBroadPhase broadPhase;
 broadPhase.rebuild(bodies_);
 for(int k=0;k<std::max(1,config_.solverIterations);++k)
  for(const auto&pair:broadPhase.candidates()){
    auto&a=bodies_[pair.first];auto&b=bodies_[pair.second];
    if(a.isStatic&&b.isStatic)continue;
    auto m=collision(a,b);
    if(m.hit)resolve(a,b,m);
   }
}
void World::clear(){bodies_.clear();nextId_=1;}
}
