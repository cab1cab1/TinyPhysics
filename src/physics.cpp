#include "tinyphysics/physics.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <string>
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
Vec2 angularVelocity(Vec2 r,float w){return {-w*r.y,w*r.x};}
float scalarCross(Vec2 a,Vec2 b){return a.x*b.y-a.y*b.x;}
Vec2 rotate(Vec2 v,float angle){
 float c=std::cos(angle),s=std::sin(angle);
 return {c*v.x-s*v.y,s*v.x+c*v.y};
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
 virtual std::size_t cellCount()const=0;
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
 std::size_t cellCount()const override{return cells_.size();}
 void rebuild(const std::vector<Body>&bodies)override{
  cells_.clear();largeBodies_.clear();candidates_.clear();
  std::unordered_set<std::pair<std::size_t,std::size_t>,PairHash>pairs;
  for(std::size_t i=0;i<bodies.size();++i){
   const Body&b=bodies[i];
   float halfX=b.shape==Shape::Circle?b.radius:
    std::abs(std::cos(b.angle))*b.halfSize.x+std::abs(std::sin(b.angle))*b.halfSize.y;
   float halfY=b.shape==Shape::Circle?b.radius:
    std::abs(std::sin(b.angle))*b.halfSize.x+std::abs(std::cos(b.angle))*b.halfSize.y;
   if(!std::isfinite(b.position.x)||!std::isfinite(b.position.y)||
      !std::isfinite(halfX)||!std::isfinite(halfY)||halfX<=0||halfY<=0)continue;
   float minX=std::min(b.position.x,b.previousPosition.x)-halfX,maxX=std::max(b.position.x,b.previousPosition.x)+halfX;
   float minY=std::min(b.position.y,b.previousPosition.y)-halfY,maxY=std::max(b.position.y,b.previousPosition.y)+halfY;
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
struct Manifold{Vec2 n{};float depth{};Vec2 contact{};bool hit{};};
float jsonNumber(const std::string&object,const char*key,float fallback=0){
 std::string needle="\"";needle+=key;needle+="\"";
 std::size_t pos=object.find(needle);
 if(pos==std::string::npos)return fallback;
 pos=object.find(':',pos);
 if(pos==std::string::npos)return fallback;
 char*end=nullptr;
 float value=std::strtof(object.c_str()+pos+1,&end);
 return end!=object.c_str()+pos+1&&std::isfinite(value)?value:fallback;
}
bool jsonBool(const std::string&object,const char*key,bool fallback=false){
 std::string needle="\"";needle+=key;needle+="\"";
 std::size_t pos=object.find(needle);
 if(pos==std::string::npos)return fallback;
 pos=object.find(':',pos);
 if(pos==std::string::npos)return fallback;
 std::size_t value=object.find_first_not_of(" \t\r\n",pos+1);
 if(value==std::string::npos)return fallback;
 if(object.compare(value,4,"true")==0)return true;
 if(object.compare(value,5,"false")==0)return false;
 return fallback;
}
std::string jsonObject(const std::string&text,const char*key){
 std::string needle="\"";needle+=key;needle+="\"";
 std::size_t pos=text.find(needle);
 if(pos==std::string::npos)return {};
 pos=text.find('{',pos);
 if(pos==std::string::npos)return {};
 int depth=0;
 for(std::size_t i=pos;i<text.size();++i){
  if(text[i]=='{')++depth;
  if(text[i]=='}'&&--depth==0)return text.substr(pos,i-pos+1);
 }
 return {};
}
std::string jsonArray(const std::string&text,const char*key){
 std::string needle="\"";needle+=key;needle+="\"";
 std::size_t pos=text.find(needle);
 if(pos==std::string::npos)return {};
 pos=text.find('[',pos);
 if(pos==std::string::npos)return {};
 int depth=0;
 for(std::size_t i=pos;i<text.size();++i){
  if(text[i]=='[')++depth;
  if(text[i]==']'&&--depth==0)return text.substr(pos,i-pos+1);
 }
 return {};
}
std::vector<std::string>jsonObjects(const std::string&array){
 std::vector<std::string>objects;
 int depth=0;
 std::size_t start=std::string::npos;
 for(std::size_t i=0;i<array.size();++i){
  if(array[i]=='{'){
   if(depth++==0)start=i;
  }else if(array[i]=='}'){
   if(--depth==0&&start!=std::string::npos){
    objects.push_back(array.substr(start,i-start+1));
    start=std::string::npos;
   }
  }
 }
 return objects;
}
Manifold collision(const Body&a,const Body&b){
 if(a.shape==Shape::Circle&&b.shape==Shape::Circle){
  if(!std::isfinite(a.radius)||!std::isfinite(b.radius)||a.radius<=0||b.radius<=0)return{};
  Vec2 d=b.position-a.position;
  if(!std::isfinite(d.x)||!std::isfinite(d.y))return{};
  float r=a.radius+b.radius,d2=dot(d,d);
  if(d2>r*r){
   Vec2 rel0=a.previousPosition-b.previousPosition;
   Vec2 rel1=a.position-b.position;
   Vec2 rel=rel1-rel0;
   float aa=dot(rel,rel);
   if(aa>1e-12f){
    float bb=2.f*dot(rel0,rel);
    float cc=dot(rel0,rel0)-r*r;
    float disc=bb*bb-4.f*aa*cc;
    if(disc>=0){
     float root=std::sqrt(std::max(disc,0.f));
     float t=(-bb-root)/(2.f*aa);
     if(t>=0&&t<=1){
      Vec2 impactA=a.previousPosition+(a.position-a.previousPosition)*t;
      Vec2 n=b.position-a.position;
      float nl=len(n);
      if(nl<=1e-7f)n={1,0};else n=n*(1.f/nl);
      Vec2 contact=impactA+n*a.radius;
      return{n,0,contact,true};
     }
    }
   }
  }
  if(d2>r*r)return{};
  if(d2<=1e-12f)return{{1,0},r,(a.position+b.position)*(0.5f),true};
  float dist=std::sqrt(d2);
  Vec2 n=d*(1/dist);
  Vec2 contact=a.position+n*a.radius;
  return{n,r-dist,contact,true};
 }
 if(a.shape==Shape::Box&&b.shape==Shape::Box){
  if(!std::isfinite(a.halfSize.x)||!std::isfinite(a.halfSize.y)||!std::isfinite(b.halfSize.x)||!std::isfinite(b.halfSize.y))return{};
  if(a.halfSize.x<=0||a.halfSize.y<=0||b.halfSize.x<=0||b.halfSize.y<=0)return{};
  Vec2 d=b.position-a.position;
  if(!std::isfinite(d.x)||!std::isfinite(d.y))return{};
  Vec2 axes[4]={rotate({1,0},a.angle),rotate({0,1},a.angle),
                rotate({1,0},b.angle),rotate({0,1},b.angle)};
  float smallest=std::numeric_limits<float>::infinity();
  Vec2 normal{};
  for(const Vec2&axis:axes){
   float ra=a.halfSize.x*std::abs(dot(rotate({1,0},a.angle),axis))+a.halfSize.y*std::abs(dot(rotate({0,1},a.angle),axis));
   float rb=b.halfSize.x*std::abs(dot(rotate({1,0},b.angle),axis))+b.halfSize.y*std::abs(dot(rotate({0,1},b.angle),axis));
   float overlap=ra+rb-std::abs(dot(d,axis));
   if(overlap<=0)return{};
   if(overlap<smallest){
    smallest=overlap;
    normal=dot(d,axis)<0?axis*-1.f:axis;
   }
  }
  Vec2 contact=(a.position+b.position)*(0.5f);
  return{normal,smallest,contact,true};
 }
 const bool swapped=a.shape==Shape::Box;
 const Body&circle=swapped?b:a;
 const Body&box=swapped?a:b;
 if(!std::isfinite(circle.radius)||circle.radius<=0||
    !std::isfinite(box.halfSize.x)||!std::isfinite(box.halfSize.y)||
    box.halfSize.x<=0||box.halfSize.y<=0)return{};
 const Vec2 worldDelta=circle.position-box.position;
 if(!std::isfinite(worldDelta.x)||!std::isfinite(worldDelta.y))return{};
 Vec2 localCircle=rotate(worldDelta,-box.angle);
 Vec2 normal;
 float depth;
 const bool inside=std::abs(localCircle.x)<=box.halfSize.x&&std::abs(localCircle.y)<=box.halfSize.y;
 if(inside){
  const float dx=box.halfSize.x-std::abs(localCircle.x),dy=box.halfSize.y-std::abs(localCircle.y);
  Vec2 outward;
  if(dx<dy)outward=rotate({localCircle.x<0?-1.f:1.f,0},box.angle);
  else outward=rotate({0,localCircle.y<0?-1.f:1.f},box.angle);
  normal=swapped?outward:outward*-1.f;
  depth=circle.radius+(dx<dy?dx:dy);
 }else{
  Vec2 localClosest{
   std::clamp(localCircle.x,-box.halfSize.x,box.halfSize.x),
   std::clamp(localCircle.y,-box.halfSize.y,box.halfSize.y)
  };
  Vec2 closest=box.position+rotate(localClosest,box.angle);
  Vec2 delta=closest-circle.position;
  float distanceSquared=dot(delta,delta);
  if(!std::isfinite(distanceSquared)||distanceSquared>circle.radius*circle.radius)return{};
  if(distanceSquared<=1e-12f){
   Vec2 outward=rotate({localCircle.x>=0?1.f:-1.f,0},box.angle);
   normal=swapped?outward:outward*-1.f;
   depth=circle.radius;
  }else{
   float distance=std::sqrt(distanceSquared);
   Vec2 circleToBox=delta*(1.0f/distance);
   normal=swapped?circleToBox*-1.f:circleToBox;
   depth=circle.radius-distance;
  }
 }
 Vec2 contact=circle.position-normal*circle.radius;
 return{normal,depth,contact,true};
}
void resolve(Body&a,Body&b,const Manifold&m){
 float inv=a.invMass+b.invMass;if(!m.hit||inv<=0)return;
 if(a.isSleeping){a.isSleeping=false;a.sleepTimer=0;}
 if(b.isSleeping){b.isSleeping=false;b.sleepTimer=0;}
 Vec2 rA=m.contact-a.position,rB=m.contact-b.position;
 Vec2 rv=angularVelocity(rB,b.angularVelocity)+b.velocity
        -(angularVelocity(rA,a.angularVelocity)+a.velocity);
 float vn=dot(rv,m.n);
 float normalImpulse=0;
 float ra=scalarCross(rA,m.n),rb=scalarCross(rB,m.n);
 float denominator=inv+ra*ra*a.invInertia+rb*rb*b.invInertia;
 if(vn<0&&denominator>0){
  float e=std::min(finiteOr(a.restitution,0.f),finiteOr(b.restitution,0.f));
  normalImpulse=-(1+e)*vn/denominator;
  Vec2 impulse=m.n*normalImpulse;
  a.velocity+=impulse*(-a.invMass);b.velocity+=impulse*b.invMass;
  a.angularVelocity+=a.invInertia*scalarCross(rA,impulse*-1.f);
  b.angularVelocity+=b.invInertia*scalarCross(rB,impulse);
 }
 rv=angularVelocity(rB,b.angularVelocity)+b.velocity
   -(angularVelocity(rA,a.angularVelocity)+a.velocity);
 Vec2 t=rv-m.n*dot(rv,m.n);
 if(dot(t,t)>1e-10f){
  t=norm(t);float rtA=scalarCross(rA,t),rtB=scalarCross(rB,t);
  float tangentDenominator=inv+rtA*rtA*a.invInertia+rtB*rtB*b.invInertia;
  float jt=tangentDenominator>0?-dot(rv,t)/tangentDenominator:0;
  float mu=std::sqrt(std::max(0.f,finiteOr(a.friction,0.f))*std::max(0.f,finiteOr(b.friction,0.f)));
  jt=std::clamp(jt,-normalImpulse*mu,normalImpulse*mu);
  Vec2 impulse=t*jt;
  a.velocity+=impulse*(-a.invMass);b.velocity+=impulse*b.invMass;
  a.angularVelocity+=a.invInertia*scalarCross(rA,impulse*-1.f);
  b.angularVelocity+=b.invInertia*scalarCross(rB,impulse);
 }
 constexpr float percent=.8f,slop=.005f;Vec2 corr=m.n*(std::max(m.depth-slop,0.f)*percent/inv);
 a.position+=corr*(-a.invMass);b.position+=corr*b.invMass;
}
}
World::World(WorldConfig c):
 config_{{finiteOr(c.gravity.x,0),finiteOr(c.gravity.y,0)},
         std::max(1,c.solverIterations),
         std::max(finiteOr(c.fixedTimestep,1.f/120.f),1e-4f)}{}
std::uint32_t World::createCircle(Vec2 p,float r,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Circle;b.position=finiteOr(p,{0,0});b.radius=std::max(finiteOr(r,.001f),.001f);b.mass=std::max(finiteOr(m,.001f),.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;b.momentOfInertia=s?0:.5f*b.mass*b.radius*b.radius;b.invInertia=s?0:(b.momentOfInertia>0?1/b.momentOfInertia:0);bodies_.push_back(b);return b.id;}
std::uint32_t World::createBox(Vec2 p,Vec2 h,float m,bool s){Body b;b.id=nextId_++;b.shape=Shape::Box;b.position=finiteOr(p,{0,0});b.halfSize={std::max(finiteOr(h.x,.001f),.001f),std::max(finiteOr(h.y,.001f),.001f)};b.mass=std::max(finiteOr(m,.001f),.001f);b.isStatic=s;b.invMass=s?0:1/b.mass;b.momentOfInertia=s?0:(b.mass/3.f)*(b.halfSize.x*b.halfSize.x+b.halfSize.y*b.halfSize.y);b.invInertia=s?0:(b.momentOfInertia>0?1/b.momentOfInertia:0);bodies_.push_back(b);return b.id;}
bool World::destroyBody(std::uint32_t id){auto i=std::find_if(bodies_.begin(),bodies_.end(),[&](const Body&b){return b.id==id;});if(i==bodies_.end())return false;bodies_.erase(i);return true;}
Body*World::getBody(std::uint32_t id){for(auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
const Body*World::getBody(std::uint32_t id)const{for(const auto&b:bodies_)if(b.id==id)return &b;return nullptr;}
void World::setGravity(Vec2 gravity){
 config_.gravity=finiteOr(gravity,{0,0});
}
void World::applyForce(std::uint32_t id,Vec2 f){
 if(!std::isfinite(f.x)||!std::isfinite(f.y))return;
 if(auto*b=getBody(id);b&&!b->isStatic){b->isSleeping=false;b->sleepTimer=0;b->force+=f;}
}
void World::applyImpulse(std::uint32_t id,Vec2 i){
 if(!std::isfinite(i.x)||!std::isfinite(i.y))return;
 if(auto*b=getBody(id);b&&!b->isStatic){b->isSleeping=false;b->sleepTimer=0;b->velocity+=i*b->invMass;}
}
void World::applyTorque(std::uint32_t id,float torque){
 if(!std::isfinite(torque))return;
 if(auto*b=getBody(id);b&&!b->isStatic){b->isSleeping=false;b->sleepTimer=0;b->torque+=torque;}
}
void World::setAngle(std::uint32_t id,float angle){
 if(!std::isfinite(angle))return;
 if(auto*b=getBody(id);b){b->isSleeping=false;b->sleepTimer=0;b->angle=angle;}
}
void World::setMaterial(std::uint32_t id,float restitution,float friction){
 if(auto*b=getBody(id);b){
  b->restitution=std::clamp(finiteOr(restitution,0.f),0.f,1.f);
  b->friction=std::max(finiteOr(friction,0.f),0.f);
 }
}
void World::setMass(std::uint32_t id,float mass,bool isStatic){
 if(auto*b=getBody(id);b){
  b->mass=std::max(finiteOr(mass,.001f),.001f);
  b->isStatic=isStatic;
  b->invMass=isStatic?0:1/b->mass;
  b->isSleeping=false;b->sleepTimer=0;
  b->momentOfInertia=b->shape==Shape::Circle?
   (isStatic?0:.5f*b->mass*b->radius*b->radius):
   (isStatic?0:(b->mass/3.f)*(b->halfSize.x*b->halfSize.x+b->halfSize.y*b->halfSize.y));
  b->invInertia=isStatic||b->momentOfInertia<=0?0:1/b->momentOfInertia;
 }
}
void World::setCollisionFilter(std::uint32_t id,std::uint32_t collisionGroup,std::uint32_t collisionMask){
 if(auto*b=getBody(id);b){b->collisionGroup=collisionGroup;b->collisionMask=collisionMask;b->isSleeping=false;b->sleepTimer=0;}
}
void World::setSolverIterations(int iterations){
 config_.solverIterations=std::max(1,iterations);
}
void World::setFixedTimestep(float dt){
 if(std::isfinite(dt)&&dt>=1e-4f)config_.fixedTimestep=dt;
}
bool World::saveScene(const char*path)const{
 if(!path||!*path)return false;
 std::ofstream file(path,std::ios::out|std::ios::trunc);
 if(!file)return false;
 file<<"{\n"
     <<"  \"format\":1,\n"
     <<"  \"gravity\":{\"x\":"<<config_.gravity.x<<",\"y\":"<<config_.gravity.y<<"},\n"
     <<"  \"solverIterations\":"<<config_.solverIterations<<",\n"
     <<"  \"fixedTimestep\":"<<config_.fixedTimestep<<",\n"
     <<"  \"bodies\":[\n";
 for(std::size_t i=0;i<bodies_.size();++i){
  const Body&b=bodies_[i];
  file<<"    {\"shape\":"<<(b.shape==Shape::Circle?0:1)
      <<",\"position\":{\"x\":"<<b.position.x<<",\"y\":"<<b.position.y<<"}"
      <<",\"velocity\":{\"x\":"<<b.velocity.x<<",\"y\":"<<b.velocity.y<<"}"
      <<",\"radius\":"<<b.radius
      <<",\"halfSize\":{\"x\":"<<b.halfSize.x<<",\"y\":"<<b.halfSize.y<<"}"
      <<",\"mass\":"<<b.mass<<",\"restitution\":"<<b.restitution
      <<",\"friction\":"<<b.friction<<",\"angle\":"<<b.angle
      <<",\"angularVelocity\":"<<b.angularVelocity
      <<",\"isStatic\":"<<(b.isStatic?"true":"false")
      <<",\"isSleeping\":"<<(b.isSleeping?"true":"false")
      <<",\"collisionGroup\":"<<b.collisionGroup
      <<",\"collisionMask\":"<<b.collisionMask<<"}"
      <<(i+1==bodies_.size()?"\n":",\n");
 }
 file<<"  ]\n}\n";
 return static_cast<bool>(file);
}
bool World::loadScene(const char*path){
 if(!path||!*path)return false;
 std::ifstream file(path);
 if(!file)return false;
 std::string text((std::istreambuf_iterator<char>(file)),std::istreambuf_iterator<char>());
 if(text.empty()||jsonNumber(text,"format",-1)!=1)return false;
 std::string gravityObject=jsonObject(text,"gravity");
 if(!gravityObject.empty())config_.gravity={
  finiteOr(jsonNumber(gravityObject,"x",config_.gravity.x),0),
  finiteOr(jsonNumber(gravityObject,"y",config_.gravity.y),0)};
 config_.solverIterations=std::max(1,static_cast<int>(jsonNumber(text,"solverIterations",static_cast<float>(config_.solverIterations))));
 setFixedTimestep(jsonNumber(text,"fixedTimestep",config_.fixedTimestep));
 std::string array=jsonArray(text,"bodies");
 if(array.empty())return false;
 clear();
 for(const std::string&object:jsonObjects(array)){
  std::string position=jsonObject(object,"position");
  std::string velocity=jsonObject(object,"velocity");
  std::string half=jsonObject(object,"halfSize");
  Vec2 p={jsonNumber(position,"x"),jsonNumber(position,"y")};
  bool isStatic=jsonBool(object,"isStatic");
  std::uint32_t id;
  if(jsonNumber(object,"shape",0)==0){
   id=createCircle(p,jsonNumber(object,"radius",.5f),jsonNumber(object,"mass",1),isStatic);
  }else{
   id=createBox(p,{jsonNumber(half,"x",.5f),jsonNumber(half,"y",.5f)},jsonNumber(object,"mass",1),isStatic);
  }
  Body*b=getBody(id);
  if(!b)continue;
  b->velocity={finiteOr(jsonNumber(velocity,"x",0),0),finiteOr(jsonNumber(velocity,"y",0),0)};
  b->restitution=std::clamp(jsonNumber(object,"restitution",.15f),0.f,1.f);
  b->friction=std::max(jsonNumber(object,"friction",.5f),0.f);
  b->angle=jsonNumber(object,"angle",0);
  b->angularVelocity=jsonNumber(object,"angularVelocity",0);
  b->collisionGroup=static_cast<std::uint32_t>(std::max(0.f,jsonNumber(object,"collisionGroup",1)));
  b->collisionMask=static_cast<std::uint32_t>(std::max(0.f,jsonNumber(object,"collisionMask",static_cast<float>(UINT32_MAX))));
  b->isSleeping=jsonBool(object,"isSleeping");
 }
 accumulator_=0;
 return true;
}
void World::wake(std::uint32_t id){
 if(auto*b=getBody(id);b){b->isSleeping=false;b->sleepTimer=0;}
}
void World::sleep(std::uint32_t id){
 if(auto*b=getBody(id);b&&!b->isStatic){b->isSleeping=true;b->sleepTimer=0;b->velocity={};b->angularVelocity=0;}
}
void World::advance(float frameTime){
 if(!std::isfinite(frameTime)||frameTime<=0)return;
 accumulator_=std::min(accumulator_+std::min(frameTime,.25f),config_.fixedTimestep*8.f);
 int safety=0;
 while(accumulator_+1e-7f>=config_.fixedTimestep&&safety++<8){
  step(config_.fixedTimestep);
  accumulator_-=config_.fixedTimestep;
 }
}
void World::step(float dt){
 if(dt<=0||!std::isfinite(dt))return;
 contacts_.clear();
 for(auto&b:bodies_){
  b.previousPosition=b.position;
  b.position=finiteOr(b.position,{0,0});
  b.velocity=finiteOr(b.velocity,{0,0});
  b.force=finiteOr(b.force,{0,0});
  b.angle=std::isfinite(b.angle)?b.angle:0;
  b.angularVelocity=std::isfinite(b.angularVelocity)?b.angularVelocity:0;
  b.torque=std::isfinite(b.torque)?b.torque:0;
  b.restitution=std::clamp(finiteOr(b.restitution,0.f),0.f,1.f);
  b.friction=std::max(finiteOr(b.friction,0.f),0.f);
  b.radius=std::max(finiteOr(b.radius,.001f),.001f);
  b.halfSize={std::max(finiteOr(b.halfSize.x,.001f),.001f),std::max(finiteOr(b.halfSize.y,.001f),.001f)};
  b.mass=std::max(finiteOr(b.mass,.001f),.001f);
  b.invMass=b.isStatic?0:1/b.mass;
  b.momentOfInertia=b.shape==Shape::Circle?
   (b.isStatic?0:.5f*b.mass*b.radius*b.radius):
   (b.isStatic?0:(b.mass/3.f)*(b.halfSize.x*b.halfSize.x+b.halfSize.y*b.halfSize.y));
  b.invInertia=b.isStatic||b.momentOfInertia<=0?0:1/b.momentOfInertia;
  if(b.isSleeping)continue;
  if(!b.isStatic){
   b.velocity+=(config_.gravity+b.force*b.invMass)*dt;
   b.position+=b.velocity*dt;
   b.angularAcceleration=b.torque*b.invInertia;
   b.angularVelocity+=b.angularAcceleration*dt;
   b.angle=std::remainder(b.angle+b.angularVelocity*dt,2.f*3.14159265358979323846f);
   b.force={};
   b.torque={};
   if(!std::isfinite(b.position.x)||!std::isfinite(b.position.y)||!std::isfinite(b.velocity.x)||!std::isfinite(b.velocity.y)||!std::isfinite(b.angle)||!std::isfinite(b.angularVelocity)){
    b.position={0,0};b.velocity={};b.angle=0;b.angularVelocity=0;
   }
  }
 }
 SpatialHashBroadPhase broadPhase;
 broadPhase.rebuild(bodies_);
 broadPhaseCandidateCount_=broadPhase.candidates().size();
 broadPhaseCellCount_=broadPhase.cellCount();
 for(int k=0;k<std::max(1,config_.solverIterations);++k)
  for(const auto&pair:broadPhase.candidates()){
    auto&a=bodies_[pair.first];auto&b=bodies_[pair.second];
    if(a.isStatic&&b.isStatic)continue;
    if(!(a.collisionMask&b.collisionGroup&&b.collisionMask&a.collisionGroup))continue;
    auto m=collision(a,b);
    if(m.hit){
     resolve(a,b,m);
     contacts_.push_back({a.id,b.id,m.n,m.contact,m.depth});
    }
   }
 for(auto&b:bodies_){
  if(b.isStatic||b.isSleeping)continue;
  float motion=dot(b.velocity,b.velocity)+b.angularVelocity*b.angularVelocity;
  if(motion<1e-3f)b.sleepTimer+=dt;
  else b.sleepTimer=0;
  if(b.sleepTimer>=.75f){b.isSleeping=true;b.sleepTimer=0;b.velocity={};b.angularVelocity=0;}
 }
}
void World::clear(){bodies_.clear();nextId_=1;accumulator_=0;broadPhaseCandidateCount_=0;broadPhaseCellCount_=0;contacts_.clear();}
}
