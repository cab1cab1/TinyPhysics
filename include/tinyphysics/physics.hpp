#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
#if defined(TINYPHYSICS_STATIC)
  #define TP_API
#elif defined(_WIN32) && defined(TINYPHYSICS_BUILDING)
  #define TP_API __declspec(dllexport)
#elif defined(_WIN32)
  #define TP_API __declspec(dllimport)
#else
  #define TP_API __attribute__((visibility("default")))
#endif
namespace tp {
#define TP_VERSION_MAJOR 1
#define TP_VERSION_MINOR 0
#define TP_VERSION_PATCH 0
struct Vec2 {
 float x{0},y{0};
 constexpr Vec2()=default;
 constexpr Vec2(float a,float b):x(a),y(b){}
 constexpr Vec2 operator+(Vec2 b)const{return{x+b.x,y+b.y};}
 constexpr Vec2 operator-(Vec2 b)const{return{x-b.x,y-b.y};}
 constexpr Vec2 operator*(float s)const{return{x*s,y*s};}
 Vec2& operator+=(Vec2 b){x+=b.x;y+=b.y;return *this;}
};
enum class Shape:std::uint32_t{Circle=0,Box=1};
struct Body {
 std::uint32_t id{}; Shape shape{Shape::Circle};
 Vec2 position{},velocity{},force{},halfSize{0.5f,0.5f};
 float radius{0.5f},mass{1},invMass{1},restitution{0.15f},friction{0.5f};
 float angle{},angularVelocity{},angularAcceleration{},torque{},momentOfInertia{1},invInertia{};
 bool isStatic{false};
 bool isSleeping{false};float sleepTimer{};
 std::uint32_t collisionGroup{1},collisionMask{UINT32_MAX};
 Vec2 previousPosition{};
};
struct WorldConfig{Vec2 gravity{0,-9.81f};int solverIterations{6};float fixedTimestep{1.f/120.f};};
struct Contact{std::uint32_t bodyA{},bodyB{};Vec2 normal{},point{};float depth{};};
class TP_API World {
public:
 explicit World(WorldConfig config={});
 std::uint32_t createCircle(Vec2 position,float radius,float mass=1,bool isStatic=false);
 std::uint32_t createBox(Vec2 position,Vec2 halfSize,float mass=1,bool isStatic=false);
 bool destroyBody(std::uint32_t id);
 Body* getBody(std::uint32_t id); const Body* getBody(std::uint32_t id)const;
 void applyForce(std::uint32_t id,Vec2 force); void applyImpulse(std::uint32_t id,Vec2 impulse);
 void applyTorque(std::uint32_t id,float torque); void setAngle(std::uint32_t id,float angle);
 void setMaterial(std::uint32_t id,float restitution,float friction);
 void setMass(std::uint32_t id,float mass,bool isStatic=false);
 void setCollisionFilter(std::uint32_t id,std::uint32_t collisionGroup,std::uint32_t collisionMask);
 void setSolverIterations(int iterations);
 int solverIterations()const{return config_.solverIterations;}
 void setGravity(Vec2 gravity); Vec2 gravity()const{return config_.gravity;}
 void step(float dt); void clear();
 bool saveScene(const char*path)const;
 bool loadScene(const char*path);
 void advance(float frameTime);
 void setFixedTimestep(float dt);
 float fixedTimestep()const{return config_.fixedTimestep;}
 void wake(std::uint32_t id); void sleep(std::uint32_t id);
 std::size_t bodyCount()const{return bodies_.size();}
 const std::vector<Body>& bodies()const{return bodies_;}
 const std::vector<Contact>& contacts()const{return contacts_;}
 std::size_t broadPhaseCandidateCount()const{return broadPhaseCandidateCount_;}
 std::size_t broadPhaseCellCount()const{return broadPhaseCellCount_;}
private:
 WorldConfig config_;std::vector<Body>bodies_;std::vector<Contact>contacts_;std::uint32_t nextId_{1};
 float accumulator_{};
 std::size_t broadPhaseCandidateCount_{},broadPhaseCellCount_{};
};
}
