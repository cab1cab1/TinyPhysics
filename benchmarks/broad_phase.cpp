#include "tinyphysics/physics.hpp"
#include <cstdint>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

int main(){
 const int counts[]={100,1000,5000,10000};
 constexpr int steps=120;
 constexpr float dt=1.f/120.f;
 std::printf("TinyPhysics broad-phase benchmark\n");
 for(int count:counts){
  int side=static_cast<int>(std::ceil(std::sqrt(static_cast<float>(count))));
  tp::World world({{0,-9.81f},6});
  world.createBox({0,-static_cast<float>(side*.8f*.5f)},{static_cast<float>(side*.8f*.5f),.5f},1,true);
  for(int i=0;i<count-1;++i){
   int x=i%side,y=i/side;
   world.createCircle({static_cast<float>((x-side/2)*.8f),
                       static_cast<float>(y*.8f+1)},.35f);
  }
  auto start=std::chrono::steady_clock::now();
  for(int i=0;i<steps;++i)world.step(dt);
  auto end=std::chrono::steady_clock::now();
  const double seconds=std::chrono::duration<double>(end-start).count();
  std::uint64_t pairChecks=0;
  auto bruteStart=std::chrono::steady_clock::now();
  std::size_t bodyCount=world.bodyCount();
  for(std::size_t i=0;i<bodyCount;++i)
   for(std::size_t j=i+1;j<bodyCount;++j)
    ++pairChecks;
  auto bruteEnd=std::chrono::steady_clock::now();
  const double bruteSeconds=std::chrono::duration<double>(bruteEnd-bruteStart).count();
  std::printf("bodies=%zu steps=%d dt=%.6f time=%.6f s steps_per_second=%.1f broad_candidates=%zu broad_cells=%zu exhaustive_pairs=%llu exhaustive_scan_time=%.6f s\n",
              world.bodyCount(),steps,dt,seconds,steps/seconds,
              world.broadPhaseCandidateCount(),world.broadPhaseCellCount(),
              static_cast<unsigned long long>(pairChecks),bruteSeconds);
 }
 return EXIT_SUCCESS;
}
