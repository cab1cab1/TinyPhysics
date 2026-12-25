#include "tinyphysics/physics.hpp"
#include <cstdint>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

int main(){
 constexpr int side=50;
 constexpr int steps=120;
 constexpr float dt=1.f/120.f;
 tp::World world({{0,-9.81f},6});
 world.createBox({0,-24},{24,.5f},1,true);
 for(int y=0;y<side;++y)
  for(int x=0;x<side;++x)
   world.createCircle({static_cast<float>((x-side/2)*.8f),
                       static_cast<float>(y*.8f+1)},.35f);
 auto start=std::chrono::steady_clock::now();
 for(int i=0;i<steps;++i)world.step(dt);
 auto end=std::chrono::steady_clock::now();
 const double seconds=std::chrono::duration<double>(end-start).count();
 std::uint64_t pairChecks=0;
 auto bruteStart=std::chrono::steady_clock::now();
 for(int step=0;step<steps;++step)
  for(int i=0;i<world.bodyCount();++i)
   for(int j=i+1;j<world.bodyCount();++j)
    ++pairChecks;
 auto bruteEnd=std::chrono::steady_clock::now();
 const double bruteSeconds=std::chrono::duration<double>(bruteEnd-bruteStart).count();
 std::printf("TinyPhysics broad-phase benchmark\n");
 std::printf("bodies=%zu steps=%d dt=%.6f time=%.6f s steps_per_second=%.1f\n",
             world.bodyCount(),steps,dt,seconds,steps/seconds);
 std::printf("exhaustive_pair_scan_time=%.6f s pair_checks=%llu\n",
             bruteSeconds,static_cast<unsigned long long>(pairChecks));
 return EXIT_SUCCESS;
}
