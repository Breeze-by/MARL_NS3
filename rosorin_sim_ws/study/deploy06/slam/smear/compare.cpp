// Feed the same rays to native and row-wise kernels, including the padded boundary.
#include "karto_sdk/Mapper.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

using namespace karto;

void compare(double resolution, double deviation)
{
  using GridPtr = std::unique_ptr<CorrelationGrid>;
  constexpr int width=127, height=139;
  auto create=[=]() {return GridPtr(CorrelationGrid::CreateGrid(width,height,resolution,deviation));};
  auto a=create(), b=create();
  std::mt19937 rng(1391281982);
  std::vector<Vector2<kt_int32s>> points{{0,0},{0,height-1},{width-1,0},{width-1,height-1},{0,0}};
  for (int i=0;i<4096;++i) points.emplace_back(rng()%width,rng()%height);
  a->Clear();
  b->Clear();
  for (const auto & p:points) {
    const int index=a->GridIndex(p);
    a->GetDataPointer()[index]=b->GetDataPointer()[index]=GridStates_Occupied;
    a->SmearPointReference(p);
    b->SmearPoint(p);
    if (std::memcmp(a->GetDataPointer(),b->GetDataPointer(),a->GetDataSize())) {
      throw std::runtime_error("row-wise Karto grid mismatch");
    }
  }
  using Clock=std::chrono::steady_clock;
  auto timing=[&](auto & grid,auto apply) {
    auto start=Clock::now();
    for (int k=0;k<12;++k) {
      grid->Clear();
      for (const auto & p:points) {
        auto & value=grid->GetDataPointer()[grid->GridIndex(p)];
        if (value==GridStates_Occupied) continue;
        value=GridStates_Occupied;
        apply(*grid,p);
      }
    }
    return std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-start).count();
  };
  auto native=timing(a,[](auto & grid,const auto & point){grid.SmearPointReference(point);});
  auto fast=timing(b,[](auto & grid,const auto & point){grid.SmearPoint(point);});
  std::printf("resolution=%.3f deviation=%.3f grids_equal=%zu native_us=%ld row_us=%ld\n",
    resolution,deviation,points.size(),long(native),long(fast));
}
int main() {
  compare(.01,.1);
  compare(.05,.03);
}
