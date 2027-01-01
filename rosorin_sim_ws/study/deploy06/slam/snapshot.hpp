// The mapper may change corrected poses on every closure. Capture the full
// projection and the original unfiltered ranges together while owning its lock.
// The grid worker must never dereference an original Karto object after capture.
#pragma once

#include <chrono>
#include <cstring>
#include <memory>
#include <vector>
#include "karto_sdk/Karto.h"

namespace projection
{
using Clock = std::chrono::steady_clock;

inline long microseconds(Clock::time_point start, Clock::time_point end)
{
  return std::chrono::duration_cast<std::chrono::microseconds>(end-start).count();
}

struct Scan
{
  karto::Vector2<double> origin;
  karto::PointVectorDouble points;
  karto::RangeReadingsVector ranges;
  double minimum, maximum, threshold;
};

class Snapshot : public karto::OccupancyGrid
{
public:
  static std::unique_ptr<Snapshot> capture(
    const karto::LocalizedRangeScanVector & scans, double resolution)
  {
    if (scans.empty()) {
      return nullptr;
    }
    kt_int32s width, height;
    karto::Vector2<double> offset;
    ComputeDimensions(scans, resolution, width, height, offset);
    auto copy = std::make_unique<Snapshot>(width, height, offset, resolution);
    copy->beams.reserve(scans.size());
    for (auto scan : scans) {
      if (scan) {
        const auto laser = scan->GetLaserRangeFinder();
        copy->beams.push_back({scan->GetSensorPose().GetPosition(),
          scan->GetPointReadings(false), scan->GetRangeReadingsVector(),
          laser->GetMinimumRange(), laser->GetMaximumRange(), laser->GetRangeThreshold()});
      }
    }
    return copy;
  }

  using karto::OccupancyGrid::OccupancyGrid;

  void rasterize()
  {
    for (auto grid : {m_pCellPassCnt, m_pCellHitsCnt}) {
      grid->Resize(GetWidth(), GetHeight());
      grid->GetCoordinateConverter()->SetOffset(GetCoordinateConverter()->GetOffset());
    }
    for (const auto & scan : beams) {
      // Equivalent to Karto AddScan, with no sensor registry or live scan
      // lookup. Preserve both finite threshold clipping and NaN filtering.
      for (size_t i=0; i<scan.points.size(); ++i) {
        const double range = scan.ranges[i];
        if (range<=scan.minimum || range>=scan.maximum || std::isnan(range)) {
          continue;
        }
        auto point = scan.points[i];
        if (range>=scan.threshold) {
          const double ratio = scan.threshold / range;
          point.SetX(scan.origin.GetX()+ratio*(point.GetX()-scan.origin.GetX()));
          point.SetY(scan.origin.GetY()+ratio*(point.GetY()-scan.origin.GetY()));
        }
        RayTrace(scan.origin, point, range < scan.threshold - karto::KT_TOLERANCE);
      }
    }
    Update();
  }

  // The base class keeps the per-cell counters protected. Build a second
  // instance through its unmodified CreateFromScans for the qualification.
  static std::unique_ptr<Snapshot> reference(
    const karto::LocalizedRangeScanVector & scans, double resolution)
  {
    kt_int32s width, height;
    karto::Vector2<double> offset;
    ComputeDimensions(scans, resolution, width, height, offset);
    auto grid = std::make_unique<Snapshot>(width, height, offset, resolution);
    grid->CreateFromScans(scans);
    return grid;
  }

  bool same(Snapshot & reference)
  {
    return GetWidth()==reference.GetWidth() && GetHeight()==reference.GetHeight() &&
      GetResolution()==reference.GetResolution() &&
      GetCoordinateConverter()->GetOffset()==reference.GetCoordinateConverter()->GetOffset() &&
      std::memcmp(GetDataPointer(), reference.GetDataPointer(), GetDataSize())==0 &&
      std::memcmp(m_pCellHitsCnt->GetDataPointer(), reference.GetCellHitsCounts()->GetDataPointer(),
        GetDataSize()*sizeof(kt_int32u))==0 &&
      std::memcmp(m_pCellPassCnt->GetDataPointer(), reference.GetCellPassCounts()->GetDataPointer(),
        GetDataSize()*sizeof(kt_int32u))==0;
  }

  size_t count() const {return beams.size();}

private:
  std::vector<Scan> beams;
};
}  // namespace projection
