#include "Footprint.hh"
#include <cassert>
#include <cmath>

int main()
{
  const double halfWidth = std::tan(1.74 / 2);
  const double halfHeight = halfWidth * 0.75;
  auto footprint = [&](double pitch) {
    return groundFootprint({2, 3, 5, 0, pitch, 0}, halfWidth, halfHeight);
  };
  auto level = footprint(M_PI_2);
  assert(level);
  assert(std::abs((*level)[0].Distance((*level)[1]) - 11.85325) < 0.0001);
  assert(std::abs((*level)[1].Distance((*level)[2]) - 8.88994) < 0.0001);
  auto tilted = footprint(M_PI / 3);
  assert(tilted);
  for (const auto &corner : *tilted)
    assert(std::abs(corner.Z()) < 1e-10);
  assert(!footprint(M_PI / 6));  // The upper corners see sky.
  assert(!groundFootprint({2, 3, 0, 0, M_PI_2, 0}, halfWidth, halfHeight));
}
