#include "terrain.hpp"

#include <Eigen/SVD>
#include <algorithm>
#include <cmath>

int Terrain::find(int x, int y, float z, float tolerance) const
{
  if (x < 0 || y < 0 || x >= columns.size.x() || y >= columns.size.y()) {
    return -1;
  }
  int best = -1;
  for (int i = first[column(x, y)]; i < first[column(x, y) + 1]; ++i) {
    if (std::abs(surfaces[i].z - z) <= tolerance) {
      tolerance = std::abs(surfaces[i].z - z);
      best = i;
    }
  }
  return best;
}

Vec Terrain::position(int surface) const
{
  const Surface & s = surfaces[surface];
  Vec p = columns.centre({s.x, s.y, 0});
  p.z() = s.z;
  return p;
}

namespace
{

// Voxels, one of them has to be free. Less than the thickness of a floor, or its lower side counts as
// ground as soon as the space above is seen.
constexpr int kSeenAbove = 2;

// Put surfaces, given per column, into one list
void store(Terrain & terrain, const std::vector<std::vector<float>> & heights)
{
  terrain.first.assign(1, 0);
  terrain.surfaces.clear();
  for (int x = 0; x < terrain.columns.size.x(); ++x) {
    for (int y = 0; y < terrain.columns.size.y(); ++y) {
      for (float z : heights[terrain.column(x, y)]) {
        terrain.surfaces.push_back({x, y, z, 0.0f, Ground::Obstacle});
      }
      terrain.first.push_back(terrain.surfaces.size());
    }
  }
}

// Occupied voxels with nothing on top of them
void find_surfaces(Terrain & terrain, const Grid & grid, const TerrainParameters & p)
{
  const int headroom = std::ceil(p.headroom / grid.resolution);
  std::vector<std::vector<float>> heights(grid.size.x() * grid.size.y());
#pragma omp parallel for
  for (int x = 0; x < grid.size.x(); ++x) {
    for (int y = 0; y < grid.size.y(); ++y) {
      int above = headroom;  // voxels since the last occupied one
      for (int z = grid.size.z() - 1; z >= 0; --z, ++above) {
        if (grid.at({x, y, z}) == Voxel::Occupied) {
          // Nothing is known above a ceiling that was only seen from below
          bool free = false;
          for (int k = 1; k <= kSeenAbove; ++k) {
            free |= grid.at({x, y, z + k}) == Voxel::Free;
          }
          if (above >= headroom && free) {
            heights[terrain.column(x, y)].push_back(grid.height[grid.index({x, y, z})]);
          }
          above = -1;
        }
      }
    }
  }
  store(terrain, heights);
}

// The ground between two rings of a lidar is not hit, but the space above it is free. Close such
// gaps when there is ground of the same height on both sides.
void close_gaps(Terrain & terrain, const Grid & grid, const TerrainParameters & p)
{
  constexpr int kReach = 4;
  const int headroom = std::ceil(p.headroom / grid.resolution);
  std::vector<std::vector<float>> heights(grid.size.x() * grid.size.y());
#pragma omp parallel for
  for (int x = 0; x < grid.size.x(); ++x) {
    for (int y = 0; y < grid.size.y(); ++y) {
      auto & own = heights[terrain.column(x, y)];
      for (int i = terrain.first[terrain.column(x, y)];
        i < terrain.first[terrain.column(x, y) + 1]; ++i)
      {
        own.push_back(terrain.surfaces[i].z);
      }
      for (const auto & [dx, dy] : {std::pair{1, 0}, {0, 1}, {1, 1}, {1, -1}}) {
        for (int a = 1; a <= kReach; ++a) {
          if (x - a * dx < 0 || y - a * dy < 0 || x - a * dx >= grid.size.x() ||
            y - a * dy >= grid.size.y())
          {
            break;
          }
          const int c = terrain.column(x - a * dx, y - a * dy);
          for (int i = terrain.first[c]; i < terrain.first[c + 1]; ++i) {
            const float z = terrain.surfaces[i].z;
            if (std::any_of(own.begin(), own.end(), [&](float h) {return std::abs(h - z) < 0.3f;})) {
              continue;
            }
            for (int b = 1; b <= kReach; ++b) {
              const int other = terrain.find(x + b * dx, y + b * dy, z, 0.06f);
              if (other < 0) {
                continue;
              }
              const float middle = 0.5f * (z + terrain.surfaces[other].z);
              const int level = std::floor((middle - grid.origin.z()) / grid.resolution);
              bool free = false, occupied = false;
              for (int k = 1; k <= headroom; ++k) {
                const Voxel v = grid.at({x, y, level + k});
                free |= v == Voxel::Free;
                occupied |= v == Voxel::Occupied;
              }
              if (free && !occupied) {
                own.push_back(middle);
              }
              break;
            }
          }
        }
      }
    }
  }
  store(terrain, heights);
}

// The singular value decomposition of the points of a patch gives its plane: the normal is the
// direction in which they vary least. Steps of stairs average out to an inclined plane.
void fit_planes(Terrain & terrain, const TerrainParameters & p)
{
  const float resolution = terrain.columns.resolution;
  const int reach = std::floor(p.radius / resolution);
  const int enough = 0.4f * 3.14f * reach * reach;
#pragma omp parallel for schedule(dynamic, 256)
  for (size_t i = 0; i < terrain.surfaces.size(); ++i) {
    Surface & s = terrain.surfaces[i];
    Eigen::Matrix3Xf points(3, (2 * reach + 1) * (2 * reach + 1));
    int n = 0;
    for (int dx = -reach; dx <= reach; ++dx) {
      for (int dy = -reach; dy <= reach; ++dy) {
        if (dx * dx + dy * dy <= reach * reach) {
          // Anything further up or down is steeper than 45 degrees, for example a table
          const float distance = resolution * std::hypot(dx, dy);
          const int other = terrain.find(s.x + dx, s.y + dy, s.z, 0.1f + 0.6f * distance);
          if (other >= 0) {
            points.col(n++) = Vec(dx * resolution, dy * resolution, terrain.surfaces[other].z - s.z);
          }
        }
      }
    }
    if (n < enough) {
      continue;
    }
    const Vec mean = points.leftCols(n).rowwise().mean();
    const Eigen::Matrix3Xf centred = points.leftCols(n).colwise() - mean;
    const Eigen::Matrix3f covariance = centred * centred.transpose();
    const Eigen::JacobiSVD<Eigen::Matrix3f> svd(covariance, Eigen::ComputeFullU);
    s.slope = std::acos(std::min(1.0f, std::abs(svd.matrixU()(2, 2))));
    s.kind = s.slope < p.stairs_slope ? Ground::Flat :
      s.slope < p.max_slope ? Ground::Stairs : Ground::Obstacle;
  }
}

// Inclined regions that do not lead up are only bumps or noise
void remove_small_stairs(Terrain & terrain, const TerrainParameters & p)
{
  std::vector<char> done(terrain.surfaces.size());
  for (size_t seed = 0; seed < terrain.surfaces.size(); ++seed) {
    if (done[seed] || terrain.surfaces[seed].kind != Ground::Stairs) {
      continue;
    }
    std::vector<int> region{static_cast<int>(seed)};
    done[seed] = true;
    float low = terrain.surfaces[seed].z, high = low;
    for (size_t i = 0; i < region.size(); ++i) {
      const Surface s = terrain.surfaces[region[i]];
      low = std::min(low, s.z);
      high = std::max(high, s.z);
      for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
          const int next = terrain.find(s.x + dx, s.y + dy, s.z, p.max_step);
          if (next >= 0 && !done[next] && terrain.surfaces[next].kind == Ground::Stairs) {
            done[next] = true;
            region.push_back(next);
          }
        }
      }
    }
    if (high - low < p.min_stairs_rise) {
      for (int i : region) {
        terrain.surfaces[i].kind = Ground::Flat;
      }
    }
  }
}

}  // namespace

Terrain analyse_terrain(const Grid & grid, const TerrainParameters & parameters)
{
  Terrain terrain;
  terrain.columns.origin = grid.origin;
  terrain.columns.resolution = grid.resolution;
  terrain.columns.size = grid.size;
  find_surfaces(terrain, grid, parameters);
  close_gaps(terrain, grid, parameters);
  fit_planes(terrain, parameters);
  remove_small_stairs(terrain, parameters);
  return terrain;
}
