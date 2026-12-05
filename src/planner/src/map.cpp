#include "map.hpp"

#include <algorithm>
#include <cmath>

bool Grid::visible(const Vec & from, const Vec & to) const
{
  const Vec d = to - from;
  const float length = d.norm();
  const int steps = std::ceil(length / (0.5f * resolution));
  for (int i = 1; i < steps; ++i) {
    const float t = static_cast<float>(i) / steps;
    const Voxel v = at(cell(from + t * d));
    const float left = (1.0f - t) * length;
    const bool ends = t * length < 3 * resolution || left < 3 * resolution;
    if ((v == Voxel::Occupied && left > resolution) || (v == Voxel::Unknown && !ends)) {
      return false;
    }
  }
  return true;
}

SharedMap::SharedMap(double resolution, const Vec & low, const Vec & high, double max_range)
: tree_(resolution), max_range_(max_range)
{
  // Rays that only touch a surface must not remove it
  tree_.setProbHit(0.85);
  tree_.setProbMiss(0.45);

  // Align the bounds with the voxels of the tree
  bounds_.resolution = resolution;
  const Vec first = (low / resolution).array().round();
  const Vec last = (high / resolution).array().round();
  bounds_.origin = first * resolution;
  bounds_.size = (last - first).cast<int>();
  const Vec half = Vec::Constant(0.5f * resolution);
  const Vec a = bounds_.origin + half, b = last * resolution - half;
  tree_.setBBXMin(octomap::point3d(a.x(), a.y(), a.z()));
  tree_.setBBXMax(octomap::point3d(b.x(), b.y(), b.z()));
  tree_.useBBXLimit(true);
  const size_t n = static_cast<size_t>(bounds_.size.x()) * bounds_.size.y() * bounds_.size.z();
  height_sum_.assign(n, 0.0f);
  count_.assign(n, 0);
}

void SharedMap::insert(const std::vector<Vec> & points, const Vec & origin)
{
  octomap::Pointcloud cloud;
  cloud.reserve(points.size());
  for (const Vec & p : points) {
    cloud.push_back(p.x(), p.y(), p.z());
    const Cell c = bounds_.cell(p);
    if (bounds_.inside(c) && (p - origin).norm() < max_range_) {
      // Heights relative to the voxel, so that the sums stay exact
      height_sum_[bounds_.index(c)] += p.z() - bounds_.centre(c).z();
      ++count_[bounds_.index(c)];
    }
  }
  tree_.insertPointCloud(
    cloud, octomap::point3d(origin.x(), origin.y(), origin.z()), max_range_, true, true);
}

void SharedMap::assume_ground(const Vec & centre, float radius)
{
  const Cell c = bounds_.cell(centre);
  const int reach = std::ceil(radius / bounds_.resolution);
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      const Cell d = c + Cell(dx, dy, 0);
      if (dx * dx + dy * dy > reach * reach || !bounds_.inside(d)) {
        continue;
      }
      bool known = false;
      for (int dz = -1; dz <= 5; ++dz) {
        const Vec p = bounds_.centre(d + Cell(0, 0, dz));
        const auto * node = tree_.search(p.x(), p.y(), p.z());
        known |= node && tree_.isNodeOccupied(node);
      }
      if (!known) {
        const Vec p = bounds_.centre(d);
        tree_.updateNode(octomap::point3d(p.x(), p.y(), p.z()), true);
        height_sum_[bounds_.index(d)] += centre.z() - p.z();
        ++count_[bounds_.index(d)];
      }
    }
  }
}

void SharedMap::assume_free(const Vec & centre, float radius)
{
  const int reach = std::ceil(radius / bounds_.resolution);
  for (int dx = -reach; dx <= reach; ++dx) {
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dz = -reach; dz <= reach; ++dz) {
        const Cell c = bounds_.cell(centre) + Cell(dx, dy, dz);
        const Vec p = bounds_.centre(c);
        if (bounds_.inside(c) && dx * dx + dy * dy + dz * dz <= reach * reach &&
          !tree_.search(p.x(), p.y(), p.z()))
        {
          tree_.updateNode(octomap::point3d(p.x(), p.y(), p.z()), false);
        }
      }
    }
  }
}

Grid SharedMap::grid() const
{
  Grid g = bounds_;
  g.voxels.assign(count_.size(), Voxel::Unknown);
  g.height.assign(count_.size(), 0.0f);
  for (auto leaf = tree_.begin_leafs(); leaf != tree_.end_leafs(); ++leaf) {
    const Voxel state = tree_.isNodeOccupied(*leaf) ? Voxel::Occupied : Voxel::Free;
    const float half = 0.5f * (leaf.getSize() - g.resolution);  // a pruned leaf is many voxels
    const Vec centre(leaf.getX(), leaf.getY(), leaf.getZ());
    const Cell a = g.cell(centre - Vec::Constant(half)).cwiseMax(0);
    const Cell b = g.cell(centre + Vec::Constant(half)).cwiseMin(g.size - Cell::Ones());
    for (int x = a.x(); x <= b.x(); ++x) {
      for (int y = a.y(); y <= b.y(); ++y) {
        for (int z = a.z(); z <= b.z(); ++z) {
          const size_t i = g.index({x, y, z});
          g.voxels[i] = state;
          if (state == Voxel::Occupied) {
            g.height[i] = g.centre({x, y, z}).z() + (count_[i] ? height_sum_[i] / count_[i] : 0.0f);
          }
        }
      }
    }
  }
  return g;
}
