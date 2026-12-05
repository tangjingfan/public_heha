// The OctoMap that all robots share, and a dense copy of it for planning

#pragma once

#include <octomap/octomap.h>

#include <Eigen/Core>
#include <cstdint>
#include <memory>
#include <vector>

using Vec = Eigen::Vector3f;
using Cell = Eigen::Vector3i;

enum class Voxel : uint8_t {Unknown, Free, Occupied};

// Dense copy of the map inside of the exploration bounds
struct Grid
{
  Vec origin = Vec::Zero();  // lower corner
  float resolution = 0.1f;
  Cell size = Cell::Zero();
  std::vector<Voxel> voxels;
  std::vector<float> height;  // mean height of the points in an occupied voxel

  bool inside(const Cell & c) const
  {
    return (c.array() >= 0).all() && (c.array() < size.array()).all();
  }
  size_t index(const Cell & c) const
  {
    return (static_cast<size_t>(c.x()) * size.y() + c.y()) * size.z() + c.z();
  }
  Voxel at(const Cell & c) const {return inside(c) ? voxels[index(c)] : Voxel::Unknown;}
  Cell cell(const Vec & p) const
  {
    return ((p - origin) / resolution).array().floor().cast<int>();
  }
  Vec centre(const Cell & c) const
  {
    return origin + resolution * (c.cast<float>() + Vec::Constant(0.5f));
  }
  // No occupied voxel between the two points, and no unknown one either, except at the very end
  bool visible(const Vec & from, const Vec & to) const;
};

class SharedMap
{
public:
  SharedMap(double resolution, const Vec & low, const Vec & high, double max_range);

  // points: in the map frame, seen from origin
  void insert(const std::vector<Vec> & points, const Vec & origin);
  // Space that a robot cannot see but must be there: ground below it, or air around it
  void assume_ground(const Vec & centre, float radius);
  void assume_free(const Vec & centre, float radius);
  void update() {tree_.updateInnerOccupancy();}  // after insertions
  Grid grid() const;
  const octomap::OcTree & tree() const {return tree_;}

private:
  octomap::OcTree tree_;
  double max_range_;
  Grid bounds_;  // geometry only
  std::vector<float> height_sum_;
  std::vector<uint32_t> count_;
};
