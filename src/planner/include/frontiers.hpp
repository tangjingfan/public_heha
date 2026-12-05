// Frontiers: free cells next to unknown cells in the occupancy map of each floor, in clusters, with
// the places to see them from. The robots find their paths in 3D, on the roadmaps.

#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "map.hpp"
#include "roadmap.hpp"
#include "terrain.hpp"

struct Frontier
{
  std::vector<Vec> cells;
  Vec centre;  // the cell closest to the mean
};

struct FrontierParameters
{
  int min_cells = 4;        // columns, smaller clusters are ignored
  float min_area = 0.6f;    // of the unknown space behind a frontier, or it is only a hole
  float min_ground = 5.0f;  // area of connected known ground, or it is only a table
  float min_floor = 10.0f;  // area of flat ground at the same height for a floor, not a landing
  float max_step = 0.2f;    // between neighbouring columns of the ground
  float max_size = 2.5f;    // larger clusters are split
};

// The occupancy map of a floor, flattened. Its stairs and landings, up and down to half the storey
// height, are on it too.
struct FloorMap
{
  // As in nav_msgs/OccupancyGrid. Free cells that no robot can get to are in between.
  static constexpr int8_t kFree = 0, kOutOfReach = 50, kOccupied = 100, kUnknown = -1;

  float height = 0.0f;  // of the floor
  Eigen::Vector2f origin = Eigen::Vector2f::Zero();  // lower corner
  float resolution = 0.1f;
  int size_x = 0, size_y = 0;
  std::vector<int8_t> cells;  // row after row of x, as in nav_msgs/OccupancyGrid

  bool inside(int x, int y) const {return x >= 0 && y >= 0 && x < size_x && y < size_y;}
  int index(int x, int y) const {return y * size_x + x;}
  int8_t at(int x, int y) const {return cells[index(x, y)];}
};

// Frontiers of the occupancy map of each floor. The floors, and the storey height between them, are
// found from large flat ground at the same height.
// maps: if given, the occupancy maps of the floors, for display
std::vector<Frontier> find_frontiers(
  const Grid & grid, const Terrain & terrain, const FrontierParameters & parameters,
  std::vector<FloorMap> * maps = nullptr);

// Where a robot can look from. It faces the way it came, which matters if its lidar is tilted.
struct Candidate
{
  int node;
  Vec eye;   // position of the lidar
  Vec axis;  // its vertical axis
};

std::vector<Candidate> find_candidates(
  const Robot & robot, const Roadmap & roadmap, const Roadmap::Tree & from_robot, float yaw,
  float min_distance);

// Node closest to the frontier, or -1 if none is close. Not close to the excluded places.
int find_closest(
  const Frontier & frontier, const Robot & robot, const std::vector<Candidate> & candidates,
  const std::vector<Vec> & excluded);

// Node from where the robot sees most of the frontier, or -1. Not close to the excluded places.
int find_viewpoint(
  const Frontier & frontier, const Robot & robot, const std::vector<Candidate> & candidates,
  const Roadmap::Tree & from_robot, const std::vector<Vec> & excluded, const Grid & grid,
  float min_share);
