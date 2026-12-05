// Where a robot can go: a graph on the ground for ground robots, in the air for aerial robots

#pragma once

#include <string>
#include <vector>

#include "map.hpp"
#include "terrain.hpp"

struct Robot
{
  std::string name;
  bool aerial = false;
  bool stairs = false;         // can climb them
  float speed = 1.0f;
  float radius = 0.35f;        // kept clear of obstacles
  float sensor_height = 0.4f;  // of state_estimation above the ground, 0 for aerial robots
  float max_step = 0.1f;       // ground robots: height of a step it can take
  float blind_radius = 1.0f;   // ground robots: the lidar does not see the ground closer than this
  float min_z = -1e3f, max_z = 1e3f;       // aerial robots: flight height
  float lidar_pitch = 0.0f;    // the lidar is tilted forwards by this angle
  float min_elevation = -0.26f, max_elevation = 0.26f;  // of the rays, in the tilted frame
  float view_range = 5.0f;     // frontiers are looked at from at most this far
};

struct Roadmap
{
  struct Edge {int to; float time;};

  std::vector<Vec> nodes;                // positions on the ground, or in the air
  std::vector<std::vector<Edge>> edges;

  int nearest(const Vec & position, float max_distance) const;

  // Travel times from a node to all others, and the node before each of them
  struct Tree {std::vector<float> time; std::vector<int> parent;};
  Tree shortest_paths(int from) const;
  // Straightened path from the root of a tree
  std::vector<Vec> path(const Tree & tree, int to) const;

private:
  friend Roadmap make_roadmap(const Robot &, const Grid &, const Terrain &);
  bool straight(int from, int to) const;
  int find(float x, float y, float z, float tolerance) const;

  Vec origin_;
  float spacing_ = 0.1f;
  int size_x_ = 0, size_y_ = 0;
  std::vector<std::vector<int>> columns_;  // nodes per column
  std::vector<float> penalty_;             // of the travel time, close to obstacles and on stairs
};

Roadmap make_roadmap(const Robot & robot, const Grid & grid, const Terrain & terrain);
