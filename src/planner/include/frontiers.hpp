// Frontiers: free space next to unknown space, in clusters, with the places to see them from

#pragma once

#include <vector>

#include "map.hpp"
#include "roadmap.hpp"

struct Frontier
{
  std::vector<Vec> cells;
  Vec centre;  // the cell closest to the mean
};

struct FrontierParameters
{
  int coarse = 2;        // voxels per side of a frontier cell
  int min_cells = 8;     // smaller clusters are ignored
  float min_unknown = 0.5f;  // share of unknown cells around the unknown side of a frontier
  float max_size = 2.5f; // larger clusters are split
};

std::vector<Frontier> find_frontiers(const Grid & grid, const FrontierParameters & parameters);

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

// Candidates at the edge of the known ground
std::vector<Candidate> find_edges(
  const std::vector<Candidate> & candidates, const Roadmap & roadmap, const Grid & grid,
  const Terrain & terrain);

// Node of the edge that is closest to the frontier, or -1. Not close to the excluded places.
int find_edge(
  const Frontier & frontier, const std::vector<Candidate> & edges,
  const std::vector<Vec> & excluded);

// Node from where the robot sees most of the frontier, or -1. Not close to the excluded places.
int find_viewpoint(
  const Frontier & frontier, const Robot & robot, const std::vector<Candidate> & candidates,
  const Roadmap::Tree & from_robot, const std::vector<Vec> & excluded, const Grid & grid,
  float min_share);
