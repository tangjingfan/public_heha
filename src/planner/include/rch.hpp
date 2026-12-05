// RCH, the global planner of HEHA (arXiv:2510.04161).
//
// Min-max multiple Hamiltonian path problem with assignment constraints: every node is visited by
// exactly one robot, the paths start at the robots and may end anywhere, and the cost of the
// longest path (the makespan) is minimised.

#pragma once

#include <limits>
#include <vector>

namespace rch
{

constexpr double kForbidden = std::numeric_limits<double>::infinity();

struct Instance
{
  // start[i][v]: cost for robot i from its position to node v, kForbidden if i may not visit v
  std::vector<std::vector<double>> start;
  // travel[i][u][v]: cost for robot i from node u to node v. Must satisfy the triangle inequality.
  std::vector<std::vector<std::vector<double>>> travel;
};

struct Plan
{
  bool found = false;                   // false if a node has no robot, or the time was too short
  std::vector<std::vector<int>> paths;  // nodes of each robot, in order
  std::vector<double> costs;            // of each path
  double makespan = 0.0;
  double bound = 1.0;  // the makespan is at most this many times the optimum
};

// Anytime: the first plan comes fast and is improved until it is optimal or the time is over.
Plan solve(const Instance & instance, double time_limit);

}  // namespace rch
