// TSP of the local planning of HEHA (arXiv:2510.04161, Sec. V-B): a cycle that starts at vertex 0,
// the robot, visits all other vertices and returns to it.

#pragma once

#include <vector>

namespace tsp
{

// cost[u][v] from u to v, may be asymmetric. Returns the vertices after 0 in the order of the visit,
// or nothing if there is no finite cycle. Exact for small instances, otherwise a good guess.
std::vector<int> solve(const std::vector<std::vector<double>> & cost);

}  // namespace tsp
