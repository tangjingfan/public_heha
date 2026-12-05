// Terrain analysis: finds the surfaces a ground robot may stand on, and the stairs among them

#pragma once

#include <vector>

#include "map.hpp"

enum class Ground : uint8_t {
  Flat,      // any ground robot
  Stairs,    // only robots that climb stairs
  Obstacle,  // too steep, or not enough points to tell
};

struct Surface
{
  int x, y;      // column
  float z;       // height
  float slope;   // of the fitted plane, in radians
  Ground kind;
};

struct TerrainParameters
{
  float radius = 0.5f;          // of the patch that a plane is fitted to
  float stairs_slope = 0.17f;   // steeper than this (10 degrees) is not flat
  float max_slope = 0.8f;       // steeper than this (45 degrees) is an obstacle
  float min_stairs_rise = 0.3f; // a lower region is not a flight of stairs
  float max_step = 0.2f;        // between neighbouring columns
  float headroom = 0.5f;        // free space above a surface
};

struct Terrain
{
  Grid columns;                // only its horizontal geometry is used
  std::vector<int> first;      // surfaces of column c: first[c] to first[c + 1]
  std::vector<Surface> surfaces;

  int column(int x, int y) const {return x * columns.size.y() + y;}
  // Surface of a column closest to a height, or -1 if there is none within tolerance
  int find(int x, int y, float z, float tolerance) const;
  Vec position(int surface) const;
};

Terrain analyse_terrain(const Grid & grid, const TerrainParameters & parameters);
