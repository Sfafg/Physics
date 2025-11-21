#pragma once
#include "Components.h"
#include <set>
#include <vector>

class SpatialHashGrid {
  public:
    float cellSize;
    std::vector<std::vector<Collider *>> buckets;

    glm::ivec3 CellPos(const glm::dvec3 &pos) const;
    glm::ivec3 CellPos(Collider *object) const;
    unsigned int Hash(Collider *object) const;
    unsigned int Hash(glm::ivec3 p) const;

  public:
    SpatialHashGrid(int bucketCount, float cellSize);

    void Insert(Collider *object, double margin);

    std::set<Collider *> Query(Collider *object, double margin) const;

    void Clear();
};
