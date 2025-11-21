#include "SpatialHashGrid.h"

glm::ivec3 SpatialHashGrid::CellPos(const glm::dvec3 &pos) const {
    int x = pos.x / cellSize;
    int y = pos.y / cellSize;
    int z = pos.z / cellSize;
    return {x, y, z};
}
glm::ivec3 SpatialHashGrid::CellPos(Collider *object) const {
    return CellPos(object->GetComponent<Transform>().position);
}
unsigned int SpatialHashGrid::Hash(Collider *object) const { return Hash(CellPos(object)); }
unsigned int SpatialHashGrid::Hash(glm::ivec3 p) const {
    return (unsigned int)((p.x * 3856093) ^ (p.y * 19349663) ^ (p.z * 83492791)) % buckets.size();
}

SpatialHashGrid::SpatialHashGrid(int bucketCount, float cellSize) : cellSize(cellSize) { buckets.resize(bucketCount); }

void SpatialHashGrid::Insert(Collider *object, double margin) {
    glm::ivec3 minBounds = {INT_MAX, INT_MAX, INT_MAX};
    glm::ivec3 maxBounds = {INT_MIN, INT_MIN, INT_MIN};

    glm::dvec3 extremeDirections[] = {glm::dvec3(-1, 0, 0), glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                      glm::dvec3(0, -1, 0), glm::dvec3(0, 0, 1), glm::dvec3(0, 0, -1)};

    Collider &collider = object->GetComponent<Collider>();
    for (auto &&i : extremeDirections) {
        glm::dvec3 extremePoint = collider.SupportMapping(i) + i * (1 + margin);
        glm::ivec3 extremeExtend = extremePoint / (double)cellSize;
        minBounds.x = std::min(minBounds.x, extremeExtend.x);
        minBounds.y = std::min(minBounds.y, extremeExtend.y);
        minBounds.z = std::min(minBounds.z, extremeExtend.z);
        maxBounds.x = std::max(maxBounds.x, extremeExtend.x);
        maxBounds.y = std::max(maxBounds.y, extremeExtend.y);
        maxBounds.z = std::max(maxBounds.z, extremeExtend.z);
    }

    for (int x = minBounds.x; x <= maxBounds.x; x++) {
        for (int y = minBounds.y; y <= maxBounds.y; y++) {
            for (int z = minBounds.z; z <= maxBounds.z; z++) {
                auto point = glm::ivec3{x, y, z};
                buckets[Hash(point)].push_back(object);
            }
        }
    }
}

std::set<Collider *> SpatialHashGrid::Query(Collider *object, double margin) const {
    glm::ivec3 minBounds = {INT_MAX, INT_MAX, INT_MAX};
    glm::ivec3 maxBounds = {INT_MIN, INT_MIN, INT_MIN};

    glm::dvec3 extremeDirections[] = {glm::dvec3(-1, 0, 0), glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                      glm::dvec3(0, -1, 0), glm::dvec3(0, 0, 1), glm::dvec3(0, 0, -1)};

    Collider &collider = object->GetComponent<Collider>();
    for (auto &&i : extremeDirections) {
        glm::dvec3 extremePoint = collider.SupportMapping(i) + i * (1 + margin);
        glm::ivec3 extremeExtend = extremePoint / (double)cellSize;
        minBounds.x = std::min(minBounds.x, extremeExtend.x);
        minBounds.y = std::min(minBounds.y, extremeExtend.y);
        minBounds.z = std::min(minBounds.z, extremeExtend.z);
        maxBounds.x = std::max(maxBounds.x, extremeExtend.x);
        maxBounds.y = std::max(maxBounds.y, extremeExtend.y);
        maxBounds.z = std::max(maxBounds.z, extremeExtend.z);
    }
    std::set<Collider *> ret;
    for (int x = minBounds.x; x <= maxBounds.x; x++) {
        for (int y = minBounds.y; y <= maxBounds.y; y++) {
            for (int z = minBounds.z; z <= maxBounds.z; z++) {
                auto point = glm::ivec3{x, y, z};
                for (auto &&i : buckets[Hash(point)])
                    if (i != object) ret.insert(i);
            }
        }
    }
    return ret;
}

void SpatialHashGrid::Clear() {
    for (auto &&bucket : buckets) bucket.clear();
}
