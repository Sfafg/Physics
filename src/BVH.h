#pragma once
#include "Components.h"
#include <algorithm>
#include <stack>
#include <vector>

using namespace glm;
class BVH {

    struct Node {
        dvec3 min;
        dvec3 max;
        Node *left;
        union {
            Node *right;
            Collider *collider;
        };

        Node(Node *left, Node *right);
        Node(Collider *c, double deltaT);

        bool Overlaps(dvec3 Min, dvec3 Max);

        bool Overlaps(Node *n);
        bool IsLeaf();
    };
    struct Pair {
        unsigned int code;
        Collider *c;

        bool operator<(const Pair &o);
    };

    Node *root;
    dvec3 worldMin;
    dvec3 worldMax;
    double deltaT;

  public:
    BVH(std::vector<Collider> &colliders, dvec3 worldMin, dvec3 worldMax, double deltaT);

    std::vector<std::tuple<Collider *, Collider *>> GetOverlappingColliderPairs();

  private:
    void GetOverlappingColliderPairs(
        Node *nodeA, Node *nodeB, std::vector<std::tuple<Collider *, Collider *>> &ret, bool a = true
    );

    Node *CreateSubTree(const std::vector<Pair> list, int begin, int end);

    unsigned int ExpandBits(unsigned int v);

    unsigned int MortonCode(const Collider &c);
};
