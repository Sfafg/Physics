#include "BVH.h"

BVH::Node::Node(BVH::Node *left, BVH::Node *right) : left(left), right(right) {
    min.x = std::min(left->min.x, right->min.x);
    min.y = std::min(left->min.y, right->min.y);
    min.z = std::min(left->min.z, right->min.z);
    max.x = std::max(left->max.x, right->max.x);
    max.y = std::max(left->max.y, right->max.y);
    max.z = std::max(left->max.z, right->max.z);
}
BVH::Node::Node(Collider *c, double deltaT) : left(nullptr), collider(c) {
    min = {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
    max = {std::numeric_limits<double>::min(), std::numeric_limits<double>::min(), std::numeric_limits<double>::min()};
    glm::dvec3 extremeDirections[] = {glm::dvec3(-1, 0, 0), glm::dvec3(1, 0, 0), glm::dvec3(0, 1, 0),
                                      glm::dvec3(0, -1, 0), glm::dvec3(0, 0, 1), glm::dvec3(0, 0, -1)};

    double margin = 0;
    if (c->HasComponent<RigidBody>()) margin = glm::length(c->GetComponent<RigidBody>().velocity);
    else if (c->HasComponent<Particle>()) margin = glm::length(c->GetComponent<Particle>().velocity);
    margin *= deltaT * 2;

    for (auto &&i : extremeDirections) {
        glm::dvec3 extremePoint = collider->SupportMapping(i) + i * (1 + margin);
        min.x = std::min(min.x, extremePoint.x);
        min.y = std::min(min.y, extremePoint.y);
        min.z = std::min(min.z, extremePoint.z);
        max.x = std::max(max.x, extremePoint.x);
        max.y = std::max(max.y, extremePoint.y);
        max.z = std::max(max.z, extremePoint.z);
    }
}

bool BVH::Node::Overlaps(dvec3 Min, dvec3 Max) {
    return (min.x <= Max.x && max.x >= Min.x) && (min.y <= Max.y && max.y >= Min.y) &&
           (min.z <= Max.z && max.z >= Min.z);
}

bool BVH::Node::Overlaps(BVH::Node *n) { return Overlaps(n->min, n->max); }
bool BVH::Node::IsLeaf() { return !left; }

bool BVH::Pair::operator<(const Pair &o) { return code < o.code; }

BVH::BVH(std::vector<Collider> &colliders, dvec3 worldMin, dvec3 worldMax, double deltaT)
    : worldMin(worldMin), worldMax(worldMax), deltaT(deltaT) {

    std::vector<Pair> list;
    list.reserve(colliders.size());
    for (auto &&i : colliders) {
        Pair p(MortonCode(i), &i);
        auto it = std::lower_bound(list.begin(), list.end(), p);
        list.insert(it, p);
    }

    root = CreateSubTree(list, 0, list.size() - 1);
}

std::vector<std::tuple<Collider *, Collider *>> BVH::GetOverlappingColliderPairs() {
    std::vector<std::tuple<Collider *, Collider *>> ret;
    GetOverlappingColliderPairs(root->left, root->right, ret);
    return ret;
}

void BVH::GetOverlappingColliderPairs(
    BVH::Node *nodeA, BVH::Node *nodeB, std::vector<std::tuple<Collider *, Collider *>> &ret, bool a
) {
    if (nodeA->Overlaps(nodeB)) {
        if (nodeA->IsLeaf() && nodeB->IsLeaf()) {
            ret.push_back(std::make_tuple(nodeA->collider, nodeB->collider));
        } else if (nodeA->IsLeaf()) {
            GetOverlappingColliderPairs(nodeA, nodeB->left, ret);
            GetOverlappingColliderPairs(nodeA, nodeB->right, ret);
        } else if (nodeB->IsLeaf()) {
            GetOverlappingColliderPairs(nodeA->left, nodeB, ret);
            GetOverlappingColliderPairs(nodeA->right, nodeB, ret);
        } else {
            GetOverlappingColliderPairs(nodeA->left, nodeB->left, ret, false);
            GetOverlappingColliderPairs(nodeA->left, nodeB->right, ret, false);
            GetOverlappingColliderPairs(nodeA->right, nodeB->left, ret, false);
            GetOverlappingColliderPairs(nodeA->right, nodeB->right, ret, false);
        }
    }
    if (!a) return;

    if (!nodeA->IsLeaf()) GetOverlappingColliderPairs(nodeA->left, nodeA->right, ret);
    if (!nodeB->IsLeaf()) GetOverlappingColliderPairs(nodeB->left, nodeB->right, ret);
}

BVH::Node *BVH::CreateSubTree(const std::vector<Pair> list, int begin, int end) {
    if (begin == end) { return new BVH::Node(list[begin].c, deltaT); }
    int m = (begin + end) / 2;
    BVH::Node *left = CreateSubTree(list, begin, m);
    BVH::Node *right = CreateSubTree(list, m + 1, end);
    return new BVH::Node(left, right);
}

unsigned int BVH::ExpandBits(unsigned int v) {
    v = (v * 0x00010001) & 0xFF0000FF;
    v = (v * 0x00000101) & 0x0F00F00F;
    v = (v * 0x00000011) & 0xC30C30C3;
    v = (v * 0x00000005) & 0x49249249;
    return v;
}

unsigned int BVH::MortonCode(const Collider &c) {
    dvec3 p = c.GetComponent<Transform>().position;
    p -= worldMin;
    p /= worldMax - worldMin;
    p = clamp(p, {0, 0, 0}, {1, 1, 1});
    p *= 1024;

    // Dodaj miejsca na pozostałe bity między aktualnymi bitami;
    unsigned int x = ExpandBits(p.x);
    unsigned int y = ExpandBits(p.y);
    unsigned int z = ExpandBits(p.z);

    return x | (y << 1) | (z << 2);
}
