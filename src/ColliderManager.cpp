#include "ColliderManager.h"
#include "BVH.h"
#include <chrono>
#include <math.h>
#include <system_error>
#include <unordered_map>
using namespace std::chrono;

bool IsVectorZero(dvec3 v, double e) {
    v = glm::abs(v);
    return v.x < e && v.y < e && v.z < e;
}

std::unordered_map<CollisionPair, dvec3, CollisionPair::Hash> collisionsCache;
bool ColliderManager::GJK(const Collider &a, const Collider &b, Support *simplex) {
    // Wyznacz p1 punkt który na pewno jest wewnątrz różnicy minkowskiego, jest to np różnica środków obiektów.
    dvec3 n = {0, 1, 0};
    simplex[0] = Support(a.GetComponent<Transform>().position, b.GetComponent<Transform>().position);
    if (collisionsCache.contains(CollisionPair(&a, &b))) n = collisionsCache.at(CollisionPair(&a, &b));

    // Znjadź p2 na różnicy minkowskiego w kierunku punktu (0,0) z punktu p1.
    if (!IsVectorZero(simplex[0], 0.000000001)) n = glm::normalize(-(dvec3)simplex[0]);
    simplex[1] = Support(a, b, n);

    // Jeżeli p2 nie jest za punktem (0,0) to znaczy że nie ma kolizji.
    double dotProduct = glm::dot((dvec3)simplex[1], n);
    if (dotProduct <= 0) return false;
    // Znjadź p3 na różnicy minkowskiego w kierunku punktu (0,0) z punktu p2.
    n = glm::normalize(-(dvec3)simplex[1]);
    simplex[2] = Support(a, b, n);

    // Jeżeli p1, p2, p3 są kolniowe, to znajdź nowy p3 w kierunku prostopadłym do p1, p2.
    dvec3 cross = glm::cross((dvec3)simplex[1] - (dvec3)simplex[0], (dvec3)simplex[2] - (dvec3)simplex[0]);
    if (IsVectorZero(cross, 0.000000001)) {
        dvec3 c = glm::cross(
            -(dvec3)simplex[0],
            -(dvec3)simplex[1] + dvec3{((dvec3)simplex[1]).y, ((dvec3)simplex[1]).z, ((dvec3)simplex[1]).x}
        );
        if (glm::dot(c, c) == 0) n = dvec3(0, 0, 1);
        else n = glm::normalize(c);
        simplex[2] = Support(a, b, n);
    }

    // Jeżeli p3 nie jest za punktem (0,0) to znaczy że nie ma kolizji.
    dotProduct = glm::dot((dvec3)simplex[2], n);
    if (dotProduct <= 0) return false;

    // Znajdź punkt p4, w kierunku przeciwnym do normalnej trójkąta stworzonego z p1, p2, p3.
    // Jeżeli normalna jest skierowana w kierunku (0,0) to odwróć trójkąt
    n = glm::cross((dvec3)simplex[1] - (dvec3)simplex[0], (dvec3)simplex[2] - (dvec3)simplex[0]);
    if (glm::dot(n, (dvec3)simplex[0]) > 0) {
        std::swap(simplex[0], simplex[1]);
        n = glm::cross((dvec3)simplex[1] - (dvec3)simplex[0], (dvec3)simplex[2] - (dvec3)simplex[0]);
    }
    n = glm::normalize(n);
    simplex[3] = Support(a, b, n);
    dotProduct = glm::dot((dvec3)simplex[3], n);

    // Jeżeli p4 nie jest za punktem (0,0) to nie ma kolizji, natomiast jeżeli jest za to jest kolizja.
    if (dotProduct <= 0) return false;

    // Simplex jest już tetrahedronem, ma 4 trójkąty jeden zawsze na pewno ma normalną po dobrej stronie,
    // przejdź po pozostałych 3, jeżeli (0.0) jest po stronie normalnej trójkąta, to znaczy że jest poza tetrahedronem z
    // tej strony, znajdź nowy punkt na różnicy minkowskiego w kierunku normalnej trójkąta, i zamień go z punktem, który
    // jest na przeciwko trójkąta. Tak powstają 3 nowe trójkąty, powtórz aż żaden nie zostanie zmieniony, czyli jest
    // kolizja, lub aż nie znajdziesz punktu, który jest za (0,0) czyli nie ma kolizji.
    int lastCorrectedPoint = 2;
    for (int i = 0; i < 64; i++) {
        bool triangleOrder = (lastCorrectedPoint % 2) == 0;
        int j = 0;
        for (; j < 3; j++) {
            int baseIndex = lastCorrectedPoint;
            int secondIndex = (baseIndex + j + 1) % 4;
            int triangleWinding = (j + (triangleOrder ? -1 : 1)) % 3;
            if (triangleWinding < 0) triangleWinding = 3 + triangleWinding;
            int thirdIndex = (baseIndex + triangleWinding + 1) % 4;

            n = glm::cross(
                (dvec3)simplex[secondIndex] - (dvec3)simplex[baseIndex],
                (dvec3)simplex[thirdIndex] - (dvec3)simplex[baseIndex]
            );
            if (glm::dot(n, (dvec3)simplex[baseIndex]) < 0) {
                int unusedIndex = 6 - (baseIndex + secondIndex + thirdIndex);
                std::swap(simplex[secondIndex], simplex[thirdIndex]);

                n = glm::normalize(n);
                simplex[unusedIndex] = Support(a, b, n);

                lastCorrectedPoint = unusedIndex;
                if (glm::dot(n, (dvec3)simplex[unusedIndex]) <= 0) return false;

                j = -1;
                break;
            }
        }
        if (j == 3) return true;
    }

    return false;
}

EPATriangle::EPATriangle() {}
EPATriangle::EPATriangle(Support *polytope, const char (&indices)[3]) : indices{indices[0], indices[1], indices[2]} {
    dvec3 a = polytope[indices[0]];
    dvec3 b = polytope[indices[1]];
    dvec3 c = polytope[indices[2]];
    dvec3 u = a - b;
    dvec3 v = a - c;

    if (IsVectorZero(u, 0.000000001)) u = dvec3(0.0000001, 0.0, 0.0);

    normal = glm::cross(u, v);
    if (IsVectorZero(normal, 0.000000001)) normal = glm::cross(glm::cross(u, a), u);

    normal = glm::normalize(normal);
    distance = abs(glm::dot(normal, a));
}

bool EPATriangle::operator<(const EPATriangle &rhs) const { return distance < rhs.distance; }

dvec3 EPATriangle::GetBarycentricCoordinates(Support *polytope, dvec3 p) {
    dvec3 r1 = polytope[indices[0]];
    dvec3 r2 = polytope[indices[1]];
    dvec3 r3 = polytope[indices[2]];

    double t = glm::dot(glm::cross(r1 - r3, r2 - r3), normal);

    dvec3 barycentricCoordinates;
    if (-std::numeric_limits<double>::epsilon() <= t && t <= std::numeric_limits<double>::epsilon()) {
        barycentricCoordinates.x = 0;
        barycentricCoordinates.y = 0;
    } else {
        barycentricCoordinates.x = glm::dot(glm::cross(p - r3, r2 - r3), normal) / t;
        barycentricCoordinates.y = glm::dot(glm::cross(p - r3, r3 - r1), normal) / t;
    }

    barycentricCoordinates.z = 1 - barycentricCoordinates.x - barycentricCoordinates.y;

    return barycentricCoordinates;
}

void ColliderManager::EPA(
    const Collider &a, const Collider &b, Support *polytope, dvec3 *normal, double *depth, dvec3 *p1, dvec3 *p2
) {
    // Na początku politop składa się z 4 punktów,
    // dodaj wszystkie trójkaty tetrahedronu do listy.
    int polytopeCount = 4;
    std::vector<EPATriangle> triangles;
    triangles.reserve(12);
    triangles.emplace_back(EPATriangle(polytope, {0, 2, 1}));
    triangles.emplace_back(EPATriangle(polytope, {1, 3, 0}));
    triangles.emplace_back(EPATriangle(polytope, {2, 0, 3}));
    triangles.emplace_back(EPATriangle(polytope, {3, 1, 2}));

    bool useCached = collisionsCache.contains(CollisionPair(&a, &b));
    useCached = false;
    dvec3 cachedNormal;
    if (useCached) cachedNormal = -collisionsCache.at(CollisionPair(&a, &b));

    EPATriangle *closestTriangle = nullptr;
    for (int i = 0; i < 32; i++) {
        // Jeżeli jest ostatnia normalna to przez 10 kroków "rozszerzaj" trójkąty, które mają podobną normalną.
        if (useCached && i < 10) {
            double maxDot = -10000;
            for (auto &&j : triangles) {
                double dot = glm::dot(cachedNormal, j.normal);
                if (dot > maxDot) {
                    maxDot = dot;
                    closestTriangle = &j;
                }
            }
        } else closestTriangle = &std::min_element(triangles.begin(), triangles.end())[0];

        // Znajdź nowy punkt na różnicy minkowskiego,
        // Jeżeli jest dostatecznie blisko akutalnego punktu,
        // to przyjmujemy, że jest na powieszchni orginalnego krztałtu i kończymi pętle.
        Support newSupport = Support(a, b, closestTriangle->normal);
        double newDistance = glm::dot(closestTriangle->normal, (dvec3)newSupport);
        if (newDistance - closestTriangle->distance <= 0.001) break;

        polytope[polytopeCount++] = newSupport;

        // Zapewnij że politop jest wypukły,
        // poprzez usunięcie wszystkich punktów widocznych z nowego punktu.
        std::set<std::tuple<char, char>> uniqueEdges;
        for (int j = triangles.size() - 1; j >= 0; j--) {
            // Czy trójkąt jest widoczny z nowego punktu.
            auto &entry = triangles[j];
            if (glm::dot(entry.normal, (dvec3)polytope[entry.indices[0]]) - glm::dot(entry.normal, (dvec3)newSupport) <=
                std::numeric_limits<double>::epsilon()) {
                for (int k = 0; k < 3; k++) {
                    char aIndex = triangles[j].indices[k];
                    char bIndex = triangles[j].indices[(k + 1) % 3];
                    if (uniqueEdges.contains({bIndex, aIndex})) uniqueEdges.erase({bIndex, aIndex});
                    else uniqueEdges.insert({aIndex, bIndex});
                }

                triangles[j] = triangles[triangles.size() - 1];
                triangles.pop_back();
            }
        }
        // Połącz wszystkie wolne krawędzie z nowym punktem.
        for (auto [edge1, edge2] : uniqueEdges)
            triangles.emplace_back(EPATriangle(polytope, {edge1, edge2, char(polytopeCount - 1)}));
    }

    if (closestTriangle) {
        *normal = -closestTriangle->normal;
        *depth = closestTriangle->distance;

        dvec3 p = closestTriangle->distance * closestTriangle->normal;
        dvec3 barycentricCoordinates = closestTriangle->GetBarycentricCoordinates(polytope, p);
        *p1 = barycentricCoordinates.x * polytope[closestTriangle->indices[0]].GetA() +
              barycentricCoordinates.y * polytope[closestTriangle->indices[1]].GetA() +
              barycentricCoordinates.z * polytope[closestTriangle->indices[2]].GetA();
        *p2 = barycentricCoordinates.x * polytope[closestTriangle->indices[0]].GetB() +
              barycentricCoordinates.y * polytope[closestTriangle->indices[1]].GetB() +
              barycentricCoordinates.z * polytope[closestTriangle->indices[2]].GetB();
    }
}
bool AABBSphereCollision(const Collider &box, const Collider &sphere, PenetrationConstraint *p) {
    const auto &sphereT = sphere.GetComponent<Transform>();
    const auto &sphereC = sphere.GetComponent<Collider>();
    const auto &boxT = box.GetComponent<Transform>();
    const auto &boxC = box.GetComponent<Collider>();

    glm::dvec3 boxMin = boxT.position - boxC.size;
    glm::dvec3 boxMax = boxT.position + boxC.size;
    glm::dvec3 closestPoint = glm::clamp(sphereT.position, boxMin, boxMax);

    glm::dvec3 n = sphereT.position - closestPoint;
    double d = glm::dot(n, n);
    if (d < sphereC.radius * sphereC.radius) {
        d = glm::sqrt(d);
        if (d == 0) n = glm::dvec3(0, 0, 1);
        else n /= d;
        glm::dvec3 p1 = closestPoint;
        glm::dvec3 p2 = sphereT.position - n * sphereC.radius;
        p1 = dquat(glm::inverse(boxT.rotation)) * (p1 - dvec3(boxT.position));
        p2 = dquat(glm::inverse(sphereT.rotation)) * (p2 - dvec3(sphereT.position));

        *p = PenetrationConstraint(box, sphere, p1, p2, n, sphereC.radius - d);
        return true;
    }
    return false;
}
bool ColliderManager::GetPenetration(const Collider &a, const Collider &b, PenetrationConstraint *penetration) {
    double aInvMass, bInvMass;
    if (a.HasComponent<RigidBody>()) aInvMass = a.GetComponent<RigidBody>().inverseMass;
    else aInvMass = a.GetComponent<Particle>().inverseMass;
    if (b.HasComponent<RigidBody>()) bInvMass = b.GetComponent<RigidBody>().inverseMass;
    else bInvMass = b.GetComponent<Particle>().inverseMass;
    if (aInvMass + bInvMass == 0) return false;

    auto &&aTr = a.GetComponent<Transform>();
    auto &&bTr = b.GetComponent<Transform>();

    dvec3 normal = bTr.position - aTr.position;
    double sqrDist = glm::dot(normal, normal);

    if (sqrDist >= pow(a.boundingSphereRadius + b.boundingSphereRadius, 2)) { return false; }
    double dist = sqrt(sqrDist);
    if (dist == 0) normal = dvec3(0, 0, 1);
    else normal /= dist;
    dvec3 s1 = a.SupportMapping(normal);
    dvec3 s2 = b.SupportMapping(-normal);

    // Separating axis theorem.
    if (glm::dot(normal, s1) < glm::dot(normal, s2)) return false;

    if (a.type == Collider::Type::Sphere && b.type == Collider::Type::Sphere) {
        double depth = (a.radius + b.radius) - dist;
        dvec3 p1 = normal * a.radius;
        dvec3 p2 = -normal * b.radius;

        p1 = glm::inverse(aTr.rotation) * p1;
        p2 = glm::inverse(bTr.rotation) * p2;

        *penetration = PenetrationConstraint(a, b, p1, p2, normal, depth);
        return true;
    }
    if (a.type == Collider::Type::Sphere && b.type == Collider::Type::Box &&
        b.GetComponent<Transform>().rotation == glm::dquat(1, 0, 0, 0)) {
        return AABBSphereCollision(b, a, penetration);
    }
    if (a.type == Collider::Type::Box && b.type == Collider::Type::Sphere &&
        a.GetComponent<Transform>().rotation == glm::dquat(1, 0, 0, 0)) {
        return AABBSphereCollision(a, b, penetration);
    }

    Support polytope[4 + 33];
    bool c = GJK(a, b, polytope);
    if (c) {
        dvec3 normal;
        double depth;
        dvec3 p1, p2;

        EPA(a, b, polytope, &normal, &depth, &p1, &p2);

        p1 = dquat(glm::inverse(aTr.rotation)) * (p1 - dvec3(aTr.position));
        p2 = dquat(glm::inverse(bTr.rotation)) * (p2 - dvec3(bTr.position));

        collisionsCache[CollisionPair(&a, &b)] = normal;
        *penetration = PenetrationConstraint(a, b, p1, p2, normal, depth);
        return true;
    }

    return false;
}
std::vector<PenetrationConstraint> ColliderManager::GetPenetrations() {
    std::vector<PenetrationConstraint> penetrations;
    for (int i = 0; i < components.size(); i++) {
        for (int j = i + 1; j < components.size(); j++) {
            PenetrationConstraint penetration;
            if (GetPenetration(components[i], components[j], &penetration))
                penetrations.emplace_back(std::move(penetration));
        }
    }

    return penetrations;
}

std::vector<PenetrationConstraint> ColliderManager::GetPenetrations(
    Collider *collider, const std::vector<Collider *> &colliders
) {
    std::unordered_set<CollisionPair, CollisionPair::Hash> collisionPairs;
    std::vector<PenetrationConstraint> penetrations;
    for (int j = 0; j < colliders.size(); j++) {
        if (colliders[j] == collider || collisionPairs.contains({colliders[j], collider})) continue;

        PenetrationConstraint penetration;
        if (GetPenetration(*collider, *colliders[j], &penetration)) {
            penetrations.emplace_back(std::move(penetration));
            collisionPairs.insert({colliders[j], collider});
        }
    }

    return penetrations;
}

std::unordered_set<CollisionPair, CollisionPair::Hash> ColliderManager::GetPossibleColliders_BVH(double deltaT) {
    BVH bvh(components, {-100, -100, -50}, {100, 100, 50}, deltaT);

    std::unordered_set<CollisionPair, CollisionPair::Hash> pairs;
    auto t = bvh.GetOverlappingColliderPairs();
    for (auto &&i : t) {
        auto &a = *std::get<0>(i);
        auto &b = *std::get<1>(i);

        double speedA = 0.0f;
        if (a.HasComponent<RigidBody>()) speedA = glm::length(a.GetComponent<RigidBody>().velocity);
        else if (a.HasComponent<Particle>()) speedA = glm::length(a.GetComponent<Particle>().velocity);

        double radiusA = a.boundingSphereRadius * (speedA * deltaT * 2 + 1);
        dvec3 positionA = a.GetComponent<Transform>().position;

        double speedB = 0.0f;
        if (b.HasComponent<RigidBody>()) speedB = glm::length(b.GetComponent<RigidBody>().velocity);
        else if (b.HasComponent<Particle>()) speedB = glm::length(b.GetComponent<Particle>().velocity);

        double radiusB = b.boundingSphereRadius * (speedB * deltaT * 2 + 1);
        dvec3 positionB = b.GetComponent<Transform>().position;
        glm::dvec3 normal = positionB - positionA;
        double d = glm::dot(normal, normal);

        if (d >= pow(radiusA + radiusB, 2)) continue;
        d = glm::sqrt(d);
        if (d == 0) normal = dvec3(0, 0, 1);
        else normal /= d;
        dvec3 s1 = a.SupportMapping(normal) + normal * (speedA * deltaT * 2 + 1);
        dvec3 s2 = b.SupportMapping(-normal) - normal * (speedB * deltaT * 2 + 1);

        // Separating axis theorem.
        if (glm::dot(normal, s1) < glm::dot(normal, s2)) continue;

        pairs.insert(CollisionPair{&a, &b});
    }
    return pairs;
}
std::unordered_set<CollisionPair, CollisionPair::Hash> ColliderManager::GetPossibleColliders_Grid(double deltaT) {
    static SpatialHashGrid grid(4096, 4.0f);
    grid.Clear();

    std::vector<Collider *> extraChecks;
    for (auto &&i : components) {
        double speed = 0.0f;
        if (i.HasComponent<RigidBody>()) {
            if (i.GetComponent<RigidBody>().inverseMass == 0) {
                extraChecks.push_back(&i);
                continue;
            }
            speed = glm::length(i.GetComponent<RigidBody>().velocity);
        } else if (i.HasComponent<Particle>()) speed = glm::length(i.GetComponent<Particle>().velocity);

        grid.Insert(&i, speed * deltaT * 2);
    }

    std::unordered_set<CollisionPair, CollisionPair::Hash> pairs;

    for (auto &&i : components) {

        if (i.HasComponent<RigidBody>())
            if (i.GetComponent<RigidBody>().inverseMass == 0) continue;

        double speed = 0.0f;
        if (i.HasComponent<RigidBody>()) speed = glm::length(i.GetComponent<RigidBody>().velocity);
        else if (i.HasComponent<Particle>()) speed = glm::length(i.GetComponent<Particle>().velocity);

        double radiusA = i.boundingSphereRadius * (speed * deltaT * 2 + 1);
        dvec3 positionA = i.GetComponent<Transform>().position;
        for (auto &&j : grid.Query(&i, speed * deltaT * 2)) {
            if (&i == j) continue;
            if (pairs.contains(CollisionPair{j, &i}) || pairs.contains(CollisionPair{&i, j})) continue;

            if (j->HasComponent<RigidBody>()) speed = glm::length(j->GetComponent<RigidBody>().velocity);
            else if (j->HasComponent<Particle>()) speed = glm::length(j->GetComponent<Particle>().velocity);

            double radiusB = j->boundingSphereRadius * (speed * deltaT * 2 + 1);
            dvec3 positionB = j->GetComponent<Transform>().position;
            glm::dvec3 d = positionB - positionA;

            if (glm::dot(d, d) >= pow(radiusA + radiusB, 2)) continue;
            pairs.insert(CollisionPair{&i, j});
        }

        for (auto &&j : extraChecks) {
            if (&i == j) continue;
            if (pairs.contains(CollisionPair{j, &i}) || pairs.contains(CollisionPair{&i, j})) continue;

            if (j->HasComponent<RigidBody>()) speed = glm::length(j->GetComponent<RigidBody>().velocity);
            else if (j->HasComponent<Particle>()) speed = glm::length(j->GetComponent<Particle>().velocity);

            double radiusB = j->boundingSphereRadius * (speed * deltaT * 2 + 1);
            dvec3 positionB = j->GetComponent<Transform>().position;
            glm::dvec3 d = positionB - positionA;

            if (glm::dot(d, d) >= pow(radiusA + radiusB, 2)) continue;
            pairs.insert(CollisionPair{&i, j});
        }
    }
    return pairs;
}

std::unordered_set<CollisionPair, CollisionPair::Hash> ColliderManager::GetPossibleColliders_Brute(double deltaT) {
    std::unordered_set<CollisionPair, CollisionPair::Hash> pairs;

    for (auto &&i : components) {
        double speed = 0.0f;
        if (i.HasComponent<RigidBody>()) speed = glm::length(i.GetComponent<RigidBody>().velocity);
        else if (i.HasComponent<Particle>()) speed = glm::length(i.GetComponent<Particle>().velocity);

        double radiusA = i.boundingSphereRadius * (speed * deltaT * 2 + 1);
        dvec3 positionA = i.GetComponent<Transform>().position;
        for (auto &&j : components) {
            if (&i == &j) continue;
            if (pairs.contains(CollisionPair{&j, &i}) || pairs.contains(CollisionPair{&i, &j})) continue;

            if (j.HasComponent<RigidBody>()) speed = glm::length(j.GetComponent<RigidBody>().velocity);
            else if (j.HasComponent<Particle>()) speed = glm::length(j.GetComponent<Particle>().velocity);

            double radiusB = j.boundingSphereRadius * (speed * deltaT * 2 + 1);
            dvec3 positionB = j.GetComponent<Transform>().position;
            glm::dvec3 d = positionB - positionA;

            if (glm::dot(d, d) >= pow(radiusA + radiusB, 2)) continue;
            pairs.insert(CollisionPair{&i, &j});
        }
    }
    return pairs;
}
