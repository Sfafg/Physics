#pragma once
#include "ColliderManager.h"
#include "Components.h"
#include "SpatialHashGrid.h"
#include "UISystems.h"
#include <algorithm>
#include <chrono>
#include <execution>
#include <math.h>
#include <random>

using namespace std::chrono_literals;
using namespace std::chrono;

using dvec2 = glm::dvec2;
using dvec3 = glm::dvec3;
using dquat = glm::dquat;

class ParticlePhysics : public ECS::System<Particle> {
  public:
    static std::vector<DistanceConstraint> distConstraints;
    static void Integrate(double subDeltaT);
    static void HandleConstraints(double subDeltaT);
    static void UpdateVelocities(double subDeltaT);
    static void SolveVelocities(double subDeltaT);
};
inline std::vector<DistanceConstraint> ParticlePhysics::distConstraints = {};

/// @brief System zajmujący się dynamiką obiektów sztywnych.
/// @details Działa na podstawie metody XPBD(Extended Position Based Dynamics), kolizje wykrywane są z pomocą klasy
/// ColliderManager.
/// @ref ColliderManager
class Physics : public ECS::System<RigidBody> {
  public:
    static dvec3 gravity;
    static double deltaT;
    static int subStepCount;

    static void Update() {
        double subDeltaT = deltaT / subStepCount;

        auto start = high_resolution_clock::now();
        std::unordered_set<CollisionPair, CollisionPair::Hash> possibleColliders;
        switch (SettingsSystem::partitioningSchema) {
        case 0: possibleColliders = ColliderManager::GetPossibleColliders_Brute(deltaT); break;
        case 1: possibleColliders = ColliderManager::GetPossibleColliders_Grid(deltaT); break;
        default: possibleColliders = ColliderManager::GetPossibleColliders_BVH(deltaT);
        }
        for (int i = 0; i < subStepCount; i++) Substep(subDeltaT, possibleColliders);
        /* std::cout << duration_cast<microseconds>(high_resolution_clock::now() - start) << '\n'; */
    }

    static void Substep(double subDeltaT, std::unordered_set<CollisionPair, CollisionPair::Hash> &possibleColliders) {
        // Integration
        for (auto &&rb : components) {
            rb.AddForce(gravity, subDeltaT);
            rb.Integrate(subDeltaT);
        }
        ParticlePhysics::Integrate(subDeltaT);

        std::vector<PenetrationConstraint> penetrations;
        std::for_each(
            std::execution::par, possibleColliders.begin(), possibleColliders.end(),
            [&penetrations, &subDeltaT](auto &&pair) {
                PenetrationConstraint t;
                if (ColliderManager::GetPenetration(*pair.a, *pair.b, &t)) { penetrations.emplace_back(std::move(t)); }
            }
        );

        // Position Solve.
        for (int k = 0; k < SettingsSystem::solveIterations; k++) {
            std::for_each(
                std::execution::par, penetrations.begin(), penetrations.end(),
                [&subDeltaT](auto &&penetration) { penetration.SolvePositions(subDeltaT); }
            );
        }

        ParticlePhysics::HandleConstraints(subDeltaT);

        // Velocity update.
        std::for_each(std::execution::par_unseq, components.begin(), components.end(), [&subDeltaT](auto &&rb) {
            rb.UpdateVelocities(subDeltaT);
        });
        ParticlePhysics::UpdateVelocities(subDeltaT);

        // Velocity Solve.
        for (auto &&p : penetrations) p.SolveVelocities(glm::length(gravity), subDeltaT);
        ParticlePhysics::SolveVelocities(subDeltaT);
    }
};
inline dvec3 Physics::gravity = {0, 0, -9.81};
inline double Physics::deltaT = 1.0 / 70.0;
inline int Physics::subStepCount = 8;

inline void ParticlePhysics::Integrate(double subDeltaT) {
    for (auto &&p : components) {
        p.AddForce(Physics::gravity, subDeltaT);
        p.Integrate(subDeltaT);
    }
}
inline void ParticlePhysics::HandleConstraints(double subDeltaT) {
    std::for_each(std::execution::par, distConstraints.begin(), distConstraints.end(), [&subDeltaT](auto &&c) {
        c.SolvePositions(subDeltaT);
    });
}
inline void ParticlePhysics::UpdateVelocities(double subDeltaT) {
    std::for_each(std::execution::par_unseq, components.begin(), components.end(), [&subDeltaT](auto &&p) {
        p.UpdateVelocities(subDeltaT);
    });
}
inline void ParticlePhysics::SolveVelocities(double subDeltaT) {
    for (auto &&c : distConstraints) c.SolveVelocities(subDeltaT);
}
