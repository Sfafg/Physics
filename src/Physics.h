#pragma once
#include "ColliderManager.h"
#include "Components.h"
#include "SpatialHashGrid.h"
#include "UISystems.h"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <execution>
#include <math.h>
#include <random>

using namespace std::chrono_literals;
using namespace std::chrono;

using dvec2 = glm::dvec2;
using dvec3 = glm::dvec3;
using dquat = glm::dquat;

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

        std::vector<PenetrationConstraint> penetrations;
        for (const auto &pair : possibleColliders) {
            PenetrationConstraint t;
            if (ColliderManager::GetPenetration(*pair.a, *pair.b, &t)) penetrations.emplace_back(std::move(t));
        }

        // Position Solve.
        for (int k = 0; k < SettingsSystem::solveIterations; k++) {
            for (auto &penetration : penetrations) penetration.SolvePositions(subDeltaT);
        }

        // Velocity update.
        for (auto &rb : components) rb.UpdateVelocities(subDeltaT);

        // Velocity Solve.
        for (auto &&p : penetrations) p.SolveVelocities(glm::length(gravity), subDeltaT);
    }
};
inline dvec3 Physics::gravity = {0, 0, -9.81};
inline double Physics::deltaT = 1.0 / 70.0;
inline int Physics::subStepCount = 8;
