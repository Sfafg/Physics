#pragma once
#include "Components.h"
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
using dvec2 = glm::dvec2;
using dvec3 = glm::dvec3;
using dquat = glm::dquat;

/// @brief Ogarnicznik penetracji, używany przy odpowiedzi na kolizje.
class PenetrationConstraint {
  public:
    const Collider *a;
    const Collider *b;
    dvec3 pointA;
    dvec3 pointB;
    dvec3 normal;
    double depth;

  private:
    double normalLambda;

  public:
    PenetrationConstraint();
    PenetrationConstraint(const Collider &a, const Collider &b, dvec3 pointA, dvec3 pointB, dvec3 normal, double depth);

    /// @brief Rozwiązuje pozycje obiektów biorących udział.
    /// @param deltaT zmiana w czasie
    void SolvePositions(double deltaT);

    /// @brief Rozwiązuje prędkości obiektów biorących udział.
    /// @param restitutionCutoff granica prędkości normalnej poniżej której restytucja jest ustawiana na 0
    /// @param deltaT zmiana w czasie
    void SolveVelocities(double restitutionCutoff, double deltaT);

  private:
    dvec3 GetR1() const;
    dvec3 GetR2() const;
};

class DistanceConstraint {
  public:
    Particle *a;
    Particle *b;
    double complience;
    double restLength;
    DistanceConstraint(Particle *a, Particle *b, double complience, double restLength)
        : a(a), b(b), complience(complience), restLength(restLength) {}
    DistanceConstraint(Particle *a, Particle *b, double complience = 0.0)
        : a(a), b(b), complience(complience),
          restLength(glm::distance(a->GetComponent<Transform>().position, b->GetComponent<Transform>().position)) {}

    void SolvePositions(double deltaT);
    void SolveVelocities(double deltaT);
};
