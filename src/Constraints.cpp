#include "Constraints.h"
#include <cassert>

std::tuple<dvec3, double> ApplyPositionDelta(
    dvec3 changeNormal, double changeMagnitude, RigidBody &a, dvec3 r1, RigidBody &b, dvec3 r2, double alpha
) {
    double lambda = -changeMagnitude / (a.GetMass(r1, changeNormal) + b.GetMass(r2, changeNormal) + alpha);
    dvec3 impulse = lambda * changeNormal;

    return {impulse, lambda};
}

std::tuple<dvec3, double> ApplyPositionDelta(
    dvec3 changeNormal, double changeMagnitude, double inverseMass1, double InverseMass2, double alpha
) {
    double lambda = -changeMagnitude / (inverseMass1 + InverseMass2 + alpha);
    dvec3 impulse = lambda * changeNormal;

    return {impulse, lambda};
}

PenetrationConstraint::PenetrationConstraint() {}
PenetrationConstraint::PenetrationConstraint(
    const Collider &a, const Collider &b, dvec3 pointA, dvec3 pointB, dvec3 normal, double depth
)
    : a(&a), b(&b), pointA(pointA), pointB(pointB), normal(normal), depth(depth) {}

dvec3 PenetrationConstraint::GetR1() const { return a->GetComponent<Transform>().rotation * pointA; }

dvec3 PenetrationConstraint::GetR2() const { return b->GetComponent<Transform>().rotation * pointB; }

void PenetrationConstraint::SolvePositions(double deltaT) {
    // Points relative to centers of mass.
    dvec3 r1 = GetR1();
    dvec3 r2 = GetR2();
    depth = glm::dot(r1 + a->GetComponent<Transform>().position - (r2 + b->GetComponent<Transform>().position), normal);

    if (depth <= 0) return;
    double w1 = a->GetComponent<RigidBody>().GetMass(r1, normal);
    double w2 = b->GetComponent<RigidBody>().GetMass(r2, normal);

    // Handle depenetration.
    auto [normalImpulse, lambda] = ApplyPositionDelta(normal, depth, w1, w2, 0);
    normalLambda = lambda;
    a->GetComponent<RigidBody>().ApplyPositionalImpulse(normalImpulse, r1);
    b->GetComponent<RigidBody>().ApplyPositionalImpulse(-normalImpulse, r2);

    r1 = GetR1();
    r2 = GetR2();

    // Handle static friction.
    dvec3 P1 = r1 + a->GetComponent<Transform>().position;
    dvec3 P2 = r2 + b->GetComponent<Transform>().position;

    auto previousPosition1 = a->GetComponent<RigidBody>().previousPosition;
    auto previousPosition2 = b->GetComponent<RigidBody>().previousPosition;
    auto previousRotation1 = a->GetComponent<RigidBody>().previousRotation;
    auto previousRotation2 = b->GetComponent<RigidBody>().previousRotation;

    dvec3 P1_ = previousPosition1 + previousRotation1 * pointA;
    dvec3 P2_ = previousPosition2 + previousRotation2 * pointB;
    dvec3 deltaP = (P1 - P1_) - (P2 - P2_);
    dvec3 deltaPTangential = deltaP - glm::dot(deltaP, normal) * normal;
    double length = glm::length(deltaPTangential);
    if (length != 0) deltaPTangential /= length;

    w1 = a->GetComponent<RigidBody>().GetMass(r1, deltaPTangential);
    w2 = b->GetComponent<RigidBody>().GetMass(r2, deltaPTangential);

    auto [tangentialImpulse, tangentialLambda] = ApplyPositionDelta(deltaPTangential, length, w1, w2, 0);
    int total = 0;
    double frictionCeofficient = 0.0;
    if (a->HasComponent<RigidBody>()) {
        total++;
        frictionCeofficient += a->GetComponent<RigidBody>().staticFrictionCoefficient;
    }
    if (b->HasComponent<RigidBody>()) {
        total++;
        frictionCeofficient += b->GetComponent<RigidBody>().staticFrictionCoefficient;
    }
    if (total != 0) frictionCeofficient /= total;

    if (std::abs(tangentialLambda) < frictionCeofficient * std::abs(normalLambda)) {
        a->GetComponent<RigidBody>().ApplyPositionalImpulse(tangentialImpulse, r1);
        b->GetComponent<RigidBody>().ApplyPositionalImpulse(-tangentialImpulse, r2);
    }
}

void PenetrationConstraint::SolveVelocities(double restitutionCutoff, double deltaT) {
    if (depth <= 0) return;

    dvec3 r1 = GetR1();
    dvec3 r2 = GetR2();
    dvec3 velocity(0, 0, 0);
    velocity += a->GetComponent<RigidBody>().velocity + glm::cross(a->GetComponent<RigidBody>().angularVelocity, r1);
    velocity -= b->GetComponent<RigidBody>().velocity + glm::cross(b->GetComponent<RigidBody>().angularVelocity, r2);
    double normalVelocity = glm::dot(normal, velocity);

    // Handle dynamic friction.
    {
        dvec3 tangentialVelocity = velocity - normal * normalVelocity;
        double tangentialSpeed = glm::length(tangentialVelocity);
        if (tangentialSpeed != 0) tangentialVelocity /= tangentialSpeed;

        double frictionCoefficient = 0.0;
        int total = 0;
        if (a->HasComponent<RigidBody>()) {
            frictionCoefficient += a->GetComponent<RigidBody>().dynamicFrictionCoefficient;
            total++;
        }
        if (b->HasComponent<RigidBody>()) {
            frictionCoefficient += b->GetComponent<RigidBody>().dynamicFrictionCoefficient;
            total++;
        }
        if (total != 0) frictionCoefficient /= total;

        double w1 = a->GetComponent<RigidBody>().GetMass(r1, tangentialVelocity);
        double w2 = b->GetComponent<RigidBody>().GetMass(r2, tangentialVelocity);

        dvec3 frictionDeltaV =
            -tangentialVelocity *
            std::min(frictionCoefficient * std::abs(normalLambda / (deltaT * deltaT)), tangentialSpeed);
        dvec3 p = frictionDeltaV / (w1 + w2);
        a->GetComponent<RigidBody>().ApplyVelocityImpulse(p, r1);
        b->GetComponent<RigidBody>().ApplyVelocityImpulse(-p, r2);
    }

    // Handle restitution.
    int total = 0;
    double restitution = 0;

    if (a->HasComponent<RigidBody>()) {
        restitution += a->GetComponent<RigidBody>().restitutionCoefficient;
        total++;
    }
    if (b->HasComponent<RigidBody>()) {
        restitution += b->GetComponent<RigidBody>().restitutionCoefficient;
        total++;
    }
    if (total != 0) restitution /= total;
    else restitution = 1.0f;

    if (glm::abs(normalVelocity) <= 2 * restitutionCutoff * deltaT) restitution = 0.0;

    dvec3 previousVelocity =
        (a->GetComponent<RigidBody>().previousVelocity +
         glm::cross(a->GetComponent<RigidBody>().previousAngularVelocity, r1)) -
        (b->GetComponent<RigidBody>().previousVelocity + glm::cross(b->GetComponent<RigidBody>().previousAngularVelocity, r2));

    double previousNormalVelocity = glm::dot(normal, previousVelocity);
    dvec3 deltaV = normal * (-normalVelocity + std::min(-restitution * previousNormalVelocity, 0.0));

    double w1 = a->GetComponent<RigidBody>().GetMass(r1, normal);
    double w2 = b->GetComponent<RigidBody>().GetMass(r2, normal);
    dvec3 p = deltaV / (w1 + w2);
    a->GetComponent<RigidBody>().ApplyVelocityImpulse(p, r1);
    b->GetComponent<RigidBody>().ApplyVelocityImpulse(-p, r2);
}
