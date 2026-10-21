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
    double w1, w2 = 0;
    if (a->HasComponent<RigidBody>()) w1 = a->GetComponent<RigidBody>().GetMass(r1, normal);
    else w1 = a->GetComponent<Particle>().inverseMass;

    if (b->HasComponent<RigidBody>()) w2 = b->GetComponent<RigidBody>().GetMass(r2, normal);
    else w2 = b->GetComponent<Particle>().inverseMass;

    // Handle depenetration.
    auto [normalImpulse, normalLambda] = ApplyPositionDelta(normal, depth, w1, w2, 0);
    if (a->HasComponent<RigidBody>()) a->GetComponent<RigidBody>().ApplyPositionalImpulse(normalImpulse, r1);
    else a->GetComponent<Particle>().ApplyPositionalImpulse(normalImpulse);

    if (b->HasComponent<RigidBody>()) b->GetComponent<RigidBody>().ApplyPositionalImpulse(-normalImpulse, r2);
    else b->GetComponent<Particle>().ApplyPositionalImpulse(-normalImpulse);

    r1 = GetR1();
    r2 = GetR2();

    // Handle static friction.
    dvec3 P1 = r1 + a->GetComponent<Transform>().position;
    dvec3 P2 = r2 + b->GetComponent<Transform>().position;

    auto previousPosition1 = a->HasComponent<RigidBody>() ? a->GetComponent<RigidBody>().previousPosition
                                                          : a->GetComponent<Particle>().previousPosition;
    auto previousPosition2 = b->HasComponent<RigidBody>() ? b->GetComponent<RigidBody>().previousPosition
                                                          : b->GetComponent<Particle>().previousPosition;
    auto previousRotation1 = a->HasComponent<RigidBody>() ? a->GetComponent<RigidBody>().previousRotation
                                                          : a->GetComponent<Transform>().rotation;
    auto previousRotation2 = b->HasComponent<RigidBody>() ? b->GetComponent<RigidBody>().previousRotation
                                                          : b->GetComponent<Transform>().rotation;

    dvec3 P1_ = previousPosition1 + previousRotation1 * pointA;
    dvec3 P2_ = previousPosition2 + previousRotation2 * pointB;
    dvec3 deltaP = (P1 - P1_) - (P2 - P2_);
    dvec3 deltaPTangential = deltaP - glm::dot(deltaP, normal) * normal;
    double length = glm::length(deltaPTangential);
    if (length != 0) deltaPTangential /= length;

    if (a->HasComponent<RigidBody>()) w1 = a->GetComponent<RigidBody>().GetMass(r1, deltaPTangential);
    else w1 = a->GetComponent<Particle>().inverseMass;
    if (b->HasComponent<RigidBody>()) w2 = b->GetComponent<RigidBody>().GetMass(r2, deltaPTangential);
    else w2 = b->GetComponent<Particle>().inverseMass;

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
        if (a->HasComponent<RigidBody>()) a->GetComponent<RigidBody>().ApplyPositionalImpulse(tangentialImpulse, r1);
        else a->GetComponent<Particle>().ApplyPositionalImpulse(tangentialImpulse);

        if (b->HasComponent<RigidBody>()) b->GetComponent<RigidBody>().ApplyPositionalImpulse(-tangentialImpulse, r2);
        else b->GetComponent<Particle>().ApplyPositionalImpulse(-tangentialImpulse);
    }
}

void PenetrationConstraint::SolveVelocities(double restitutionCutoff, double deltaT) {
    if (depth <= 0) return;

    Transform &aTr = a->GetComponent<Transform>();
    Transform &bTr = b->GetComponent<Transform>();
    dvec3 r1 = GetR1();
    dvec3 r2 = GetR2();
    dvec3 velocity(0, 0, 0);
    if (a->HasComponent<RigidBody>()) {
        velocity +=
            a->GetComponent<RigidBody>().velocity + glm::cross(a->GetComponent<RigidBody>().angularVelocity, r1);
    } else velocity += a->GetComponent<Particle>().velocity;
    if (b->HasComponent<RigidBody>()) {
        velocity -=
            b->GetComponent<RigidBody>().velocity + glm::cross(b->GetComponent<RigidBody>().angularVelocity, r2);
    } else velocity -= b->GetComponent<Particle>().velocity;
    double normalVelocity = glm::dot(normal, velocity);

    // Handle dynamic friction.
    {
        dvec3 tangentialVelocity = velocity - normal * normalVelocity;
        double tangentialSpeed = glm::length(tangentialVelocity);
        if (tangentialSpeed != 0) tangentialVelocity /= tangentialSpeed;
        int total = 0;
        double frictionCoefficient = 0;

        double w1, w2;
        if (a->HasComponent<RigidBody>()) {
            w1 = a->GetComponent<RigidBody>().inverseMass + glm::dot(
                                                                glm::cross(aTr.rotation * r1, tangentialVelocity),
                                                                a->GetComponent<RigidBody>().inverseInertiaTensor *
                                                                    glm::cross(aTr.rotation * r1, tangentialVelocity)
                                                            );

            frictionCoefficient += a->GetComponent<RigidBody>().dynamicFrictionCoefficient;
            total++;
        } else w1 = a->GetComponent<Particle>().inverseMass;

        if (b->HasComponent<RigidBody>()) {
            frictionCoefficient += b->GetComponent<RigidBody>().dynamicFrictionCoefficient;
            total++;
            w2 = b->GetComponent<RigidBody>().inverseMass +
                 glm::dot(
                     glm::cross(r2, tangentialVelocity),
                     b->GetComponent<RigidBody>().inverseInertiaTensor * glm::cross(r2, tangentialVelocity)
                 );
        } else w2 = b->GetComponent<Particle>().inverseMass;
        if (total != 0) frictionCoefficient /= total;

        auto aaa = (deltaT * deltaT);
        auto aa = normalLambda / aaa;
        dvec3 frictionDeltaV =
            -tangentialVelocity *
            std::min(frictionCoefficient * std::abs(normalLambda / (deltaT * deltaT)), tangentialSpeed);
        dvec3 p = frictionDeltaV / (w1 + w2);
        if (a->HasComponent<RigidBody>()) a->GetComponent<RigidBody>().ApplyVelocityImpulse(p, r1);
        else a->GetComponent<Particle>().ApplyVelocityImpulse(p);
        if (b->HasComponent<RigidBody>()) b->GetComponent<RigidBody>().ApplyVelocityImpulse(-p, r2);
        else b->GetComponent<Particle>().ApplyVelocityImpulse(-p);
    }

    // Handle restitution.
    int total = 0;
    double restitution = 0, w1, w2;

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
        (a->HasComponent<RigidBody>() ? a->GetComponent<RigidBody>().previousVelocity +
                                            glm::cross(a->GetComponent<RigidBody>().previousVelocity, r1)
                                      : a->GetComponent<Particle>().previousVelocity) -
        (b->HasComponent<RigidBody>() ? b->GetComponent<RigidBody>().previousVelocity +
                                            glm::cross(b->GetComponent<RigidBody>().previousVelocity, r2)
                                      : b->GetComponent<Particle>().previousVelocity);

    double previousNormalVelocity = glm::dot(normal, previousVelocity);
    dvec3 deltaV = normal * (-normalVelocity + std::min(-restitution * previousNormalVelocity, 0.0));
    if (a->HasComponent<RigidBody>()) {
        w1 = a->GetComponent<RigidBody>().inverseMass +
             glm::dot(
                 glm::cross(aTr.rotation * r1, normal),
                 a->GetComponent<RigidBody>().inverseInertiaTensor * glm::cross(aTr.rotation * r1, normal)
             );

        restitution += a->GetComponent<RigidBody>().restitutionCoefficient;
        total++;
    } else w1 = a->GetComponent<Particle>().inverseMass;

    if (b->HasComponent<RigidBody>()) {
        restitution += b->GetComponent<RigidBody>().restitutionCoefficient;
        total++;
        w2 = b->GetComponent<RigidBody>().inverseMass +
             glm::dot(
                 glm::cross(r2, normal), b->GetComponent<RigidBody>().inverseInertiaTensor * glm::cross(r2, normal)
             );
    } else w2 = b->GetComponent<Particle>().inverseMass;
    dvec3 p = deltaV / (w1 + w2);
    if (a->HasComponent<RigidBody>()) a->GetComponent<RigidBody>().ApplyVelocityImpulse(p, r1);
    else a->GetComponent<Particle>().ApplyVelocityImpulse(p);
    if (b->HasComponent<RigidBody>()) b->GetComponent<RigidBody>().ApplyVelocityImpulse(-p, r2);
    else b->GetComponent<Particle>().ApplyVelocityImpulse(-p);
}

void DistanceConstraint::SolvePositions(double deltaT) {
    // Handle depenetration.
    glm::dvec3 dir = a->GetPosition() - b->GetPosition();
    double dist = glm::length(dir);
    dir /= dist;

    double w1, w2;
    w1 = a->inverseMass;
    w2 = b->inverseMass;
    auto [impulse, lambda] = ApplyPositionDelta(dir, dist - restLength, w1, w2, complience / (deltaT * deltaT));
    a->ApplyPositionalImpulse(impulse);
    b->ApplyPositionalImpulse(-impulse);
}

void DistanceConstraint::SolveVelocities(double deltaT) {
    // Handle depenetration.
    glm::dvec3 dir = a->GetPosition() - b->GetPosition();
    double dist = glm::length(dir);
    dir /= dist;

    double w1, w2, v1, v2;
    w1 = a->inverseMass;
    w2 = b->inverseMass;
    v1 = glm::dot(-dir, a->velocity);
    v2 = glm::dot(dir, b->velocity);
    dvec3 impulse = -dir * glm::dot(dir, a->velocity - b->velocity) / (w1 + w2 + 0.01 / (deltaT * deltaT));
    a->ApplyVelocityImpulse(impulse);
    b->ApplyVelocityImpulse(-impulse);
}
