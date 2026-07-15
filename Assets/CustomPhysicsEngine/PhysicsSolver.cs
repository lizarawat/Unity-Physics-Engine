using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    public static class PhysicsSolver
    {
        // Struct to hold pre-calculated constraint data for velocity resolution
        private struct ContactConstraint
        {
            public Vector2 rA;
            public Vector2 rB;
            
            public float massEffN; // Effective mass for normal
            public float massEffT; // Effective mass for tangent (friction)
            
            public float bias;     // Baumgarte stabilization + restitution
            
            public float accumImpulseN; // Accumulated normal impulse
            public float accumImpulseT; // Accumulated tangent impulse
        }

        // Pre-allocated arrays to avoid GC allocations during solver loops
        private static ContactConstraint[] constraints = new ContactConstraint[2000];
        private static int constraintCount = 0;

        // Warm-starting threshold (optional)
        private const float VelocityThreshold = 0.2f; // Min velocity for bounciness
        private const float BaumgarteFactor = 0.2f;    // Baumgarte position correction rate
        private const float Slop = 0.01f;              // Penetration allowance

        private static void ResizeConstraintsBuffer(int requiredSize)
        {
            if (requiredSize > constraints.Length)
            {
                int newSize = Mathf.Max(constraints.Length * 2, requiredSize);
                constraints = new ContactConstraint[newSize];
            }
        }

        // Phase 1: Pre-solve (calculates contact points, vectors, and effective masses)
        public static void PreSolve(List<PhysicsManifold> manifolds, float dt)
        {
            constraintCount = 0;
            // Each manifold can have up to 2 contact points
            ResizeConstraintsBuffer(manifolds.Count * 2);

            float invDt = dt > 0 ? 1.0f / dt : 0f;

            for (int m = 0; m < manifolds.Count; m++)
            {
                PhysicsManifold manifold = manifolds[m];

                CustomRigidBody2D bodyA = manifold.bodyA;
                CustomRigidBody2D bodyB = manifold.bodyB;

                float invMassA = bodyA.InverseMass;
                float invMassB = bodyB.InverseMass;
                float invIA = bodyA.InverseInertia;
                float invIB = bodyB.InverseInertia;

                Vector2 normal = manifold.normal;
                Vector2 tangent = new Vector2(-normal.y, normal.x); // Tangent is perp to normal

                // Solve up to 2 contact points
                for (int c = 0; c < manifold.contactCount; c++)
                {
                    Vector2 contactPoint = c == 0 ? manifold.contact1 : manifold.contact2;

                    Vector2 rA = contactPoint - bodyA.Position;
                    Vector2 rB = contactPoint - bodyB.Position;

                    // 1. Normal constraint math
                    float rnA = PhysicsMath.Cross(rA, normal);
                    float rnB = PhysicsMath.Cross(rB, normal);
                    float kNormal = invMassA + invMassB + rnA * rnA * invIA + rnB * rnB * invIB;
                    float massEffN = kNormal > 0f ? 1.0f / kNormal : 0f;

                    // 2. Tangent constraint math (friction)
                    float rtA = PhysicsMath.Cross(rA, tangent);
                    float rtB = PhysicsMath.Cross(rB, tangent);
                    float kTangent = invMassA + invMassB + rtA * rtA * invIA + rtB * rtB * invIB;
                    float massEffT = kTangent > 0f ? 1.0f / kTangent : 0f;

                    // 3. Baumgarte Position Correction
                    float penetrationCorrection = Mathf.Max(0f, manifold.penetration - Slop);
                    float bias = BaumgarteFactor * penetrationCorrection * invDt;

                    // 4. Restitution (bounciness)
                    Vector2 relativeVel = (bodyB.Velocity + PhysicsMath.Cross(bodyB.AngularVelocity, rB)) - 
                                          (bodyA.Velocity + PhysicsMath.Cross(bodyA.AngularVelocity, rA));
                    float velAlongNormal = Vector2.Dot(relativeVel, normal);

                    if (velAlongNormal < -VelocityThreshold)
                    {
                        bias += -manifold.restitution * velAlongNormal;
                    }

                    // Store inside static cache
                    ContactConstraint cc;
                    cc.rA = rA;
                    cc.rB = rB;
                    cc.massEffN = massEffN;
                    cc.massEffT = massEffT;
                    cc.bias = bias;
                    cc.accumImpulseN = 0f; // Initialize accumulator
                    cc.accumImpulseT = 0f;

                    constraints[constraintCount++] = cc;
                }
            }
        }

        // Phase 2: Solve Velocity Constraints (Runs multiple iterations)
        public static void Solve(List<PhysicsManifold> manifolds, int iterations)
        {
            // Solve iteratively
            for (int iter = 0; iter < iterations; iter++)
            {
                int constraintIdx = 0;

                for (int m = 0; m < manifolds.Count; m++)
                {
                    PhysicsManifold manifold = manifolds[m];

                    CustomRigidBody2D bodyA = manifold.bodyA;
                    CustomRigidBody2D bodyB = manifold.bodyB;

                    float invMassA = bodyA.InverseMass;
                    float invMassB = bodyB.InverseMass;
                    float invIA = bodyA.InverseInertia;
                    float invIB = bodyB.InverseInertia;

                    Vector2 normal = manifold.normal;
                    Vector2 tangent = new Vector2(-normal.y, normal.x);

                    for (int c = 0; c < manifold.contactCount; c++)
                    {
                        ContactConstraint cc = constraints[constraintIdx];

                        // --- Normal Impulse Resolution ---
                        // Relative velocity at contact point
                        Vector2 relativeVel = (bodyB.Velocity + PhysicsMath.Cross(bodyB.AngularVelocity, cc.rB)) - 
                                              (bodyA.Velocity + PhysicsMath.Cross(bodyA.AngularVelocity, cc.rA));
                        float velAlongNormal = Vector2.Dot(relativeVel, normal);

                        // Impulse delta
                        float deltaImpulseN = cc.massEffN * (cc.bias - velAlongNormal);
                        
                        // Clamp accumulated normal impulse to remain positive (collision pushes, doesn't pull)
                        float oldAccumImpulseN = cc.accumImpulseN;
                        cc.accumImpulseN = Mathf.Max(oldAccumImpulseN + deltaImpulseN, 0f);
                        float appliedImpulseN = cc.accumImpulseN - oldAccumImpulseN;

                        // Apply normal impulses
                        Vector2 impulseVecN = normal * appliedImpulseN;
                        bodyA.Velocity -= impulseVecN * invMassA;
                        bodyA.AngularVelocity -= invIA * PhysicsMath.Cross(cc.rA, impulseVecN);

                        bodyB.Velocity += impulseVecN * invMassB;
                        bodyB.AngularVelocity += invIB * PhysicsMath.Cross(cc.rB, impulseVecN);

                        // --- Friction/Tangent Impulse Resolution ---
                        // Recompute relative velocity after normal impulse
                        relativeVel = (bodyB.Velocity + PhysicsMath.Cross(bodyB.AngularVelocity, cc.rB)) - 
                                      (bodyA.Velocity + PhysicsMath.Cross(bodyA.AngularVelocity, cc.rA));
                        float velAlongTangent = Vector2.Dot(relativeVel, tangent);

                        // Friction impulse delta
                        float deltaImpulseT = cc.massEffT * (-velAlongTangent);

                        // Coulomb's Law: Friction force <= normal force * friction coefficient
                        float maxFriction = cc.accumImpulseN * manifold.dynamicFriction;
                        
                        float oldAccumImpulseT = cc.accumImpulseT;
                        cc.accumImpulseT = Mathf.Clamp(oldAccumImpulseT + deltaImpulseT, -maxFriction, maxFriction);
                        float appliedImpulseT = cc.accumImpulseT - oldAccumImpulseT;

                        // Apply tangent friction impulses
                        Vector2 impulseVecT = tangent * appliedImpulseT;
                        bodyA.Velocity -= impulseVecT * invMassA;
                        bodyA.AngularVelocity -= invIA * PhysicsMath.Cross(cc.rA, impulseVecT);

                        bodyB.Velocity += impulseVecT * invMassB;
                        bodyB.AngularVelocity += invIB * PhysicsMath.Cross(cc.rB, impulseVecT);

                        // Save updated constraint back to buffer
                        constraints[constraintIdx++] = cc;
                    }
                }
            }
        }
    }
}
