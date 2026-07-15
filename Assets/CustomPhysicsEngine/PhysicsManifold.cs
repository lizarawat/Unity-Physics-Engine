using UnityEngine;

namespace CustomPhysics
{
    public struct PhysicsManifold
    {
        public CustomRigidBody2D bodyA;
        public CustomRigidBody2D bodyB;
        
        public CustomCollider2D colliderA;
        public CustomCollider2D colliderB;

        public Vector2 normal;      // Points from A to B
        public float penetration;   // Depth of overlap

        // Up to 2 contact points for 2D rigid bodies (flat surface contact)
        public Vector2 contact1;
        public Vector2 contact2;
        public int contactCount;

        // Friction and bounciness properties
        public float restitution;
        public float staticFriction;
        public float dynamicFriction;

        // Accumulated impulses for solver warm-starting (ensures fast convergence for stacking)
        public float impulseN1;
        public float impulseN2;
        public float impulseT1;
        public float impulseT2;

        public PhysicsManifold(CustomCollider2D colA, CustomCollider2D colB)
        {
            colliderA = colA;
            colliderB = colB;
            bodyA = colA.RigidBody;
            bodyB = colB.RigidBody;

            normal = Vector2.zero;
            penetration = 0f;
            contact1 = Vector2.zero;
            contact2 = Vector2.zero;
            contactCount = 0;

            // Combine material properties (standard formulas: multiplicative restitution, pythagorean friction)
            restitution = Mathf.Min(colA.restitution, colB.restitution);
            
            // Friction combined using geometric mean: sqrt(fA * fB)
            staticFriction = Mathf.Sqrt(colA.staticFriction * colB.staticFriction);
            dynamicFriction = Mathf.Sqrt(colA.dynamicFriction * colB.dynamicFriction);

            impulseN1 = 0f;
            impulseN2 = 0f;
            impulseT1 = 0f;
            impulseT2 = 0f;
        }

        // Resets the manifold but keeps body/collider reference
        public void Reset()
        {
            normal = Vector2.zero;
            penetration = 0f;
            contact1 = Vector2.zero;
            contact2 = Vector2.zero;
            contactCount = 0;
            // Material properties are recalculated in constructor
        }
    }
}
