using UnityEngine;

namespace CustomPhysics
{
    public class CustomCircleCollider2D : CustomCollider2D
    {
        public float radius = 0.5f;

        protected override void Awake()
        {
            colliderType = ColliderType.Circle;
            base.Awake();
        }

        public override float CalculateMomentOfInertia(float mass)
        {
            // Center of mass inertia: I = 0.5 * m * r^2
            float iCom = 0.5f * mass * radius * radius;
            
            // Parallel Axis Theorem: I = I_com + m * d^2
            float distSq = offset.sqrMagnitude;
            return iCom + mass * distSq;
        }

        public override AABB GetAABB(Vector2 bodyPosition, float bodyAngle)
        {
            Vector2 worldCenter = bodyPosition + PhysicsMath.Rotate(offset, bodyAngle);
            Vector2 extents = new Vector2(radius, radius);
            return new AABB(worldCenter - extents, worldCenter + extents);
        }

        public Vector2 GetWorldCenter()
        {
            if (rigidBody == null) return (Vector2)transform.position + offset;
            return rigidBody.Position + PhysicsMath.Rotate(offset, rigidBody.Angle);
        }

        private void OnDrawGizmosSelected()
        {
            Gizmos.color = Color.green;
            Vector2 center = GetWorldCenter();
            Gizmos.DrawWireSphere(center, radius);
        }
    }
}
