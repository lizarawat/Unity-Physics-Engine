using UnityEngine;

namespace CustomPhysics
{
    public struct BoxVertices
    {
        public Vector2 v0; // Bottom-Left
        public Vector2 v1; // Bottom-Right
        public Vector2 v2; // Top-Right
        public Vector2 v3; // Top-Left

        public Vector2 this[int index]
        {
            get
            {
                switch (index)
                {
                    case 0: return v0;
                    case 1: return v1;
                    case 2: return v2;
                    case 3: return v3;
                    default: throw new System.IndexOutOfRangeException();
                }
            }
        }
    }

    public class CustomBoxCollider2D : CustomCollider2D
    {
        public Vector2 size = Vector2.one;

        protected override void Awake()
        {
            colliderType = ColliderType.Box;
            base.Awake();
        }

        public override float CalculateMomentOfInertia(float mass)
        {
            // Center of mass inertia: I = 1/12 * m * (w^2 + h^2)
            float w = size.x;
            float h = size.y;
            float iCom = (1.0f / 12.0f) * mass * (w * w + h * h);

            // Parallel Axis Theorem: I = I_com + m * d^2
            float distSq = offset.sqrMagnitude;
            return iCom + mass * distSq;
        }

        // Returns world-space vertices of the box
        public BoxVertices GetVertices()
        {
            Vector2 bodyPos = rigidBody != null ? rigidBody.Position : (Vector2)transform.position;
            float bodyAng = rigidBody != null ? rigidBody.Angle : transform.rotation.eulerAngles.z * Mathf.Deg2Rad;
            return GetVertices(bodyPos, bodyAng);
        }

        public BoxVertices GetVertices(Vector2 bodyPos, float bodyAngle)
        {
            float hw = size.x * 0.5f;
            float hh = size.y * 0.5f;

            // Local vertices with offset
            Vector2 l0 = new Vector2(-hw, -hh) + offset;
            Vector2 l1 = new Vector2(hw, -hh) + offset;
            Vector2 l2 = new Vector2(hw, hh) + offset;
            Vector2 l3 = new Vector2(-hw, hh) + offset;

            BoxVertices verts;
            verts.v0 = bodyPos + PhysicsMath.Rotate(l0, bodyAngle);
            verts.v1 = bodyPos + PhysicsMath.Rotate(l1, bodyAngle);
            verts.v2 = bodyPos + PhysicsMath.Rotate(l2, bodyAngle);
            verts.v3 = bodyPos + PhysicsMath.Rotate(l3, bodyAngle);

            return verts;
        }

        // Returns world-space local axes of the box (face normals)
        public void GetAxes(float bodyAngle, out Vector2 axisX, out Vector2 axisY)
        {
            axisX = PhysicsMath.Rotate(Vector2.right, bodyAngle);
            axisY = PhysicsMath.Rotate(Vector2.up, bodyAngle);
        }

        public override AABB GetAABB(Vector2 bodyPosition, float bodyAngle)
        {
            BoxVertices verts = GetVertices(bodyPosition, bodyAngle);

            float minX = Mathf.Min(verts.v0.x, Mathf.Min(verts.v1.x, Mathf.Min(verts.v2.x, verts.v3.x)));
            float maxX = Mathf.Max(verts.v0.x, Mathf.Max(verts.v1.x, Mathf.Max(verts.v2.x, verts.v3.x)));
            float minY = Mathf.Min(verts.v0.y, Mathf.Min(verts.v1.y, Mathf.Min(verts.v2.y, verts.v3.y)));
            float maxY = Mathf.Max(verts.v0.y, Mathf.Max(verts.v1.y, Mathf.Max(verts.v2.y, verts.v3.y)));

            return new AABB(new Vector2(minX, minY), new Vector2(maxX, maxY));
        }

        private void OnDrawGizmosSelected()
        {
            Gizmos.color = Color.green;
            BoxVertices verts = GetVertices();
            Gizmos.DrawLine(verts.v0, verts.v1);
            Gizmos.DrawLine(verts.v1, verts.v2);
            Gizmos.DrawLine(verts.v2, verts.v3);
            Gizmos.DrawLine(verts.v3, verts.v0);
        }
    }
}
