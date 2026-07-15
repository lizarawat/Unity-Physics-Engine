using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    public class CustomPhysicsVisualizer : MonoBehaviour
    {
        [Header("Visualization Options")]
        public bool drawColliders = true;
        public bool drawAABBs = false;
        public bool drawContacts = true;
        public bool drawNormals = true;
        public bool drawSpatialGrid = false;
        public bool drawVelocities = false;

        [Header("Colors")]
        public Color colliderColor = Color.green;
        public Color staticColliderColor = Color.gray;
        public Color aabbColor = new Color(0.2f, 0.6f, 1f, 0.3f);
        public Color contactColor = Color.red;
        public Color normalColor = Color.cyan;
        public Color gridColor = new Color(0.5f, 0.5f, 0.5f, 0.2f);
        public Color velocityColor = Color.yellow;

        [Header("Sizes")]
        [Range(0.02f, 0.5f)] public float contactPointSize = 0.08f;
        [Range(0.1f, 2.0f)] public float normalLineLength = 0.5f;
        [Range(0.1f, 2.0f)] public float velocityScale = 0.2f;

        private void OnDrawGizmos()
        {
            if (CustomPhysicsWorld.Instance == null) return;

            // 1. Draw Spatial Partitioning Grid
            if (drawSpatialGrid)
            {
                DrawGridLines();
            }

            List<CustomCollider2D> colliders = CustomPhysicsWorld.Instance.GetColliders();
            if (colliders == null) return;

            // 2. Draw Colliders and AABBs
            for (int i = 0; i < colliders.Count; i++)
            {
                CustomCollider2D col = colliders[i];
                if (col == null || col.RigidBody == null) continue;

                Color colColor = col.RigidBody.bodyType == BodyType.Static ? staticColliderColor : colliderColor;

                // Draw shapes
                if (drawColliders)
                {
                    Gizmos.color = colColor;
                    if (col.colliderType == ColliderType.Circle)
                    {
                        var circle = (CustomCircleCollider2D)col;
                        Gizmos.DrawWireSphere(circle.GetWorldCenter(), circle.radius);
                        // Draw radial line to show rotation
                        Vector2 center = circle.GetWorldCenter();
                        Vector2 radVec = PhysicsMath.Rotate(Vector2.right, col.RigidBody.Angle) * circle.radius;
                        Gizmos.DrawLine(center, center + radVec);
                    }
                    else if (col.colliderType == ColliderType.Box)
                    {
                        var box = (CustomBoxCollider2D)col;
                        BoxVertices verts = box.GetVertices();
                        Gizmos.DrawLine(verts.v0, verts.v1);
                        Gizmos.DrawLine(verts.v1, verts.v2);
                        Gizmos.DrawLine(verts.v2, verts.v3);
                        Gizmos.DrawLine(verts.v3, verts.v0);
                    }
                }

                // Draw AABBs
                if (drawAABBs)
                {
                    AABB aabb = col.GetAABB(col.RigidBody.Position, col.RigidBody.Angle);
                    Gizmos.color = aabbColor;
                    Vector2 center = (aabb.min + aabb.max) * 0.5f;
                    Vector2 size = aabb.max - aabb.min;
                    Gizmos.DrawWireCube(new Vector3(center.x, center.y, 0f), new Vector3(size.x, size.y, 0f));
                }

                // Draw Velocities
                if (drawVelocities && col.RigidBody.bodyType == BodyType.Dynamic)
                {
                    Gizmos.color = velocityColor;
                    Vector2 pos = col.RigidBody.Position;
                    Vector2 vel = col.RigidBody.Velocity;
                    Gizmos.DrawLine(pos, pos + vel * velocityScale);
                }
            }

            // 3. Draw Contacts and Normals
            List<PhysicsManifold> manifolds = CustomPhysicsWorld.Instance.GetActiveManifolds();
            if (manifolds == null) return;

            for (int i = 0; i < manifolds.Count; i++)
            {
                PhysicsManifold m = manifolds[i];

                for (int c = 0; c < m.contactCount; c++)
                {
                    Vector2 contact = c == 0 ? m.contact1 : m.contact2;

                    if (drawContacts)
                    {
                        Gizmos.color = contactColor;
                        Gizmos.DrawSphere(new Vector3(contact.x, contact.y, 0f), contactPointSize);
                    }

                    if (drawNormals)
                    {
                        Gizmos.color = normalColor;
                        // Draw collision normal pointing out of body A
                        Gizmos.DrawLine(contact, contact + m.normal * normalLineLength);
                    }
                }
            }
        }

        private void DrawGridLines()
        {
            float cellSize = CustomPhysicsWorld.Instance.GetCellSize();
            if (cellSize <= 0.1f) return;

            Gizmos.color = gridColor;

            // Draw grid in the visible viewport
            Camera cam = Camera.main;
            if (cam == null) return;

            // Get camera bounds
            float height = cam.orthographicSize * 2.0f;
            float width = height * cam.aspect;
            Vector3 camPos = cam.transform.position;

            float minX = camPos.x - width * 0.5f;
            float maxX = camPos.x + width * 0.5f;
            float minY = camPos.y - height * 0.5f;
            float maxY = camPos.y + height * 0.5f;

            // Clamp bounds to multiples of cell size
            int startGridX = Mathf.FloorToInt(minX / cellSize);
            int endGridX = Mathf.CeilToInt(maxX / cellSize);
            int startGridY = Mathf.FloorToInt(minY / cellSize);
            int endGridY = Mathf.CeilToInt(maxY / cellSize);

            // Draw vertical lines
            for (int x = startGridX; x <= endGridX; x++)
            {
                float posX = x * cellSize;
                Gizmos.DrawLine(new Vector3(posX, minY, 0f), new Vector3(posX, maxY, 0f));
            }

            // Draw horizontal lines
            for (int y = startGridY; y <= endGridY; y++)
            {
                float posY = y * cellSize;
                Gizmos.DrawLine(new Vector3(minX, posY, 0f), new Vector3(maxX, posY, 0f));
            }
        }
    }
}
