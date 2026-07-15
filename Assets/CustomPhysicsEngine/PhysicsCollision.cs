using UnityEngine;

namespace CustomPhysics
{
    public static class PhysicsCollision
    {
        // Thread-safe and GC-free static array for axes testing
        private static readonly Vector2[] testAxes = new Vector2[4];

        // Detects collision and populates the manifold
        public static bool DetectCollision(ref PhysicsManifold manifold)
        {
            CustomCollider2D colA = manifold.colliderA;
            CustomCollider2D colB = manifold.colliderB;

            if (colA.colliderType == ColliderType.Circle && colB.colliderType == ColliderType.Circle)
            {
                return CircleVsCircle(ref manifold, (CustomCircleCollider2D)colA, (CustomCircleCollider2D)colB);
            }
            else if (colA.colliderType == ColliderType.Circle && colB.colliderType == ColliderType.Box)
            {
                return CircleVsBox(ref manifold, (CustomCircleCollider2D)colA, (CustomBoxCollider2D)colB);
            }
            else if (colA.colliderType == ColliderType.Box && colB.colliderType == ColliderType.Circle)
            {
                // Swap the reference to utilize Circle vs Box
                bool collided = CircleVsBox(ref manifold, (CustomCircleCollider2D)colB, (CustomBoxCollider2D)colA);
                if (collided)
                {
                    // Invert normal to point from A to B
                    manifold.normal = -manifold.normal;
                    // Swap contact bodies
                    var tempBody = manifold.bodyA;
                    manifold.bodyA = manifold.bodyB;
                    manifold.bodyB = tempBody;
                    var tempCol = manifold.colliderA;
                    manifold.colliderA = manifold.colliderB;
                    manifold.colliderB = tempCol;
                }
                return collided;
            }
            else if (colA.colliderType == ColliderType.Box && colB.colliderType == ColliderType.Box)
            {
                return BoxVsBox(ref manifold, (CustomBoxCollider2D)colA, (CustomBoxCollider2D)colB);
            }

            return false;
        }

        // 1. Circle vs Circle
        private static bool CircleVsCircle(ref PhysicsManifold manifold, CustomCircleCollider2D circleA, CustomCircleCollider2D circleB)
        {
            Vector2 posA = circleA.GetWorldCenter();
            Vector2 posB = circleB.GetWorldCenter();

            Vector2 dir = posB - posA;
            float distSq = dir.sqrMagnitude;
            float rSum = circleA.radius + circleB.radius;

            if (distSq > rSum * rSum)
            {
                return false;
            }

            float dist = Mathf.Sqrt(distSq);
            manifold.penetration = rSum - dist;

            if (dist == 0f)
            {
                manifold.normal = Vector2.up; // Arbitrary normal
                manifold.contact1 = posA;
            }
            else
            {
                manifold.normal = dir / dist; // Points from A to B
                manifold.contact1 = posA + manifold.normal * (circleA.radius - manifold.penetration * 0.5f);
            }

            manifold.contactCount = 1;
            return true;
        }

        // 2. Circle vs Box
        private static bool CircleVsBox(ref PhysicsManifold manifold, CustomCircleCollider2D circleA, CustomBoxCollider2D boxB)
        {
            Vector2 circlePos = circleA.GetWorldCenter();
            Vector2 boxPos = boxB.RigidBody.Position;
            float boxAngle = boxB.RigidBody.Angle;

            // 1. Transform circle center to Box B local space
            Vector2 relativePos = circlePos - boxPos;
            Vector2 localCircle = PhysicsMath.Rotate(relativePos, -boxAngle) - boxB.offset;

            float hw = boxB.size.x * 0.5f;
            float hh = boxB.size.y * 0.5f;

            // 2. Clamp local position to box half-extents to find closest point on box
            float closestX = Mathf.Clamp(localCircle.x, -hw, hw);
            float closestY = Mathf.Clamp(localCircle.y, -hh, hh);
            Vector2 closestPointLocal = new Vector2(closestX, closestY);

            bool isInside = false;

            // Circle center is inside the box
            if (localCircle == closestPointLocal)
            {
                isInside = true;

                // Find closest face to push circle out
                float dx = hw - Mathf.Abs(localCircle.x);
                float dy = hh - Mathf.Abs(localCircle.y);

                if (dx < dy)
                {
                    closestPointLocal.x = localCircle.x > 0 ? hw : -hw;
                }
                else
                {
                    closestPointLocal.y = localCircle.y > 0 ? hh : -hh;
                }
            }

            Vector2 dirLocal = localCircle - closestPointLocal;
            float distSq = dirLocal.sqrMagnitude;
            float radius = circleA.radius;

            if (!isInside && distSq > radius * radius)
            {
                return false;
            }

            float dist = Mathf.Sqrt(distSq);

            // Calculate Normal and Penetration
            Vector2 normalLocal;
            if (isInside)
            {
                normalLocal = -dirLocal.normalized; // Push outwards from box
                manifold.penetration = radius + dist;
            }
            else
            {
                normalLocal = dirLocal / (dist == 0f ? 1f : dist);
                manifold.penetration = radius - dist;
            }

            // Transform back to world space
            manifold.normal = PhysicsMath.Rotate(normalLocal, boxAngle); // Points from circle to box (A to B)
            manifold.contact1 = boxPos + PhysicsMath.Rotate(closestPointLocal + boxB.offset, boxAngle);
            manifold.contactCount = 1;

            return true;
        }

        // 3. Box vs Box (Separating Axis Theorem with contact clipping)
        private static bool BoxVsBox(ref PhysicsManifold manifold, CustomBoxCollider2D boxA, CustomBoxCollider2D boxB)
        {
            Vector2 posA = boxA.RigidBody.Position;
            Vector2 posB = boxB.RigidBody.Position;
            float angleA = boxA.RigidBody.Angle;
            float angleB = boxB.RigidBody.Angle;

            // Get local axes (axes of projection)
            Vector2 axisAX, axisAY;
            boxA.GetAxes(angleA, out axisAX, out axisAY);

            Vector2 axisBX, axisBY;
            boxB.GetAxes(angleB, out axisBX, out axisBY);

            // Get world vertices
            BoxVertices vertsA = boxA.GetVertices(posA, angleA);
            BoxVertices vertsB = boxB.GetVertices(posB, angleB);

            // Set shared test axes buffer (prevents GC heap allocation)
            testAxes[0] = axisAX;
            testAxes[1] = axisAY;
            testAxes[2] = axisBX;
            testAxes[3] = axisBY;

            float minPenetration = float.MaxValue;
            int bestAxisIndex = -1;

            for (int i = 0; i < 4; i++)
            {
                Vector2 axis = testAxes[i];
                float overlap = GetAxisOverlap(vertsA, vertsB, axis);

                if (overlap <= 0f)
                {
                    return false; // Found separating axis
                }

                if (overlap < minPenetration)
                {
                    minPenetration = overlap;
                    bestAxisIndex = i;
                }
            }

            // We have a collision!
            Vector2 collisionNormal = testAxes[bestAxisIndex];

            // Ensure normal points from A to B
            Vector2 centerA = (vertsA.v0 + vertsA.v1 + vertsA.v2 + vertsA.v3) * 0.25f;
            Vector2 centerB = (vertsB.v0 + vertsB.v1 + vertsB.v2 + vertsB.v3) * 0.25f;
            if (Vector2.Dot(centerB - centerA, collisionNormal) < 0f)
            {
                collisionNormal = -collisionNormal;
            }

            manifold.normal = collisionNormal;
            manifold.penetration = minPenetration;

            // --- Contact Generation (Clipping) ---
            bool aIsRef = bestAxisIndex < 2;
            CustomBoxCollider2D refBox = aIsRef ? boxA : boxB;
            CustomBoxCollider2D incBox = aIsRef ? boxB : boxA;

            BoxVertices refVerts = aIsRef ? vertsA : vertsB;
            BoxVertices incVerts = aIsRef ? vertsB : vertsA;

            Vector2 refNormal = collisionNormal;
            if (!aIsRef) refNormal = -refNormal; // Reference normal pointing out of Ref box

            // 1. Find Incident Edge (edge of incBox most opposite to refNormal)
            int incEdgeIndex = FindIncidentEdge(incVerts, refNormal);
            Vector2 incP1 = incVerts[incEdgeIndex];
            Vector2 incP2 = incVerts[(incEdgeIndex + 1) % 4];

            // 2. Find Reference Edge (edge of refBox most aligned with refNormal)
            int refEdgeIndex = FindReferenceEdge(refVerts, refNormal);
            Vector2 refP1 = refVerts[refEdgeIndex];
            Vector2 refP2 = refVerts[(refEdgeIndex + 1) % 4];

            // Reference edge direction and side plane normals
            Vector2 refEdgeDir = (refP2 - refP1).normalized;
            
            // Side planes offsets
            float offset1 = -Vector2.Dot(refEdgeDir, refP1);
            float offset2 = Vector2.Dot(refEdgeDir, refP2);

            // Clip incident edge against side plane 1 (starts at refP1, pointing along -refEdgeDir)
            Vector2 clipP1, clipP2;
            int count = ClipSegment(-refEdgeDir, offset1, incP1, incP2, out clipP1, out clipP2);
            if (count < 2) return false;

            // Clip against side plane 2 (starts at refP2, pointing along refEdgeDir)
            Vector2 finalP1, finalP2;
            count = ClipSegment(refEdgeDir, offset2, clipP1, clipP2, out finalP1, out finalP2);
            if (count < 2) return false;

            // 3. Keep only points that are behind the Reference Face (into the Ref Box)
            // Reference face offset
            float refOffset = Vector2.Dot(refNormal, refP1);

            int contactsCount = 0;
            
            float depth1 = Vector2.Dot(refNormal, finalP1) - refOffset;
            if (depth1 <= 0.001f) // Point is behind reference face (remember depth1 is distance along outward normal, so negative/zero means inside box)
            {
                manifold.contact1 = finalP1;
                manifold.penetration = -depth1; // Positive penetration depth
                contactsCount++;
            }

            float depth2 = Vector2.Dot(refNormal, finalP2) - refOffset;
            if (depth2 <= 0.001f)
            {
                Vector2 contactPos = finalP2;
                if (contactsCount == 0)
                {
                    manifold.contact1 = contactPos;
                    manifold.penetration = -depth2;
                }
                else
                {
                    manifold.contact2 = contactPos;
                    // Average the penetration depth or keep maximum
                    manifold.penetration = Mathf.Max(manifold.penetration, -depth2);
                }
                contactsCount++;
            }

            manifold.contactCount = contactsCount;
            return contactsCount > 0;
        }

        // Project box vertices on axis and return the overlap amount
        private static float GetAxisOverlap(BoxVertices a, BoxVertices b, Vector2 axis)
        {
            float minA = float.MaxValue, maxA = float.MinValue;
            float minB = float.MaxValue, maxB = float.MinValue;

            for (int i = 0; i < 4; i++)
            {
                float projA = Vector2.Dot(a[i], axis);
                if (projA < minA) minA = projA;
                if (projA > maxA) maxA = projA;

                float projB = Vector2.Dot(b[i], axis);
                if (projB < minB) minB = projB;
                if (projB > maxB) maxB = projB;
            }

            if (maxA < minB || maxB < minA)
            {
                return 0f; // Separation
            }

            return Mathf.Min(maxA, maxB) - Mathf.Max(minA, minB);
        }

        // Find the incident box edge most opposite to the reference normal
        private static int FindIncidentEdge(BoxVertices verts, Vector2 refNormal)
        {
            float minDot = float.MaxValue;
            int bestEdge = -1;

            for (int i = 0; i < 4; i++)
            {
                Vector2 p1 = verts[i];
                Vector2 p2 = verts[(i + 1) % 4];
                
                // Edge normal pointing outwards
                Vector2 edgeDir = p2 - p1;
                Vector2 edgeNormal = new Vector2(-edgeDir.y, edgeDir.x).normalized;

                float dot = Vector2.Dot(edgeNormal, refNormal);
                if (dot < minDot)
                {
                    minDot = dot;
                    bestEdge = i;
                }
            }

            return bestEdge;
        }

        // Find reference box edge most facing the collision normal
        private static int FindReferenceEdge(BoxVertices verts, Vector2 refNormal)
        {
            float maxDot = float.MinValue;
            int bestEdge = -1;

            for (int i = 0; i < 4; i++)
            {
                Vector2 p1 = verts[i];
                Vector2 p2 = verts[(i + 1) % 4];

                Vector2 edgeDir = p2 - p1;
                Vector2 edgeNormal = new Vector2(-edgeDir.y, edgeDir.x).normalized;

                float dot = Vector2.Dot(edgeNormal, refNormal);
                if (dot > maxDot)
                {
                    maxDot = dot;
                    bestEdge = i;
                }
            }

            return bestEdge;
        }

        // Clip segment [p1, p2] against a plane defined by its normal and distance offset (dot(x, n) + c = 0)
        // Returns the number of clipped points remaining (can be 0, 1, or 2)
        private static int ClipSegment(Vector2 n, float c, Vector2 p1, Vector2 p2, out Vector2 out1, out Vector2 out2)
        {
            out1 = p1;
            out2 = p2;
            int count = 0;

            float d1 = Vector2.Dot(n, p1) + c;
            float d2 = Vector2.Dot(n, p2) + c;

            // If points are behind the plane (in the valid side), keep them
            if (d1 >= 0f)
            {
                out1 = p1;
                count++;
            }
            if (d2 >= 0f)
            {
                if (count == 0) out1 = p2;
                else out2 = p2;
                count++;
            }

            // If points are on opposite sides, clip them
            if (d1 * d2 < 0f)
            {
                float t = d1 / (d1 - d2);
                Vector2 intersect = p1 + t * (p2 - p1);
                
                if (count == 0)
                {
                    out1 = intersect;
                    count++;
                }
                else if (count == 1)
                {
                    out2 = intersect;
                    count++;
                }
            }

            return count;
        }
    }
}
