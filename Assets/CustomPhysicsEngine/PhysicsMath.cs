using UnityEngine;

namespace CustomPhysics
{
    public static class PhysicsMath
    {
        // Rotate vector by angle in radians
        public static Vector2 Rotate(Vector2 v, float radians)
        {
            float cos = Mathf.Cos(radians);
            float sin = Mathf.Sin(radians);
            return new Vector2(
                v.x * cos - v.y * sin,
                v.x * sin + v.y * cos
            );
        }

        // Cross product of two 2D vectors (returns scalar z-component)
        public static float Cross(Vector2 a, Vector2 b)
        {
            return a.x * b.y - a.y * b.x;
        }

        // Cross product of a 2D vector and a scalar (returns perpendicular vector)
        // w x r = [-w * r.y, w * r.x]
        public static Vector2 Cross(float w, Vector2 r)
        {
            return new Vector2(-w * r.y, w * r.x);
        }

        // Cross product of a scalar and a 2D vector (returns perpendicular vector)
        // r x w = [w * r.y, -w * r.x]
        public static Vector2 Cross(Vector2 r, float w)
        {
            return new Vector2(w * r.y, -w * r.x);
        }

        // Returns absolute vector
        public static Vector2 Abs(Vector2 v)
        {
            return new Vector2(Mathf.Abs(v.x), Mathf.Abs(v.y));
        }

        // Closest point on a line segment to a point
        public static Vector2 ClosestPointOnSegment(Vector2 p, Vector2 a, Vector2 b)
        {
            Vector2 ab = b - a;
            Vector2 ap = p - a;

            float t = Vector2.Dot(ap, ab) / Vector2.Dot(ab, ab);
            t = Mathf.Clamp01(t);

            return a + t * ab;
        }
    }
}
