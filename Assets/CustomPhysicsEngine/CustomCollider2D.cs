using UnityEngine;

namespace CustomPhysics
{
    public enum ColliderType
    {
        Circle,
        Box
    }

    [RequireComponent(typeof(CustomRigidBody2D))]
    public abstract class CustomCollider2D : MonoBehaviour
    {
        public ColliderType colliderType;
        
        [Header("Material Properties")]
        [Range(0f, 1f)] public float restitution = 0.4f; // Bounciness
        [Range(0f, 1f)] public float staticFriction = 0.6f;
        [Range(0f, 1f)] public float dynamicFriction = 0.4f;

        public Vector2 offset = Vector2.zero;

        protected CustomRigidBody2D rigidBody;
        public CustomRigidBody2D RigidBody => rigidBody;

        protected virtual void Awake()
        {
            rigidBody = GetComponent<CustomRigidBody2D>();
        }

        protected virtual void Start()
        {
            if (rigidBody != null)
            {
                rigidBody.InitializeInertia();
            }
        }

        public abstract float CalculateMomentOfInertia(float mass);
        public abstract AABB GetAABB(Vector2 bodyPosition, float bodyAngle);
    }

    [System.Serializable]
    public struct AABB
    {
        public Vector2 min;
        public Vector2 max;

        public AABB(Vector2 min, Vector2 max)
        {
            this.min = min;
            this.max = max;
        }

        public bool Overlaps(AABB other)
        {
            if (max.x < other.min.x || min.x > other.max.x) return false;
            if (max.y < other.min.y || min.y > other.max.y) return false;
            return true;
        }
    }
}
