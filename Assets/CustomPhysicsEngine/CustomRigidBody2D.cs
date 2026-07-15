using UnityEngine;

namespace CustomPhysics
{
    public enum BodyType
    {
        Static,
        Kinematic,
        Dynamic
    }

    [DisallowMultipleComponent]
    public class CustomRigidBody2D : MonoBehaviour
    {
        [Header("Body Properties")]
        public BodyType bodyType = BodyType.Dynamic;
        [Min(0.0001f)] public float mass = 1.0f;
        public float gravityScale = 1.0f;
        [Range(0f, 1f)] public float linearDrag = 0.05f;
        [Range(0f, 1f)] public float angularDrag = 0.05f;

        [Header("State (Read Only / Debug)")]
        [SerializeField] private Vector2 velocity;
        [SerializeField] private float angularVelocity; // Radians per second
        [SerializeField] private float angle; // Radians

        // Forces accumulator
        private Vector2 forceAccumulator;
        private float torqueAccumulator;

        // Position cache
        private Vector2 position;

        // Properties for internal math
        public Vector2 Position
        {
            get => position;
            set
            {
                position = value;
                transform.position = new Vector3(position.x, position.y, transform.position.z);
            }
        }

        public float Angle
        {
            get => angle;
            set
            {
                angle = value;
                transform.rotation = Quaternion.Euler(0, 0, angle * Mathf.Rad2Deg);
            }
        }

        public Vector2 Velocity
        {
            get => bodyType == BodyType.Static ? Vector2.zero : velocity;
            set => velocity = bodyType == BodyType.Static ? Vector2.zero : value;
        }

        public float AngularVelocity
        {
            get => bodyType == BodyType.Static ? 0f : angularVelocity;
            set => angularVelocity = bodyType == BodyType.Static ? 0f : value;
        }

        public float InverseMass => bodyType == BodyType.Dynamic ? 1.0f / mass : 0.0f;
        
        private float momentOfInertia = 1.0f;
        public float MomentOfInertia
        {
            get => momentOfInertia;
            set => momentOfInertia = value;
        }

        public float InverseInertia => (bodyType == BodyType.Dynamic && momentOfInertia > 0) ? 1.0f / momentOfInertia : 0.0f;

        private CustomCollider2D bodyCollider;
        public CustomCollider2D Collider => bodyCollider;

        private void Awake()
        {
            position = transform.position;
            angle = transform.rotation.eulerAngles.z * Mathf.Deg2Rad;
            bodyCollider = GetComponent<CustomCollider2D>();
        }

        private void Start()
        {
            if (CustomPhysicsWorld.Instance != null)
            {
                CustomPhysicsWorld.Instance.RegisterBody(this);
            }
            InitializeInertia();
        }

        private void OnEnable()
        {
            if (CustomPhysicsWorld.Instance != null)
            {
                CustomPhysicsWorld.Instance.RegisterBody(this);
            }
        }

        private void OnDisable()
        {
            if (CustomPhysicsWorld.Instance != null)
            {
                CustomPhysicsWorld.Instance.UnregisterBody(this);
            }
        }

        public void InitializeInertia()
        {
            if (bodyCollider != null)
            {
                momentOfInertia = bodyCollider.CalculateMomentOfInertia(mass);
            }
            else
            {
                momentOfInertia = 1.0f; // Default fallback
            }
        }

        public void ApplyForce(Vector2 force)
        {
            if (bodyType != BodyType.Dynamic) return;
            forceAccumulator += force;
        }

        public void ApplyForceAtPoint(Vector2 force, Vector2 worldPoint)
        {
            if (bodyType != BodyType.Dynamic) return;
            forceAccumulator += force;
            Vector2 offset = worldPoint - position;
            // 2D Cross Product: r x F = r.x * F.y - r.y * F.x
            torqueAccumulator += (offset.x * force.y - offset.y * force.x);
        }

        public void ApplyTorque(float torque)
        {
            if (bodyType != BodyType.Dynamic) return;
            torqueAccumulator += torque;
        }

        public void ClearForces()
        {
            forceAccumulator = Vector2.zero;
            torqueAccumulator = 0f;
        }

        // Integrate Velocities (Symplectic Euler - Step 1)
        public void IntegrateVelocity(Vector2 gravity, float dt)
        {
            if (bodyType != BodyType.Dynamic) return;

            // Apply gravity
            Vector2 acceleration = gravity * gravityScale + forceAccumulator * InverseMass;
            velocity += acceleration * dt;

            // Apply angular acceleration
            float angularAcc = torqueAccumulator * InverseInertia;
            angularVelocity += angularAcc * dt;

            // Apply drag/damping
            velocity *= Mathf.Clamp01(1.0f - linearDrag * dt);
            angularVelocity *= Mathf.Clamp01(1.0f - angularDrag * dt);
        }

        // Integrate Positions (Symplectic Euler - Step 2)
        public void IntegratePosition(float dt)
        {
            if (bodyType == BodyType.Static) return;

            position += velocity * dt;
            angle += angularVelocity * dt;

            // Sync with Unity Transform
            transform.position = new Vector3(position.x, position.y, transform.position.z);
            transform.rotation = Quaternion.Euler(0, 0, angle * Mathf.Rad2Deg);
        }

        private void OnValidate()
        {
            if (mass <= 0) mass = 0.0001f;
        }
    }
}
