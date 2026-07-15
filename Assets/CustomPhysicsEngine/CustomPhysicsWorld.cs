using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    [DefaultExecutionOrder(-100)] // Run before other game scripts
    public class CustomPhysicsWorld : MonoBehaviour
    {
        public static CustomPhysicsWorld Instance { get; private set; }

        [Header("Global Settings")]
        public Vector2 gravity = new Vector2(0f, -9.81f);
        [Range(1, 30)] public int solverIterations = 10;
        public float gridCellSize = 2.0f;

        [Header("Simulation Timing")]
        public bool runSimulation = true;
        public bool useFixedUpdate = true;
        [Range(0.001f, 0.1f)] public float manualTimeStep = 0.02f;

        // Active rigidbodies in the simulation
        private List<CustomRigidBody2D> bodies = new List<CustomRigidBody2D>();
        private List<CustomCollider2D> colliders = new List<CustomCollider2D>();

        // Reusable lists to prevent runtime allocations
        private List<ColliderPair> potentialPairs = new List<ColliderPair>(2000);
        private List<PhysicsManifold> activeManifolds = new List<PhysicsManifold>(1000);

        private SpatialHashGrid2D broadPhaseGrid;
        private int frameCount = 0;

        // Diagnostics
        public int BodyCount => bodies.Count;
        public int ColliderCount => colliders.Count;
        public int ContactCount => activeManifolds.Count;
        public float LastStepDurationMs { get; private set; }

        private void Awake()
        {
            if (Instance != null && Instance != this)
            {
                Destroy(gameObject);
                return;
            }
            Instance = this;

            broadPhaseGrid = new SpatialHashGrid2D(gridCellSize, 2053, 1000);
        }

        public void RegisterBody(CustomRigidBody2D body)
        {
            if (!bodies.Contains(body))
            {
                bodies.Add(body);
                
                CustomCollider2D col = body.GetComponent<CustomCollider2D>();
                if (col != null && !colliders.Contains(col))
                {
                    colliders.Add(col);
                }
            }
        }

        public void UnregisterBody(CustomRigidBody2D body)
        {
            bodies.Remove(body);
            CustomCollider2D col = body.GetComponent<CustomCollider2D>();
            if (col != null)
            {
                colliders.Remove(col);
            }
        }

        private void FixedUpdate()
        {
            if (runSimulation && useFixedUpdate)
            {
                Step(Time.fixedDeltaTime);
            }
        }

        private void Update()
        {
            if (runSimulation && !useFixedUpdate)
            {
                Step(manualTimeStep);
            }
        }

        // The core physics loop step
        public void Step(float dt)
        {
            if (dt <= 0f) return;

            float startTime = Time.realtimeSinceStartup;
            frameCount++;

            // 1. Clear accumulators and apply forces (gravity, etc.)
            for (int i = 0; i < bodies.Count; i++)
            {
                bodies[i].IntegrateVelocity(gravity, dt);
            }

            // 2. Broad-phase Collision Detection
            potentialPairs.Clear();
            broadPhaseGrid.GeneratePairs(colliders, potentialPairs, frameCount);

            // 3. Narrow-phase Collision Detection
            activeManifolds.Clear();
            for (int i = 0; i < potentialPairs.Count; i++)
            {
                ColliderPair pair = potentialPairs[i];
                
                // Initialize manifold (zero-GC since struct)
                PhysicsManifold manifold = new PhysicsManifold(pair.colliderA, pair.colliderB);
                
                if (PhysicsCollision.DetectCollision(ref manifold))
                {
                    activeManifolds.Add(manifold);
                }
            }

            // 4. Constraint Solving
            if (activeManifolds.Count > 0)
            {
                PhysicsSolver.PreSolve(activeManifolds, dt);
                PhysicsSolver.Solve(activeManifolds, solverIterations);
            }

            // 5. Integrate positions and clear forces
            for (int i = 0; i < bodies.Count; i++)
            {
                bodies[i].IntegratePosition(dt);
                bodies[i].ClearForces();
            }

            LastStepDurationMs = (Time.realtimeSinceStartup - startTime) * 1000.0f;
        }

        // Exposed for gizmos visualization
        public List<PhysicsManifold> GetActiveManifolds() => activeManifolds;
        public List<CustomCollider2D> GetColliders() => colliders;
        public float GetCellSize() => gridCellSize;
    }
}
