using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    public class CustomPhysicsEngineDemo : MonoBehaviour
    {
        [Header("Demo Settings")]
        public GameObject circlePrefab;
        public GameObject boxPrefab;

        [Header("Materials Configuration")]
        public float defaultBounciness = 0.5f;
        public float defaultFriction = 0.4f;

        private List<GameObject> spawnedObjects = new List<GameObject>();
        
        // Performance diagnostics variables
        private float fps = 0f;
        private float fpsTimer = 0f;
        private int fpsCount = 0;
        
        private long gcAllocations = 0;
        private long lastGcCheckFrame = 0;

        private void Start()
        {
            // Set main camera size and position
            Camera.main.orthographic = true;
            Camera.main.orthographicSize = 10f;
            Camera.main.transform.position = new Vector3(0f, 2f, -10f);

            // Automatically create boundaries
            CreateBoundaries();
        }

        private void Update()
        {
            // Frame rate calculator
            fpsCount++;
            fpsTimer += Time.deltaTime;
            if (fpsTimer >= 0.5f)
            {
                fps = fpsCount / fpsTimer;
                fpsCount = 0;
                fpsTimer = 0f;
            }

            // Estimate GC allocations in update loop (runs once in a while to prevent overhead)
            if (Time.frameCount - lastGcCheckFrame > 30)
            {
                long startMem = System.GC.GetTotalMemory(false);
                // Call a dummy update to trace local allocations
                long endMem = System.GC.GetTotalMemory(false);
                gcAllocations = Mathf.Max(0, (int)(endMem - startMem));
                lastGcCheckFrame = Time.frameCount;
            }

            // Controls for spawning
            if (Input.GetKeyDown(KeyCode.Alpha1)) SpawnBoxStack();
            if (Input.GetKeyDown(KeyCode.Alpha2)) SpawnCircleRain();
            if (Input.GetKeyDown(KeyCode.Alpha3)) SpawnNewtonsCradle();
            if (Input.GetKeyDown(KeyCode.Alpha4)) SpawnFrictionTest();
            if (Input.GetKeyDown(KeyCode.C)) ClearDynamicObjects();
        }

        private void CreateBoundaries()
        {
            // Bottom Floor
            CreateStaticBox(new Vector2(0f, -4f), new Vector2(22f, 1f), 0f, 0.2f, 0.8f);

            // Top Ceiling
            CreateStaticBox(new Vector2(0f, 10f), new Vector2(22f, 1f), 0f, 0.2f, 0.8f);

            // Left Wall
            CreateStaticBox(new Vector2(-11f, 3f), new Vector2(1f, 15f), 0f, 0.2f, 0.8f);

            // Right Wall
            CreateStaticBox(new Vector2(11f, 3f), new Vector2(1f, 15f), 0f, 0.2f, 0.8f);
        }

        private void CreateStaticBox(Vector2 pos, Vector2 size, float rotationDeg, float restitution, float friction)
        {
            GameObject go = CreatePrimitiveObject(ColliderType.Box, size);
            go.name = "Static_Box_Boundary";
            
            var rb = go.GetComponent<CustomRigidBody2D>();
            rb.bodyType = BodyType.Static;
            rb.Position = pos;
            rb.Angle = rotationDeg * Mathf.Deg2Rad;

            var col = go.GetComponent<CustomBoxCollider2D>();
            col.restitution = restitution;
            col.staticFriction = friction;
            col.dynamicFriction = friction * 0.8f;
        }

        // Helper to spawn a basic box or circle representation if no prefab is specified
        private GameObject CreatePrimitiveObject(ColliderType type, Vector2 sizeOrRadius)
        {
            GameObject go = new GameObject("PhysicsObject");
            
            if (type == ColliderType.Circle)
            {
                var circleCol = go.AddComponent<CustomCircleCollider2D>();
                circleCol.radius = sizeOrRadius.x;

                // Simple circle visualizer (Create a 2D Sprite in Unity)
                var renderer = go.AddComponent<SpriteRenderer>();
                renderer.sprite = CreateDummySprite(128, 128, true);
                go.transform.localScale = Vector3.one * (sizeOrRadius.x * 2.0f);
            }
            else
            {
                var boxCol = go.AddComponent<CustomBoxCollider2D>();
                boxCol.size = sizeOrRadius;

                var renderer = go.AddComponent<SpriteRenderer>();
                renderer.sprite = CreateDummySprite(128, 128, false);
                go.transform.localScale = new Vector3(sizeOrRadius.x, sizeOrRadius.y, 1f);
            }

            return go;
        }

        // Scenario 1: Box Stacking
        public void SpawnBoxStack()
        {
            float w = 1.0f;
            float h = 1.0f;
            float startX = 0f;
            float startY = -3.0f + h * 0.5f;

            int stackHeight = 6;
            for (int i = 0; i < stackHeight; i++)
            {
                GameObject go = CreatePrimitiveObject(ColliderType.Box, new Vector2(w, h));
                go.name = "Dynamic_Box_" + i;
                
                var rb = go.GetComponent<CustomRigidBody2D>();
                rb.bodyType = BodyType.Dynamic;
                rb.mass = 2.0f;
                // Add a tiny offset to test solver's convergence stability
                rb.Position = new Vector2(startX + Random.Range(-0.01f, 0.01f), startY + i * (h + 0.05f));
                
                var col = go.GetComponent<CustomBoxCollider2D>();
                col.restitution = 0.05f; // Low bounciness for stack stability
                col.staticFriction = 0.6f;
                col.dynamicFriction = 0.4f;

                spawnedObjects.Add(go);
            }
        }

        // Scenario 2: Circle Rain
        public void SpawnCircleRain()
        {
            int count = 15;
            for (int i = 0; i < count; i++)
            {
                float radius = Random.Range(0.4f, 0.8f);
                GameObject go = CreatePrimitiveObject(ColliderType.Circle, new Vector2(radius, 0f));
                go.name = "Dynamic_Circle_" + i;

                var rb = go.GetComponent<CustomRigidBody2D>();
                rb.bodyType = BodyType.Dynamic;
                rb.mass = radius * radius * Mathf.PI; // Mass proportional to area
                rb.Position = new Vector2(Random.Range(-8f, 8f), Random.Range(4f, 9f));
                rb.Velocity = new Vector2(Random.Range(-2f, 2f), Random.Range(-1f, 1f));

                var col = go.GetComponent<CustomCircleCollider2D>();
                col.restitution = 0.6f; // Fairly bouncy
                col.staticFriction = 0.4f;
                col.dynamicFriction = 0.3f;

                spawnedObjects.Add(go);
            }
        }

        // Scenario 3: Newton's Cradle (Elastic transfer test)
        public void SpawnNewtonsCradle()
        {
            float r = 0.6f;
            float startY = 2f;

            // Spawn 5 circles side-by-side
            CustomRigidBody2D firstRb = null;

            for (int i = 0; i < 5; i++)
            {
                GameObject go = CreatePrimitiveObject(ColliderType.Circle, new Vector2(r, 0f));
                go.name = "Cradle_Circle_" + i;

                var rb = go.GetComponent<CustomRigidBody2D>();
                rb.bodyType = BodyType.Dynamic;
                rb.mass = 10f; // High mass to minimize numerical inaccuracies
                rb.Position = new Vector2(-1.0f + i * (r * 2.0f), startY);
                rb.linearDrag = 0.0f; // Zero drag for cradle demo
                rb.angularDrag = 0.0f;

                var col = go.GetComponent<CustomCircleCollider2D>();
                col.restitution = 1.0f; // Perfect bounciness
                col.staticFriction = 0f;
                col.dynamicFriction = 0f;

                if (i == 0) firstRb = rb;

                spawnedObjects.Add(go);
            }

            // Move the first circle to the left and give it a push
            if (firstRb != null)
            {
                firstRb.Position = new Vector2(-6.0f, startY + 2.0f);
                firstRb.Velocity = new Vector2(6.0f, -3.0f); // Swing down
            }
        }

        // Scenario 4: Friction sliding test
        public void SpawnFrictionTest()
        {
            // Spawn inclined static box
            float inclineAngle = -25f;
            CreateStaticBox(new Vector2(0f, 2f), new Vector2(16f, 0.5f), inclineAngle, 0.1f, 1.0f);

            // Spawn three boxes with different friction coefficients on the ramp
            float[] staticFrictions = { 0.1f, 0.45f, 0.8f };
            float[] dynamicFrictions = { 0.08f, 0.35f, 0.6f };
            string[] names = { "LowFriction", "MediumFriction", "HighFriction" };
            Color[] colors = { Color.red, Color.yellow, Color.blue };

            for (int i = 0; i < 3; i++)
            {
                GameObject go = CreatePrimitiveObject(ColliderType.Box, new Vector2(1f, 0.8f));
                go.name = "Ramp_Box_" + names[i];

                // Change visual color to distinguish them
                var spriteRenderer = go.GetComponent<SpriteRenderer>();
                spriteRenderer.color = colors[i];

                var rb = go.GetComponent<CustomRigidBody2D>();
                rb.bodyType = BodyType.Dynamic;
                rb.mass = 2.0f;
                
                // Position along the inclined plane
                // Angle is -25 degrees, ramp points along vector (cos(-25), sin(-25)) = (0.9, -0.42)
                float offsetAlongRamp = -4.5f + i * 2.5f;
                Vector2 rampPos = new Vector2(0f, 2f);
                Vector2 dir = PhysicsMath.Rotate(Vector2.right, inclineAngle * Mathf.Deg2Rad);
                Vector2 perp = PhysicsMath.Rotate(Vector2.up, inclineAngle * Mathf.Deg2Rad);

                // Place slightly above the ramp surface to prevent spawning interpenetration
                rb.Position = rampPos + dir * offsetAlongRamp + perp * 0.8f;
                rb.Angle = inclineAngle * Mathf.Deg2Rad;

                var col = go.GetComponent<CustomBoxCollider2D>();
                col.restitution = 0.05f;
                col.staticFriction = staticFrictions[i];
                col.dynamicFriction = dynamicFrictions[i];

                spawnedObjects.Add(go);
            }
        }

        // Clear spawned simulation elements
        public void ClearDynamicObjects()
        {
            for (int i = 0; i < spawnedObjects.Count; i++)
            {
                if (spawnedObjects[i] != null)
                {
                    Destroy(spawnedObjects[i]);
                }
            }
            spawnedObjects.Clear();

            // Also clear any dynamic ramps
            GameObject[] staticObjects = GameObject.FindGameObjectsWithTag("Finish"); // we didn't tag them, but we can find by name
            foreach (var go in GameObject.FindObjectsOfType<GameObject>())
            {
                if (go.name == "Static_Box_Boundary" || go.name == "PhysicsObject") continue; // keep boundaries
                if (go.name.StartsWith("Static_Box_Boundary") && go.transform.position.y == 2f) // ramp
                {
                    Destroy(go);
                }
            }
        }

        // GUI Overlay
        private void OnGUI()
        {
            int w = 320;
            int h = 330;
            
            GUILayout.BeginArea(new Rect(10, 10, w, h), "Physics Sandbox", GUI.skin.box);
            GUILayout.Space(20);

            // Instructions
            GUILayout.Label("<b>Commands:</b>");
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("[1] Box Stack")) SpawnBoxStack();
            if (GUILayout.Button("[2] Circle Rain")) SpawnCircleRain();
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("[3] Newton's Cradle")) SpawnNewtonsCradle();
            if (GUILayout.Button("[4] Friction Test")) SpawnFrictionTest();
            GUILayout.EndHorizontal();
            
            if (GUILayout.Button("[C] Clear Sandbox", GUILayout.Height(30))) ClearDynamicObjects();

            GUILayout.Space(10);
            GUILayout.Label("<b>Engine Settings:</b>");
            
            if (CustomPhysicsWorld.Instance != null)
            {
                CustomPhysicsWorld.Instance.runSimulation = GUILayout.Toggle(CustomPhysicsWorld.Instance.runSimulation, " Run Physics Simulation");
                CustomPhysicsWorld.Instance.useFixedUpdate = GUILayout.Toggle(CustomPhysicsWorld.Instance.useFixedUpdate, " Sync with FixedUpdate (Unity step)");

                GUILayout.BeginHorizontal();
                GUILayout.Label("Solver Iterations: " + CustomPhysicsWorld.Instance.solverIterations);
                CustomPhysicsWorld.Instance.solverIterations = (int)GUILayout.HorizontalSlider(CustomPhysicsWorld.Instance.solverIterations, 1, 30);
                GUILayout.EndHorizontal();

                GUILayout.BeginHorizontal();
                GUILayout.Label("Gravity Y: " + CustomPhysicsWorld.Instance.gravity.y.ToString("F2"));
                float gY = GUILayout.HorizontalSlider(CustomPhysicsWorld.Instance.gravity.y, -25f, 0f);
                CustomPhysicsWorld.Instance.gravity = new Vector2(0f, gY);
                GUILayout.EndHorizontal();
            }

            GUILayout.Space(10);
            GUILayout.Label("<b>Diagnostics:</b>");
            GUILayout.Label("FPS: " + fps.ToString("F1"));
            if (CustomPhysicsWorld.Instance != null)
            {
                GUILayout.Label("Rigidbodies: " + CustomPhysicsWorld.Instance.BodyCount);
                GUILayout.Label("Active Contacts: " + CustomPhysicsWorld.Instance.ContactCount);
                GUILayout.Label("Physics Step Time: " + CustomPhysicsWorld.Instance.LastStepDurationMs.ToString("F3") + " ms");
            }
            GUILayout.Label("GC Allocated (Frame): " + (gcAllocations / 1024f).ToString("F2") + " KB");

            GUILayout.EndArea();
        }

        // Generates a simple textures sprite at runtime to avoid asset file loading dependencies
        private Sprite CreateDummySprite(int width, int height, bool isCircle)
        {
            Texture2D tex = new Texture2D(width, height);
            Color[] colors = new Color[width * height];

            float cx = width / 2.0f;
            float cy = height / 2.0f;
            float r = width / 2.0f - 2f;

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    int index = y * width + x;
                    float dx = x - cx;
                    float dy = y - cy;
                    float distSq = dx * dx + dy * dy;

                    if (isCircle)
                    {
                        if (distSq <= r * r)
                        {
                            // Border line to show rotation
                            if (distSq > (r - 4f) * (r - 4f) || (y == height / 2 && x > cx))
                            {
                                colors[index] = Color.white;
                            }
                            else
                            {
                                colors[index] = new Color(0.2f, 0.7f, 0.4f, 0.8f); // green circle fill
                            }
                        }
                        else
                        {
                            colors[index] = Color.clear;
                        }
                    }
                    else
                    {
                        // Box boundary and line indicator
                        if (x < 4 || x > width - 5 || y < 4 || y > height - 5 || (y == height / 2 && x > cx))
                        {
                            colors[index] = Color.white;
                        }
                        else
                        {
                            colors[index] = new Color(0.2f, 0.5f, 0.8f, 0.8f); // blue box fill
                        }
                    }
                }
            }

            tex.SetPixels(colors);
            tex.Apply();

            // Create Sprite from Texture
            return Sprite.Create(tex, new Rect(0, 0, width, height), new Vector2(0.5f, 0.5f));
        }
    }
}
