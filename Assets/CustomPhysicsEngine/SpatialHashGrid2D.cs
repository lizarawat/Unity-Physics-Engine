using System.Collections.Generic;
using UnityEngine;

namespace CustomPhysics
{
    public struct ColliderPair
    {
        public CustomCollider2D colliderA;
        public CustomCollider2D colliderB;

        public ColliderPair(CustomCollider2D a, CustomCollider2D b)
        {
            colliderA = a;
            colliderB = b;
        }
    }

    public class SpatialHashGrid2D
    {
        private float cellSize;
        private int hashSize;

        // Pointer-free linked list structure for cells
        private int[] heads;
        private int[] next;
        private int[] colliderIndices;
        private int entryCount;
        private int maxEntries;

        // Duplicate pair prevention table using frame stamps
        // Using flat array to represent 2D table to avoid multi-dimensional array overhead
        private int[] pairFrameStamps;
        private int maxCollidersCached;

        public SpatialHashGrid2D(float cellSize = 2.0f, int hashSize = 2053, int maxColliders = 1000)
        {
            this.cellSize = cellSize;
            this.hashSize = hashSize;
            this.maxCollidersCached = maxColliders;

            heads = new int[hashSize];
            
            // Assume an average of 4 cells covered per collider
            maxEntries = maxColliders * 4;
            next = new int[maxEntries];
            colliderIndices = new int[maxEntries];

            pairFrameStamps = new int[maxColliders * maxColliders];
            
            ResetGrid();
        }

        public void ResizeIfNecessary(int newMaxColliders)
        {
            if (newMaxColliders > maxCollidersCached)
            {
                maxCollidersCached = newMaxColliders * 2; // double size
                maxEntries = maxCollidersCached * 4;
                
                next = new int[maxEntries];
                colliderIndices = new int[maxEntries];
                pairFrameStamps = new int[maxCollidersCached * maxCollidersCached];
            }
        }

        private void ResetGrid()
        {
            System.Array.Fill(heads, -1);
            entryCount = 0;
        }

        // Hashes cell coordinates into a bucket index
        private int GetHash(int cx, int cy)
        {
            unchecked
            {
                // Large prime numbers for spatial hashing
                int hash = (cx * 73856093) ^ (cy * 19349663);
                int bucket = hash % hashSize;
                if (bucket < 0) bucket += hashSize;
                return bucket;
            }
        }

        // Insert a collider into all cells its AABB overlaps
        public void Insert(CustomCollider2D collider, int index, AABB aabb)
        {
            // Convert AABB min/max to cell indices
            int minX = Mathf.FloorToInt(aabb.min.x / cellSize);
            int maxX = Mathf.FloorToInt(aabb.max.x / cellSize);
            int minY = Mathf.FloorToInt(aabb.min.y / cellSize);
            int maxY = Mathf.FloorToInt(aabb.max.y / cellSize);

            for (int x = minX; x <= maxX; x++)
            {
                for (int y = minY; y <= maxY; y++)
                {
                    if (entryCount >= maxEntries)
                    {
                        // Expand entry buffer
                        int newMaxEntries = maxEntries * 2;
                        int[] newNext = new int[newMaxEntries];
                        int[] newColliders = new int[newMaxEntries];
                        System.Array.Copy(next, newNext, maxEntries);
                        System.Array.Copy(colliderIndices, newColliders, maxEntries);
                        next = newNext;
                        colliderIndices = newColliders;
                        maxEntries = newMaxEntries;
                    }

                    int bucket = GetHash(x, y);

                    // Add entry
                    colliderIndices[entryCount] = index;
                    next[entryCount] = heads[bucket];
                    heads[bucket] = entryCount;
                    entryCount++;
                }
            }
        }

        // Query the grid and fill the outPairs list with unique potential collision pairs
        public void GeneratePairs(List<CustomCollider2D> colliders, List<ColliderPair> outPairs, int frameCount)
        {
            ResetGrid();
            int n = colliders.Count;
            ResizeIfNecessary(n);

            // Populate Grid
            for (int i = 0; i < n; i++)
            {
                CustomCollider2D col = colliders[i];
                AABB aabb = col.GetAABB(col.RigidBody.Position, col.RigidBody.Angle);
                Insert(col, i, aabb);
            }

            // Traverse buckets and find duplicates
            for (int b = 0; b < hashSize; b++)
            {
                int entryA = heads[b];
                while (entryA != -1)
                {
                    int idxA = colliderIndices[entryA];
                    CustomCollider2D colA = colliders[idxA];
                    
                    int entryB = next[entryA];
                    while (entryB != -1)
                    {
                        int idxB = colliderIndices[entryB];
                        CustomCollider2D colB = colliders[idxB];

                        // Ensure each pair is processed once by sorting indices
                        if (idxA < idxB)
                        {
                            // Unique index key in 1D array
                            int stampIndex = idxA * maxCollidersCached + idxB;
                            
                            // Check if this pair has already been checked during this frame
                            if (pairFrameStamps[stampIndex] != frameCount)
                            {
                                pairFrameStamps[stampIndex] = frameCount;

                                // Broad-phase AABB double check (fast pre-filter before narrow SAT)
                                AABB aabbA = colA.GetAABB(colA.RigidBody.Position, colA.RigidBody.Angle);
                                AABB aabbB = colB.GetAABB(colB.RigidBody.Position, colB.RigidBody.Angle);
                                
                                if (aabbA.Overlaps(aabbB))
                                {
                                    outPairs.Add(new ColliderPair(colA, colB));
                                }
                            }
                        }
                        entryB = next[entryB];
                    }
                    entryA = next[entryA];
                }
            }
        }
    }
}
