

using UnityEngine;
using System.Collections.Generic;
using System.Diagnostics;
using Debug = UnityEngine.Debug;

[ExecuteAlways]
public class DampedSpringMeshBuilder : MonoBehaviour
{
    public class Particle
    {
        public Vector3 Position;
        public Vector3 PreviousPosition;
        public Vector3 Velocity;
        public Vector3 RestPositionLocal;
        public float Mass;
        public bool IsPinned;
        public List<(MeshFilter, int)> MeshFilters = new List<(MeshFilter, int)>();
        public List<(SkinnedMeshRenderer, int)> SkinnedRenderers = new List<(SkinnedMeshRenderer, int)>();

        public Particle(Vector3 position, Vector3 restPositionLocal, float mass = 1f, bool pinned = false)
        {
            Position = position;
            PreviousPosition = position;
            RestPositionLocal = restPositionLocal;
            Velocity = Vector3.zero;
            Mass = mass;
            IsPinned = pinned;
        }
    }

    class Spring
    {
        public Particle A, B;
        public float RestLength;
        public float Stiffness;
        public float Damping;

        public Spring(Particle a, Particle b, float stiffness, float damping)
        {
            A = a;
            B = b;
            RestLength = Vector3.Distance(a.RestPositionLocal, b.RestPositionLocal);
            Stiffness = stiffness;
            Damping = damping;
        }

        public void Apply()
        {
            Vector3 delta = B.Position - A.Position;
            float currentLength = delta.magnitude;
            if (currentLength == 0) return;

            Vector3 direction = delta / currentLength;
            float stretch = currentLength - RestLength;

            Vector3 relativeVelocity = B.Velocity - A.Velocity;
            float dampingForce = Vector3.Dot(relativeVelocity, direction) * Damping;

            Vector3 force = -Stiffness * stretch * direction - dampingForce * direction;

            if (!A.IsPinned) A.Velocity += force / A.Mass * Time.deltaTime;
            if (!B.IsPinned) B.Velocity -= force / B.Mass * Time.deltaTime;
        }
    }

    [Header("Simplification Settings")]
    public float mergeThreshold = 0.5f;

    [Header("Spring Settings")]
    public float springStrength = 200f;
    public float damping = 10f;
    [Range(0f, 1f)] public float globalDamping = 0.1f;
    [Range(0f, 1f)] public float shapeMatchingFactor = 0.2f;
    public float deformationStiffness = 1f; // Added for collision handler compatibility
    [Header("for read only")]
    public float deformationRadius ;
    [Header("Visualization")]
    public bool drawSpringsandparticle = true;
    public Color springandparticleColor = Color.green;
    public float gizmoSize = 0.03f;

    [Header("Diagnostics (ReadOnly)")]
    [SerializeField] private int particleCount;
    public int _particleCount => particleCount;
    [SerializeField] int springCount;
    [SerializeField] float setupTimeMs;
    [SerializeField] float originalVolume;
    public float _originalVolume => originalVolume;

    private Vector3 lastGlobalPosition;
    private List<Particle> particles = new List<Particle>();
    private List<Spring> springs = new List<Spring>();
    private Vector3 initialCenterOfMass;
    private Dictionary<Mesh, Vector3[]> originalVertices = new Dictionary<Mesh, Vector3[]>();
    private Dictionary<SkinnedMeshRenderer, Mesh> skinnedMeshCopies = new Dictionary<SkinnedMeshRenderer, Mesh>();
    [Header("AABB Deformation Settings")]
    public bool useAABBDeformation = true;
    public float aabbDeformationStrength = 0.3f;

    private Dictionary<Particle, Bounds> particleBounds = new Dictionary<Particle, Bounds>();

    void InitializeParticleBounds()
    {
        particleBounds.Clear();
        foreach (var particle in particles)
        {
            particleBounds[particle] = new Bounds(particle.Position, Vector3.one * 0.1f);
        }
    }

    public void ApplyAABBDeformation(Vector3 collisionPoint, float impactForce)
    {
        if (!useAABBDeformation) return;

        Bounds collisionBounds = new Bounds(collisionPoint, Vector3.one * deformationRadius);

        foreach (var particle in particles)
        {
            if (particle.IsPinned) continue;

            if (collisionBounds.Intersects(particleBounds[particle]))
            {
                Vector3 direction = (particle.Position - collisionPoint).normalized;
                float distance = Vector3.Distance(particle.Position, collisionPoint);
                float falloff = 1 - (distance / deformationRadius);

                particle.Velocity += direction * aabbDeformationStrength * impactForce * falloff;
            }
        }
    }

    void Start()
    {
        Stopwatch stopwatch = Stopwatch.StartNew();
        lastGlobalPosition = transform.position;

        List<Vector3> allVertices = new List<Vector3>();
        List<int> allTriangles = new List<int>();

        MeshFilter[] meshFilters = GetComponentsInChildren<MeshFilter>();
        SkinnedMeshRenderer[] skinnedRenderers = GetComponentsInChildren<SkinnedMeshRenderer>();

        int vertexOffset = 0;

        foreach (var mf in meshFilters)
        {
            Mesh mesh = mf.sharedMesh;
            if (mesh == null) continue;

            if (!originalVertices.ContainsKey(mesh))
            {
                originalVertices[mesh] = mesh.vertices;
                mesh.MarkDynamic();
            }

            Vector3[] verts = mesh.vertices;
            int[] tris = mesh.triangles;

            Matrix4x4 localToWorld = mf.transform.localToWorldMatrix;

            for (int i = 0; i < verts.Length; i++)
                allVertices.Add(localToWorld.MultiplyPoint3x4(verts[i]));

            for (int i = 0; i < tris.Length; i++)
                allTriangles.Add(tris[i] + vertexOffset);

            vertexOffset += verts.Length;
        }

        foreach (var smr in skinnedRenderers)
        {
            Mesh mesh = smr.sharedMesh;
            if (mesh == null) continue;

            if (!skinnedMeshCopies.ContainsKey(smr))
            {
                Mesh copy = new Mesh();
                copy.vertices = mesh.vertices;
                copy.triangles = mesh.triangles;
                copy.normals = mesh.normals;
                copy.uv = mesh.uv;
                copy.MarkDynamic();
                skinnedMeshCopies[smr] = copy;
            }

            Vector3[] verts = mesh.vertices;
            int[] tris = mesh.triangles;

            Matrix4x4 localToWorld = smr.transform.localToWorldMatrix;

            for (int i = 0; i < verts.Length; i++)
                allVertices.Add(localToWorld.MultiplyPoint3x4(verts[i]));

            for (int i = 0; i < tris.Length; i++)
                allTriangles.Add(tris[i] + vertexOffset);

            vertexOffset += verts.Length;
        }

        if (allVertices.Count == 0)
        {
            Debug.LogError("[DampedSpringMeshBuilder] ❌ No Mesh data found in object or children.");
            return;
        }

        Bounds originalBounds = new Bounds(allVertices[0], Vector3.zero);
        for (int i = 1; i < allVertices.Count; i++)
            originalBounds.Encapsulate(allVertices[i]);

        originalVolume = originalBounds.size.x * originalBounds.size.y * originalBounds.size.z;

        Dictionary<Vector3, int> uniquePoints = new Dictionary<Vector3, int>();
        List<Vector3> simplifiedPoints = new List<Vector3>();
        int[] indexMap = new int[allVertices.Count];

        for (int i = 0; i < allVertices.Count; i++)
        {
            Vector3 v = allVertices[i];
            bool found = false;
            foreach (var kv in uniquePoints)
            {
                if ((kv.Key - v).sqrMagnitude < mergeThreshold * mergeThreshold)
                {
                    indexMap[i] = kv.Value;
                    found = true;
                    break;
                }
            }

            if (!found)
            {
                int newIndex = simplifiedPoints.Count;
                uniquePoints.Add(v, newIndex);
                simplifiedPoints.Add(v);
                indexMap[i] = newIndex;
            }
        }

        Vector3 centerOfMass = Vector3.zero;
        foreach (Vector3 pos in simplifiedPoints) centerOfMass += pos;
        centerOfMass /= simplifiedPoints.Count;
        initialCenterOfMass = centerOfMass;

        particles = new List<Particle>();
        for (int i = 0; i < simplifiedPoints.Count; i++)
        {
            Vector3 worldPos = simplifiedPoints[i];
            Vector3 localPos = worldPos - centerOfMass;
            particles.Add(new Particle(worldPos, localPos));
        }

        vertexOffset = 0;
        foreach (var mf in meshFilters)
        {
            if (mf.sharedMesh == null) continue;

            Vector3[] verts = mf.sharedMesh.vertices;
            for (int i = 0; i < verts.Length; i++)
            {
                int particleIndex = indexMap[vertexOffset + i];
                particles[particleIndex].MeshFilters.Add((mf, i));
            }
            vertexOffset += verts.Length;
        }

        foreach (var smr in skinnedRenderers)
        {
            if (smr.sharedMesh == null) continue;

            Vector3[] verts = smr.sharedMesh.vertices;
            for (int i = 0; i < verts.Length; i++)
            {
                int particleIndex = indexMap[vertexOffset + i];
                particles[particleIndex].SkinnedRenderers.Add((smr, i));
            }
            vertexOffset += verts.Length;
        }

        HashSet<(int, int)> springSet = new HashSet<(int, int)>();
        for (int i = 0; i < allTriangles.Count; i += 3)
        {
            int a = indexMap[allTriangles[i]];
            int b = indexMap[allTriangles[i + 1]];
            int c = indexMap[allTriangles[i + 2]];

            AddSpring(a, b, springSet);
            AddSpring(b, c, springSet);
            AddSpring(c, a, springSet);
        }

        springs = new List<Spring>();
        foreach (var (i1, i2) in springSet)
        {
            if (i1 < particles.Count && i2 < particles.Count)
                springs.Add(new Spring(particles[i1], particles[i2], springStrength, damping));
        }

        particleCount = particles.Count;
        springCount = springs.Count;
        stopwatch.Stop();
        setupTimeMs = stopwatch.ElapsedMilliseconds;

        InitializeParticleBounds();

        Debug.Log($"[DampedSpringMeshBuilder] ✅ Merged Meshes | Particles: {particleCount}, Springs: {springCount} | Time: {setupTimeMs}ms");
        deformationRadius= GetAverageParticleSpacing() * 0.5f;
        Debug.Log(deformationRadius);

    }

    public void HandleCollision(Vector3 collisionPoint, float impactForce)
    {
        foreach (var particle in particles)
        {
            float distance = Vector3.Distance(particle.Position, collisionPoint);
            if (distance < deformationRadius)
            {
                Vector3 direction = (particle.Position - collisionPoint).normalized;
                float forceMagnitude = impactForce * (1 - (distance / deformationRadius));
                if (!particle.IsPinned)
                {
                    particle.Velocity += direction * forceMagnitude;
                }
            }
        }
    }

    [ContextMenu("Reset Meshes")]
    public void ResetMeshes()
    {
        foreach (var kv in originalVertices)
        {
            kv.Key.vertices = kv.Value;
            kv.Key.RecalculateNormals();
            kv.Key.RecalculateBounds();
        }

        foreach (var smr in skinnedMeshCopies.Keys)
        {
            if (smr.sharedMesh != null)
            {
                smr.sharedMesh = Instantiate(smr.sharedMesh);
            }
        }
    }

    void OnDisable()
    {
        ResetMeshes();
    }

    void AddSpring(int i1, int i2, HashSet<(int, int)> springSet)
    {
        if (i1 == i2) return;
        var ordered = i1 < i2 ? (i1, i2) : (i2, i1);
        springSet.Add(ordered);
    }

    void OnDrawGizmosSelected()
    {
        if (!drawSpringsandparticle || particles == null || springs == null)
            return;

        Gizmos.color = springandparticleColor;
        foreach (var s in springs)
            Gizmos.DrawLine(s.A.Position, s.B.Position);

        foreach (var p in particles)
            Gizmos.DrawSphere(p.Position, gizmoSize);
    }

    public void ApplyGlobalOffset(Vector3 newGlobalPosition)
    {
        Vector3 offset = newGlobalPosition - lastGlobalPosition;
        foreach (var p in particles)
        {
            p.Position += offset;
            p.PreviousPosition += offset;
        }
        lastGlobalPosition = newGlobalPosition;
    }

    public List<Particle> Particles => particles;
    public List<Particle> GetParticles() => particles;

    public float GetAverageParticleSpacing()
    {
        float total = 0;
        int count = 0;
        for (int i = 0; i < particles.Count; i++)
            for (int j = i + 1; j < particles.Count; j++)
            {
                total += Vector3.Distance(particles[i].Position, particles[j].Position);
                count++;
            }
        return count > 0 ? total / count : 0.1f;
    }

    void LateUpdate()
    {
        UpdateParticleBounds();
    }
    void UpdateParticleBounds()
    {
        foreach (var particle in particles)
            particleBounds[particle] = new Bounds(particle.Position, Vector3.one * 0.1f);
    }

    public void SimulateSoftCollision()
    {
        ApplyDeformation();
        foreach (var s in springs) s.Apply();
        UpdateOriginalMeshes();
    }

    public void UpdateOriginalMeshes()
    {
        foreach (var particle in particles)
        {
            Vector3 localPos = particle.Position - transform.position;

            foreach (var (mf, vertIndex) in particle.MeshFilters)
            {
                if (mf == null || mf.sharedMesh == null) continue;

                Vector3[] vertices = mf.sharedMesh.vertices;
                if (vertIndex >= vertices.Length) continue;

                vertices[vertIndex] = mf.transform.InverseTransformPoint(particle.Position);
                mf.sharedMesh.vertices = vertices;
                mf.sharedMesh.RecalculateNormals();
                mf.sharedMesh.RecalculateBounds();
            }

            foreach (var (smr, vertIndex) in particle.SkinnedRenderers)
            {
                if (smr == null || !skinnedMeshCopies.TryGetValue(smr, out Mesh copy)) continue;

                Vector3[] vertices = copy.vertices;
                if (vertIndex >= vertices.Length) continue;

                vertices[vertIndex] = smr.transform.InverseTransformPoint(particle.Position);
                copy.vertices = vertices;
                copy.RecalculateNormals();
                copy.RecalculateBounds();
                smr.sharedMesh = copy;
            }
        }
    }

    private List<(Vector3 collisionPoint, float impactForce)> collisionData = new List<(Vector3, float)>();

    public void AddCollisionData(Vector3 collisionPoint, float impactForce)
    {
        collisionData.Add((collisionPoint, impactForce));
    }

    public void ApplyDeformation()
    {
        foreach (var (collisionPoint, impactForce) in collisionData)
        {
            foreach (var particle in particles)
            {
                float distance = Vector3.Distance(particle.Position, collisionPoint);
                if (distance < deformationRadius)
                {
                    Vector3 direction = (particle.Position - collisionPoint).normalized;
                    float forceMagnitude = impactForce * (1 - (distance / deformationRadius));
                    if (!particle.IsPinned)
                    {
                        particle.Velocity += direction * forceMagnitude;
                    }
                }
            }
        }
        collisionData.Clear();
    }


    public void UpdateParticlesPosition()
    {
        float dt = Time.fixedDeltaTime;  // ثابتة ضمن FixedUpdate
        foreach (var p in particles)
        {
            if (!p.IsPinned)
            {
                p.Position += p.Velocity * dt;
            }
        }
    }

    public void UpdateParticleMasses(float newMass)
    {
        foreach (var particle in particles)
        {
            particle.Mass = newMass;
        }
    }
}