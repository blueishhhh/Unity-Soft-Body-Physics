


using UnityEngine;
using System.Collections.Generic;
using static DampedSpringMeshBuilder;

[RequireComponent(typeof(DampedSpringMeshBuilder))]
public class SoftBodyCollisionHandler : MonoBehaviour
{
    [Header("Collision Settings")]
    private float collisionRadius;
    public float repelForce = 0.8f;

    [Header("Performance")]
    public int collisionIterations = 2;

    private DampedSpringMeshBuilder softBody;
    private List<DampedSpringMeshBuilder> otherSoftBodies = new List<DampedSpringMeshBuilder>();
    public bool iscollision = false;

    void Start()
    {

        softBody = GetComponent<DampedSpringMeshBuilder>();
        collisionRadius = softBody.deformationRadius;

        Debug.Log(collisionRadius);

    }

    void FixedUpdate()
    {
        if (softBody == null || softBody._particleCount == 0) return;


        UpdateOtherSoftBodies();

        for (int i = 0; i < collisionIterations; i++)
            ProcessCollisions();

        softBody.UpdateOriginalMeshes();
    }

    void UpdateOtherSoftBodies()
    {
        otherSoftBodies.Clear();
        DampedSpringMeshBuilder[] all = Object.FindObjectsByType<DampedSpringMeshBuilder>(FindObjectsSortMode.None);
        foreach (var s in all)
        {
            if (s != softBody)
                otherSoftBodies.Add(s);
        }
    }

    void ProcessCollisions()
    {
        bool foundCollision = false;

        for (int i = 0; i < collisionIterations; i++)
        {
            foreach (var particle in softBody.GetParticles())
            {
                if (particle.IsPinned) continue;

                bool particleCollision = ProcessParticleSoftBodyCollisions(particle);
                if (particleCollision)
                    foundCollision = true;
            }
        }

        iscollision = foundCollision;
    }

    bool ProcessParticleSoftBodyCollisions(Particle particle)
    {
        bool collided = false;

        foreach (var otherSoftBody in otherSoftBodies)
        {
            foreach (var otherParticle in otherSoftBody.GetParticles())
            {
                // يمكنك تجاهل جزيئات معينة إن أردت (مثل Pinned أو نفس الجزيء نفسه)
                float distance = Vector3.Distance(particle.Position, otherParticle.Position);
                float penetration = collisionRadius  - distance;

                if (penetration > 0)
                {
                    Vector3 collisionNormal = (particle.Position - otherParticle.Position).normalized;
                    /*particle.Position += collisionNormal * penetration * repelForce;*/
                    particle.Velocity += penetration * repelForce * collisionNormal / particle.Mass;

                    ApplySpringDeformation(particle.Position, penetration * repelForce);
                    collided = true;

                    Debug.Log($"SoftBody Collision Detected: {gameObject.name} ↔ {otherSoftBody.gameObject.name}, Penetration: {penetration:F3}");
                }
            }
        }

        return collided;
    }


    void ApplySpringDeformation(Vector3 collisionPoint, float force)
    {
        if (softBody != null)
        {
            softBody.HandleCollision(collisionPoint, force);
            softBody.ApplyAABBDeformation(collisionPoint, force);
        }
    }
}
