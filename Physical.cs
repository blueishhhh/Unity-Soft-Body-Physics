using UnityEngine;

[ExecuteAlways]
public class Physical : MonoBehaviour
{
    [Header("Mass Settings")]
    public float totalMass = 1000f;
    public float particleMass = 1.0f;

    [Header("Density Settings")]
    public float density = 1f;
    public float volume = 0f;

    [Header("Gravity & Motion Settings")]
    public bool enableFreeFall = true;
    public float gravity = 9.81f;
    public float initialHeight = 5f;
    public float initialVelocity = 0f;
    public float dampingFactor = 0.99f;

    [Header("Elasticity Settings")]
    [Range(0f, 1f)] public float restitutionCoefficient = 0.7f;
    public float frictionCoefficient = 0.2f;
    public float stiffness = 500f;

    [Header("Force Settings")]
    public Vector3 netForce;
    public Vector3 acceleration;
    public Vector3 contactForce;
    public Vector3 reactionForce;

    [Header("Collision Settings")]
    public float minCollisionTime = 0.001f;
    public float maxCollisionTime = 0.1f;
    private float calculatedCollisionTime;

    [Header("Diagnostics")]
    public float currentHeight = 0f;
    public float currentVelocity = 0f;
    public float collisionTimer = 0f;
    public float maxCompression = 0f;

    [Header("Energy")]
    [SerializeField] private float kineticEnergy = 0f;
    [SerializeField] private float potentialEnergy = 0f;
    [SerializeField] private float totalEnergy = 0f;

    [Header("Wind Settings")]
    public bool enableWind = true;
    public Vector3 windAcceleration = new Vector3(2f, 0f, 1f); // يؤثر على X و Z

    private Vector3 horizontalVelocity = Vector3.zero;
    private Vector3 lastPosition;

    private float _lastTotalMass;
    private float _lastParticleMass;
    private float _lastDensity;
    private int _particleCount = 1;
    private Vector3 _initialPosition;
    private bool _initialized = false;
    private DampedSpringMeshBuilder meshBuilder;
    private SoftBodyCollisionHandler collisionHandler;

    private const float kineticEnergyThreshold = 0.1f;
    private bool hasStartedMoving = false;

    public float minBounceVelocity = 0.1f;

    void OnValidate()
    {
        if (!Application.isPlaying) return;

        InitializeIfNeeded();
        meshBuilder = GetComponent<DampedSpringMeshBuilder>();
        if (meshBuilder == null) return;

        collisionHandler = GetComponent<SoftBodyCollisionHandler>();

        _particleCount = Mathf.Max(meshBuilder._particleCount, 1);
        volume = Mathf.Max(meshBuilder._originalVolume, 1);

        UpdateMassFromChanges();
        UpdateDensityFromChanges();
        ClampValues();
    }

    void Start()
    {
        InitializeIfNeeded();
        currentVelocity = initialVelocity;
        currentHeight = initialHeight;
        lastPosition = transform.position;
        
    }

    void Update()
    {

        InitializeIfNeeded();
        if (!Application.isPlaying) return;
        
        UpdateVisualPosition();
        UpdateHorizontalVelocity();
        CalculateEnergy();
    }

    void FixedUpdate()
    {
        if (!enableFreeFall) return;

        CalculateNetForces();
        acceleration = netForce / totalMass;

        // تحديث السرعة العمودية (السقوط)
        currentVelocity += acceleration.y * Time.fixedDeltaTime;
        currentVelocity *= dampingFactor;
        currentHeight += currentVelocity * Time.fixedDeltaTime;

        // تحديث السرعة الأفقية (الرياح)
        if (enableWind)
        {
            // تسارع الرياح يضاف للسرعة الأفقية
            horizontalVelocity += windAcceleration * Time.fixedDeltaTime;
            // يمكن إضافة تخفيف سرعة أفقي مشابه للدamping للسرعة الرأسية
            horizontalVelocity *= dampingFactor;
        }

        if (!hasStartedMoving && Mathf.Abs(currentVelocity) > 1.0f)
        {
            hasStartedMoving = true;
        }

        if (hasStartedMoving && kineticEnergy < kineticEnergyThreshold)
        {
            currentVelocity = 0f;
            enableFreeFall = false;
            Debug.Log("Motion stopped due to low kinetic energy.");
        }

        CheckGroundCollision();
        ResetForces();

       
        // تحريك الجسم أفقياً ورأسياً بناءً على السرعات المحسوبة
        Vector3 pos = transform.position;
        pos.y = currentHeight;
        pos.x += horizontalVelocity.x * Time.fixedDeltaTime;
        pos.z += horizontalVelocity.z * Time.fixedDeltaTime;
        transform.position = pos;

        // تطبيق إزاحة الجزيئات
        if (meshBuilder != null)
        {
            meshBuilder.ApplyGlobalOffset(pos);
        }
    }

    void UpdateHorizontalVelocity()
    {
        Vector3 currentPos = transform.position;
        Vector3 deltaPos = currentPos - lastPosition;
        horizontalVelocity = new Vector3(deltaPos.x, 0f, deltaPos.z) / Time.deltaTime;
        lastPosition = currentPos;
    }

    void CalculateNetForces()
    {
        netForce = Vector3.down * totalMass * gravity;

        if (collisionHandler != null && collisionHandler.iscollision)
        {
            netForce += reactionForce;

            float normalForce = reactionForce.magnitude;
            Vector3 frictionForce = CalculateFrictionForce(horizontalVelocity, normalForce);
            netForce += frictionForce;

            collisionTimer += Time.fixedDeltaTime;
        }
    }

    Vector3 CalculateFrictionForce(Vector3 velocity, float normalForce)
    {
        if (velocity == Vector3.zero) return Vector3.zero;

        Vector3 frictionDir = -velocity.normalized;
        float frictionMagnitude = frictionCoefficient * normalForce;
        return frictionDir * frictionMagnitude;
    }

    void CheckGroundCollision()
    {
        if (collisionHandler != null && collisionHandler.iscollision)
        {

            HandleGroundCollision();
        }
    }

    void HandleGroundCollision()
    {
        float impactVelocity = Mathf.Abs(currentVelocity);

        if (impactVelocity < minBounceVelocity)
        {
            
            currentVelocity = 0f;
            enableFreeFall = false;
            Debug.Log("Stopped bouncing due to low impact velocity.");
            return;
        }

        CalculateCollisionTime(impactVelocity);
        reactionForce = CalculateReactionForce(totalMass, currentVelocity, calculatedCollisionTime);

        float scaledRestitution = restitutionCoefficient * Mathf.Clamp01(impactVelocity / 5f);
        float newVelocity = impactVelocity * scaledRestitution;

        if (impactVelocity < minBounceVelocity || newVelocity < minBounceVelocity)
        {
            currentVelocity = 0f;
            enableFreeFall = false;
            Debug.Log("Stopped bouncing due to low impact velocity.");
            return;
        }
        else
        {
            currentVelocity = newVelocity;
        }

        collisionTimer = 0f;

        Debug.Log($"Collision! Reaction Force: {reactionForce.magnitude:N2}N | New Velocity: {currentVelocity:N2} m/s");
    }

    void CalculateCollisionTime(float impactVelocity)
    {
        calculatedCollisionTime = Mathf.Lerp(minCollisionTime, maxCollisionTime, Mathf.Clamp01(impactVelocity / 10f));
    }

    Vector3 CalculateReactionForce(float mass, float velocity, float deltaTime)
    {
        float forceMagnitude = mass * (Mathf.Abs(velocity) / deltaTime + gravity);
        return Vector3.up * forceMagnitude;
    }

    void ResetForces()
    {
        if (collisionHandler != null && !collisionHandler.iscollision)
        {
            reactionForce = Vector3.zero;
        }
        contactForce = Vector3.zero;
    }

    void UpdateVisualPosition()
    {
        Vector3 pos = transform.position;
        pos.y = currentHeight;
        transform.position = pos;

        if (meshBuilder != null)
        {
            meshBuilder.ApplyGlobalOffset(pos);
        }
    }

    void InitializeIfNeeded()
    {
        if (_initialized) return;
        _initialPosition = transform.position;
        currentHeight = initialHeight = _initialPosition.y;
        currentVelocity = initialVelocity;
        lastPosition = _initialPosition;
        _initialized = true;

        meshBuilder = GetComponent<DampedSpringMeshBuilder>();
        if (meshBuilder != null)
        {
            _particleCount = meshBuilder._particleCount;
            volume = meshBuilder._originalVolume;
        }

        collisionHandler = GetComponent<SoftBodyCollisionHandler>();
    }

    void UpdateMassFromChanges()
    {
        if (!Mathf.Approximately(totalMass, _lastTotalMass))
        {
            particleMass = totalMass / _particleCount;
            UpdateDensityFromVolume();
            SyncLastMassValues();
        }
        else if (!Mathf.Approximately(particleMass, _lastParticleMass))
        {
            totalMass = particleMass * _particleCount;
            UpdateDensityFromVolume();
            SyncLastMassValues();
        }
    }

    void UpdateDensityFromChanges()
    {
        if (!Mathf.Approximately(density, _lastDensity))
        {
            UpdateMassFromDensity();
            SyncLastDensity();
        }
    }

    void UpdateDensityFromVolume()
    {
        if (volume > 0) density = totalMass / volume;
    }

    void UpdateMassFromDensity()
    {
        totalMass = density * volume;
        particleMass = totalMass / _particleCount;
        SyncLastMassValues();
    }

    void SyncLastMassValues()
    {
        _lastTotalMass = totalMass;
        _lastParticleMass = particleMass;
    }

    void SyncLastDensity()
    {
        _lastDensity = density;
    }

    void ClampValues()
    {
        totalMass = Mathf.Max(0.0001f, totalMass);
        particleMass = Mathf.Max(0.0001f, particleMass);
        density = Mathf.Max(0.0001f, density);
        volume = Mathf.Max(0.0000001f, volume);
        restitutionCoefficient = Mathf.Clamp01(restitutionCoefficient);
        frictionCoefficient = Mathf.Clamp01(frictionCoefficient);
        stiffness = Mathf.Max(100f, stiffness);
        minCollisionTime = Mathf.Max(0.0001f, minCollisionTime);
        maxCollisionTime = Mathf.Max(minCollisionTime + 0.001f, maxCollisionTime);
        dampingFactor = Mathf.Clamp(dampingFactor, 0.9f, 1f);
        minBounceVelocity = Mathf.Max(0f, minBounceVelocity);
    }

    void CalculateEnergy()
    {
        kineticEnergy = 0.5f * totalMass * currentVelocity * currentVelocity;
        potentialEnergy = totalMass * gravity * currentHeight;
        totalEnergy = kineticEnergy + potentialEnergy;
    }

    public float GetMassPerParticle() => particleMass;
    public float GetTotalMass() => totalMass;
    public float GetCurrentVelocity() => currentVelocity;
    public float GetCurrentHeight() => currentHeight;
}

