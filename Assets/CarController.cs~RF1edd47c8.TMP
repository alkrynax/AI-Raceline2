using UnityEngine;

/// <summary>
/// Physics-based car controller using WheelColliders.
/// WheelColliders natively handle slopes, curves and banked turns,
/// which is exactly what we need for an RL track with elevation changes.
/// The ML Agent (CarAgent) feeds normalized inputs into this controller.
/// </summary>
[RequireComponent(typeof(Rigidbody))]
public class CarController : MonoBehaviour
{
    [Header("Wheel Colliders")]
    public WheelCollider frontLeft;
    public WheelCollider frontRight;
    public WheelCollider rearLeft;
    public WheelCollider rearRight;

    [Header("Wheel Meshes (optional, visual only)")]
    public Transform frontLeftMesh;
    public Transform frontRightMesh;
    public Transform rearLeftMesh;
    public Transform rearRightMesh;

    [Header("Driving Settings")]
    [Tooltip("Max motor torque applied to the driven wheels.")]
    public float maxMotorTorque = 1500f;
    [Tooltip("Max brake torque.")]
    public float maxBrakeTorque = 3000f;
    [Tooltip("Max steering angle in degrees.")]
    public float maxSteerAngle = 30f;
    [Tooltip("Top speed in m/s (agent gets penalized less for going fast, this is a hard cap).")]
    public float topSpeed = 40f;
    [Tooltip("Reduce steering at high speed for stability (1 = no reduction).")]
    [Range(0.1f, 1f)] public float highSpeedSteerFactor = 0.55f;
    [Tooltip("All wheel drive? Otherwise rear wheel drive.")]
    public bool allWheelDrive = false;

    [Header("Stability")]
    [Tooltip("Downforce keeps the car glued on slopes and banked curves.")]
    public float downforce = 50f;
    [Tooltip("Lower center of mass = less flipping in corners.")]
    public Vector3 centerOfMassOffset = new Vector3(0f, -0.5f, 0f);

    public Rigidbody Body { get; private set; }
    public float CurrentSteerNormalized { get; private set; }   // -1..1
    public float CurrentThrottleNormalized { get; private set; } // -1..1

    /// <summary> Signed forward speed in m/s. </summary>
    public float ForwardSpeed => Vector3.Dot(Body.linearVelocity, transform.forward);

    void Awake()
    {
        Body = GetComponent<Rigidbody>();
        Body.centerOfMass += centerOfMassOffset;
    }

    /// <summary>
    /// Called by the agent every decision step.
    /// steer: -1 (full left) .. 1 (full right)
    /// throttle: -1 (brake/reverse) .. 1 (full throttle)
    /// </summary>
    public void Drive(float steer, float throttle)
    {
        steer = Mathf.Clamp(steer, -1f, 1f);
        throttle = Mathf.Clamp(throttle, -1f, 1f);
        CurrentSteerNormalized = steer;
        CurrentThrottleNormalized = throttle;

        // Reduce steering authority at high speed to avoid spinning out
        float speed01 = Mathf.Clamp01(Mathf.Abs(ForwardSpeed) / topSpeed);
        float steerAngle = steer * maxSteerAngle * Mathf.Lerp(1f, highSpeedSteerFactor, speed01);
        frontLeft.steerAngle = steerAngle;
        frontRight.steerAngle = steerAngle;

        // Motor / brake logic:
        // throttle > 0  -> accelerate forward (unless above top speed)
        // throttle < 0  -> brake if moving forward, reverse if (nearly) stopped
        float motor = 0f;
        float brake = 0f;

        if (throttle > 0f)
        {
            motor = ForwardSpeed < topSpeed ? throttle * maxMotorTorque : 0f;
        }
        else if (throttle < 0f)
        {
            if (ForwardSpeed > 0.5f)
                brake = -throttle * maxBrakeTorque;          // braking
            else
                motor = throttle * maxMotorTorque * 0.5f;    // slow reverse
        }

        rearLeft.motorTorque = motor;
        rearRight.motorTorque = motor;
        if (allWheelDrive)
        {
            frontLeft.motorTorque = motor;
            frontRight.motorTorque = motor;
        }

        frontLeft.brakeTorque = brake;
        frontRight.brakeTorque = brake;
        rearLeft.brakeTorque = brake;
        rearRight.brakeTorque = brake;
    }

    void FixedUpdate()
    {
        // Downforce proportional to speed: keeps grip on slopes and banking
        Body.AddForce(-transform.up * downforce * Body.linearVelocity.magnitude);
        UpdateWheelVisual(frontLeft, frontLeftMesh);
        UpdateWheelVisual(frontRight, frontRightMesh);
        UpdateWheelVisual(rearLeft, rearLeftMesh);
        UpdateWheelVisual(rearRight, rearRightMesh);
    }

    void UpdateWheelVisual(WheelCollider col, Transform mesh)
    {
        if (mesh == null) return;
        col.GetWorldPose(out Vector3 pos, out Quaternion rot);
        mesh.SetPositionAndRotation(pos, rot);
    }

    /// <summary> Hard reset used at the start of each training episode. </summary>
    public void ResetCar(Vector3 position, Quaternion rotation)
    {
        Body.linearVelocity = Vector3.zero;
        Body.angularVelocity = Vector3.zero;
        transform.SetPositionAndRotation(position, rotation);

        Drive(0f, 0f);
        frontLeft.brakeTorque = 0f;
        frontRight.brakeTorque = 0f;
        rearLeft.brakeTorque = 0f;
        rearRight.brakeTorque = 0f;
    }

    // NOTE: If you're on Unity 2022 or older, replace Body.linearVelocity with Body.velocity.
}
