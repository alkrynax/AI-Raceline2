using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;

/// <summary>
/// RL agent that learns the fastest lap on a 3D track (turns, slopes, curves).
///
/// RACING LINE DESIGN:
/// - Waypoints are a progress RULER, not a path. The agent "passes" a waypoint
///   when its projection along the segment goes past it — at ANY lateral
///   position across the track width. No proximity requirement.
/// - The speed reward uses the track's tangent direction, not the direction
///   to a waypoint, so the agent is never pulled toward the centerline.
/// - Where the car may drive is defined purely by your Track layer geometry.
///   => The agent is free to discover out-in-out apex trajectories, because
///      the only pressure is: advance along the track, fast, without leaving
///      the surface or hitting obstacles.
///
/// Observations: car dynamics, slope/banking, signed lateral position across
/// the track width, upcoming waypoints (curve geometry preview), and a fan of
/// layer-filtered raycasts for walls/obstacles.
/// </summary>
[RequireComponent(typeof(CarController))]
public class CarAgent : Agent
{
    [Header("References")]
    public WaypointCircuit circuit;
    [Tooltip("Where the car respawns each episode. If null, uses initial position.")]
    public Transform spawnPoint;

    [Header("Layers (set these in the Inspector!)")]
    [Tooltip("Layer(s) of walls, barriers and 3D obstacles the rays should detect.")]
    public LayerMask obstacleLayers;
    [Tooltip("Layer of the drivable track surface (defines the allowed space, full width).")]
    public LayerMask trackLayer;

    [Header("Ray Sensor")]
    public int rayCount = 11;
    public float rayFanAngle = 180f;
    public float rayLength = 30f;
    public float rayHeight = 0.5f;

    [Header("Waypoint Lookahead")]
    [Tooltip("Upcoming waypoints the agent 'sees' — this is its preview of curve geometry so it can set up an apex early.")]
    public int lookaheadWaypoints = 6;

    [Header("Reward Tuning")]
    public float progressRewardScale = 0.05f;   // per meter of progress along the track
    public float speedRewardScale = 0.0015f;    // per m/s along the track tangent, per step
    public float timePenaltyPerStep = -0.001f;  // constant time pressure
    public float obstacleHitPenalty = -1f;
    public bool endEpisodeOnHit = false;        // set true later for cleaner laps
    public float offTrackPenalty = -1f;
    public float lapBaseBonus = 5f;
    [Tooltip("Reference lap time (s). Faster than this => bigger bonus.")]
    public float targetLapTime = 60f;

    [Header("Failure Detection")]
    public float stuckTimeout = 4f;
    public float minSpeed = 0.5f;
    [Tooltip("Seconds allowed with no track surface under the car. Keep small (0.5-1s) so 'off-track' really means leaving the tarmac, but curbs count if they're on the Track layer.")]
    public float offTrackTimeout = 1f;

    CarController car;
    int segmentIndex;             // segment of the ruler the car is currently on
    float lastTrackDistance;
    float lapStartTime;
    float lapProgressAccumulated; // meters of forward progress this lap
    float stuckTimer;
    float offTrackTimer;
    Vector3 initialPosition;
    Quaternion initialRotation;

    public float CurrentLapTime => Time.time - lapStartTime;

    public override void Initialize()
    {
        car = GetComponent<CarController>();
        initialPosition = spawnPoint ? spawnPoint.position : transform.position;
        initialRotation = spawnPoint ? spawnPoint.rotation : transform.rotation;
    }

    public override void OnEpisodeBegin()
    {
        Vector3 pos; Quaternion rot;
        pos = initialPosition; rot = initialRotation;
        car.ResetCar(pos, rot);
        segmentIndex = circuit.FindNearestWaypointIndex(pos);
        lastTrackDistance = circuit.GetDistanceAlongTrack(transform.position, segmentIndex);
        lapStartTime = Time.time;
        lapProgressAccumulated = 0f;
        stuckTimer = 0f;
        offTrackTimer = 0f;
    }
    

    // ---------------------------------------------------------------------
    // OBSERVATIONS
    // ---------------------------------------------------------------------
    public override void CollectObservations(VectorSensor sensor)
    {
        // --- Car dynamics (7) ---
        Vector3 localVel = transform.InverseTransformDirection(car.Body.linearVelocity);
        sensor.AddObservation(localVel.x / car.topSpeed);        // lateral slip
        sensor.AddObservation(localVel.z / car.topSpeed);        // forward speed
        sensor.AddObservation(car.Body.angularVelocity.y / 5f);  // yaw rate
        sensor.AddObservation(car.CurrentSteerNormalized);
        sensor.AddObservation(car.CurrentThrottleNormalized);
        sensor.AddObservation(Vector3.Dot(transform.forward, Vector3.up)); // pitch (slope)
        sensor.AddObservation(Vector3.Dot(transform.right, Vector3.up));   // roll (banking)

        // --- Position across the track width (2) ---
        // Signed lateral offset: the agent knows if it's near the left edge,
        // center, or right edge — essential information for choosing a line.
        float lateral = circuit.GetSignedLateralOffset(transform.position, segmentIndex);
        sensor.AddObservation(Mathf.Clamp(lateral / circuit.trackHalfWidth, -1.5f, 1.5f));
        // Heading vs track tangent: how aligned the car is with the track direction
        Vector3 tangent = circuit.GetSegmentDirection(segmentIndex);
        sensor.AddObservation(Vector3.SignedAngle(
            Vector3.ProjectOnPlane(transform.forward, Vector3.up),
            Vector3.ProjectOnPlane(tangent, Vector3.up),
            Vector3.up) / 180f);

        // --- Upcoming waypoints in car-local space (3 each) ---
        // A preview of the curve geometry ahead (direction + distance), so the
        // agent can position itself wide BEFORE the corner. It is information,
        // not a target: no reward depends on being near these points.
        for (int i = 1; i <= lookaheadWaypoints; i++)
        {
            Vector3 wp = circuit.GetWaypoint(segmentIndex + i).position;
            Vector3 local = transform.InverseTransformPoint(wp);
            float dist = local.magnitude;
            Vector3 dir = dist > 0.001f ? local / dist : Vector3.zero;
            sensor.AddObservation(dir.x);
            sensor.AddObservation(dir.z);
            sensor.AddObservation(Mathf.Clamp01(dist / 60f));
        }

        // --- Layer-filtered obstacle/wall rays (2 each) ---
        // These also let the agent measure its distance to track edges if your
        // walls follow the track, which is how it fine-tunes apex clipping.
        Vector3 origin = transform.position + transform.up * rayHeight;
        for (int i = 0; i < rayCount; i++)
        {
            float t = rayCount > 1 ? (float)i / (rayCount - 1) : 0.5f;
            float angle = Mathf.Lerp(-rayFanAngle * 0.5f, rayFanAngle * 0.5f, t);
            Vector3 dir = Quaternion.AngleAxis(angle, transform.up) * transform.forward;

            if (Physics.Raycast(origin, dir, out RaycastHit hit, rayLength, obstacleLayers))
            {
                sensor.AddObservation(hit.distance / rayLength);
                sensor.AddObservation(1f);
                Debug.DrawRay(origin, dir * hit.distance, Color.red);
            }
            else
            {
                sensor.AddObservation(1f);
                sensor.AddObservation(0f);
                Debug.DrawRay(origin, dir * rayLength, Color.green);
            }
        }
        // TOTAL OBS = 7 + 2 + (lookaheadWaypoints * 3) + (rayCount * 2)
        // Defaults: 7 + 2 + 15 + 22 = 46 -> Behavior Parameters "Space Size" = 46
    }

    // ---------------------------------------------------------------------
    // ACTIONS + REWARDS
    // ---------------------------------------------------------------------
    public override void OnActionReceived(ActionBuffers actions)
    {
        car.Drive(actions.ContinuousActions[0], actions.ContinuousActions[1]);

        // 1) Advance the ruler by PROJECTION, not proximity:
        //    the car passes a waypoint the moment its projection along the
        //    segment goes past it — even hugging the far edge of the track.
        int guard = 0;
        while (circuit.GetSegmentT(transform.position, segmentIndex) >= 1f && guard++ < circuit.Count)
            segmentIndex = (segmentIndex + 1) % circuit.Count;
        // (also handle reversing back over a segment start)
        while (circuit.GetSegmentT(transform.position, segmentIndex) < 0f &&
               circuit.GetSegmentT(transform.position, segmentIndex - 1) < 1f && guard++ < circuit.Count)
            segmentIndex = (segmentIndex - 1 + circuit.Count) % circuit.Count;

        // 2) Progress reward along the ruler (lap wrap-around handled)
        float trackDist = circuit.GetDistanceAlongTrack(transform.position, segmentIndex);
        float delta = trackDist - lastTrackDistance;
        if (delta < -circuit.TotalLength * 0.5f) delta += circuit.TotalLength;
        if (delta > circuit.TotalLength * 0.5f) delta -= circuit.TotalLength;
        AddReward(delta * progressRewardScale);
        lastTrackDistance = trackDist;

        // 3) Speed along the TRACK TANGENT (not toward a waypoint!) —
        //    rewards carrying speed through the corner on whatever line
        //    achieves it, which is exactly the racing-line objective.
        Vector3 tangent = circuit.GetSegmentDirection(segmentIndex);
        float speedAlongTrack = Vector3.Dot(car.Body.linearVelocity, tangent);
        AddReward(Mathf.Max(0f, speedAlongTrack) * speedRewardScale);

        // 4) Time pressure -> best lap time
        AddReward(timePenaltyPerStep);

        // 5) Lap completion via accumulated forward progress
        lapProgressAccumulated += Mathf.Max(0f, delta);
        if (lapProgressAccumulated >= circuit.TotalLength)
        {
            float lapTime = CurrentLapTime;
            float bonus = lapBaseBonus * Mathf.Clamp(targetLapTime / Mathf.Max(lapTime, 1f), 0.25f, 3f);
            AddReward(bonus);
            Debug.Log($"[CarAgent] Lap complete in {lapTime:F2}s, bonus {bonus:F2}");
            lapStartTime = Time.time;
            lapProgressAccumulated = 0f;
        }

        CheckOffTrack();
        CheckStuck();
    }

    void CheckOffTrack()
    {
        bool onTrack = Physics.Raycast(
            transform.position + transform.up * 0.5f,
            -transform.up, 3f, trackLayer);

        if (onTrack) { offTrackTimer = 0f; return; }

        offTrackTimer += Time.fixedDeltaTime;
        if (offTrackTimer >= offTrackTimeout)
        {
            AddReward(offTrackPenalty);
            EndEpisode();
        }
    }

    void CheckStuck()
    {
        if (car.Body.linearVelocity.magnitude < minSpeed)
        {
            stuckTimer += Time.fixedDeltaTime;
            if (stuckTimer >= stuckTimeout)
            {
                AddReward(-0.5f);
                EndEpisode();
            }
        }
        else stuckTimer = 0f;
    }

    void OnCollisionEnter(Collision collision)
    {
        if (((1 << collision.gameObject.layer) & obstacleLayers) != 0)
        {
            AddReward(obstacleHitPenalty);
            if (endEpisodeOnHit) EndEpisode();
        }
    }

    void OnCollisionStay(Collision collision)
    {
        if (((1 << collision.gameObject.layer) & obstacleLayers) != 0)
            AddReward(-0.01f);
    }

    public override void Heuristic(in ActionBuffers actionsOut)
    {
        var continuous = actionsOut.ContinuousActions;
        continuous[0] = Input.GetAxis("Horizontal");
        continuous[1] = Input.GetAxis("Vertical");
    }
}
