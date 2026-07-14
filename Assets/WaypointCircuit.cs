using UnityEngine;

/// <summary>
/// Holds the ordered waypoints of the track (its children, in hierarchy order).
///
/// DESIGN NOTE:
/// The waypoints are ONLY a measuring tape ("ruler") laid along the track
/// centerline. The agent is never rewarded for being close to them — it is
/// rewarded for advancing along the track direction. Lateral position is
/// completely free (anywhere on the Track layer), which is what allows the
/// agent to discover racing lines: enter wide, clip the apex, exit wide.
///
/// SETUP: empty GameObject "WaypointCircuit" with this script; one empty child
/// per waypoint along the centerline, in driving order.
/// Spacing guideline: straights can be sparse (15-30 m), curves should stay
/// under ~15 m of REAL distance per segment. The gizmos below flag segments
/// that are too coarse in curves so you can patch them visually.
/// </summary>
public class WaypointCircuit : MonoBehaviour
{
    [Tooltip("Is the track a closed loop (last waypoint connects to first)?")]
    public bool closedLoop = true;

    [Tooltip("Half-width of the road in meters. Used to normalize the lateral-offset observation. 14 m road => 7.")]
    public float trackHalfWidth = 7f;

    [Header("Editor Diagnostics (gizmos only, no runtime effect)")]
    [Tooltip("Segments in a curve longer than this are drawn ORANGE/RED as candidates for an extra waypoint.")]
    public float maxCurveSegmentLength = 15f;
    [Tooltip("Direction change (degrees) between consecutive segments above which the section counts as a 'curve'.")]
    public float curveAngleThreshold = 4f;
    [Tooltip("Draw spheres and lines for the circuit.")]
    public bool drawGizmos = true;

    [HideInInspector] public Transform[] waypoints;

    float[] cumulativeDistance; // distance from start to waypoint i
    public float TotalLength { get; private set; }
    public int Count => waypoints.Length;

    void Awake()
    {
        waypoints = new Transform[transform.childCount];
        for (int i = 0; i < transform.childCount; i++)
            waypoints[i] = transform.GetChild(i);

        cumulativeDistance = new float[waypoints.Length];
        cumulativeDistance[0] = 0f;
        for (int i = 1; i < waypoints.Length; i++)
        {
            cumulativeDistance[i] = cumulativeDistance[i - 1] +
                Vector3.Distance(waypoints[i - 1].position, waypoints[i].position);
        }

        TotalLength = cumulativeDistance[waypoints.Length - 1];
        if (closedLoop)
            TotalLength += Vector3.Distance(
                waypoints[waypoints.Length - 1].position, waypoints[0].position);

        Debug.Log($"[WaypointCircuit] {Count} waypoints, total length {TotalLength:F0} m, " +
                  $"average spacing {TotalLength / Count:F1} m");
    }

    public Transform GetWaypoint(int index)
    {
        index = ((index % Count) + Count) % Count; // safe wrap
        return waypoints[index];
    }

    /// <summary>
    /// Normalized projection (t) of a position onto the segment
    /// [waypoint(segmentIndex) -> waypoint(segmentIndex+1)].
    /// t >= 1 means the position has passed the end of this segment,
    /// regardless of how far left or right of the centerline it is.
    /// This is how the agent "passes" waypoints without touching them.
    /// </summary>
    public float GetSegmentT(Vector3 position, int segmentIndex)
    {
        Vector3 a = GetWaypoint(segmentIndex).position;
        Vector3 b = GetWaypoint(segmentIndex + 1).position;
        Vector3 ab = b - a;
        float lenSq = ab.sqrMagnitude;
        return lenSq > 0.0001f ? Vector3.Dot(position - a, ab) / lenSq : 1f;
    }

    /// <summary> Unit tangent (driving direction) of a segment. </summary>
    public Vector3 GetSegmentDirection(int segmentIndex)
    {
        Vector3 a = GetWaypoint(segmentIndex).position;
        Vector3 b = GetWaypoint(segmentIndex + 1).position;
        return (b - a).normalized;
    }

    /// <summary>
    /// Signed lateral offset from the centerline on a segment
    /// (negative = left of centerline, positive = right).
    /// Used only as an OBSERVATION so the agent knows where it sits
    /// across the track width — never as a penalty.
    /// </summary>
    public float GetSignedLateralOffset(Vector3 position, int segmentIndex)
    {
        Vector3 a = GetWaypoint(segmentIndex).position;
        Vector3 dir = GetSegmentDirection(segmentIndex);
        Vector3 right = Vector3.Cross(Vector3.up, dir).normalized;
        return Vector3.Dot(position - a, right);
    }

    /// <summary>
    /// Distance along the whole track for a position, given its current segment.
    /// Projection is clamped, so lateral position does not affect progress.
    /// </summary>
    public float GetDistanceAlongTrack(Vector3 position, int segmentIndex)
    {
        int i = ((segmentIndex % Count) + Count) % Count;
        Vector3 a = GetWaypoint(i).position;
        Vector3 b = GetWaypoint(i + 1).position;
        float segLen = Vector3.Distance(a, b);
        float t = Mathf.Clamp01(GetSegmentT(position, i));
        return cumulativeDistance[i] + t * segLen;
    }

    public int FindNearestWaypointIndex(Vector3 position)
    {
        int best = 0;
        float bestDist = float.MaxValue;
        for (int i = 0; i < Count; i++)
        {
            float d = (waypoints[i].position - position).sqrMagnitude;
            if (d < bestDist) { bestDist = d; best = i; }
        }
        return best;
    }

    // ---------------------------------------------------------------------
    // EDITOR DIAGNOSTICS
    // Cyan  = fine segment
    // Orange= long segment in a curve -> consider adding one waypoint mid-way
    // Red   = very long segment in a curve -> definitely add one
    // A small magenta tick shows the chord deviation at the segment middle.
    // ---------------------------------------------------------------------
    void OnDrawGizmos()
    {
        if (!drawGizmos) return;
        int n = transform.childCount;
        if (n < 2) return;

        for (int i = 0; i < n; i++)
        {
            Vector3 p0 = transform.GetChild(i).position;
            int i1 = (i + 1) % n;
            int i2 = (i + 2) % n;
            if (!closedLoop && i1 == 0) { Gizmos.color = Color.cyan; Gizmos.DrawSphere(p0, 0.5f); break; }

            Vector3 p1 = transform.GetChild(i1).position;
            Vector3 p2 = transform.GetChild(i2).position;

            Vector3 d01 = (p1 - p0).normalized;
            Vector3 d12 = (p2 - p1).normalized;
            float turnAngle = Vector3.Angle(d01, d12);   // deg of direction change at p1
            float segLen = Vector3.Distance(p0, p1);
            bool inCurve = turnAngle > curveAngleThreshold;

            if (inCurve && segLen > maxCurveSegmentLength * 1.6f)
                Gizmos.color = Color.red;
            else if (inCurve && segLen > maxCurveSegmentLength)
                Gizmos.color = new Color(1f, 0.55f, 0f); // orange
            else
                Gizmos.color = Color.cyan;

            Gizmos.DrawSphere(p0, 0.5f);
            Gizmos.DrawLine(p0, p1);

            // Chord deviation estimate at segment middle: s^2 / (8R),
            // with R approximated from the turn angle at p1.
            if (inCurve)
            {
                float radius = segLen / Mathf.Max(0.001f, turnAngle * Mathf.Deg2Rad);
                float chordError = (segLen * segLen) / (8f * Mathf.Max(radius, 0.1f));
                Vector3 mid = (p0 + p1) * 0.5f;
                Vector3 outward = Vector3.Cross(Vector3.up, d01).normalized;
                // flip tick toward the outside of the bend
                if (Vector3.Dot(outward, d12 - d01) > 0f) outward = -outward;
                Gizmos.color = Color.magenta;
                Gizmos.DrawLine(mid, mid + outward * chordError);
            }
        }
    }
}
