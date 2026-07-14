using UnityEngine;

/// <summary>
/// Follows a target (e.g. the car) keeping an offset that ROTATES with it,
/// and smoothly matches its orientation — a simple chase camera.
/// Put this on the Camera, assign the car to 'myPlay'.
/// </summary>
public class NewBehaviourScript : MonoBehaviour
{
    [Tooltip("Offset in the TARGET's local space. E.g. (0, 3, -8) = 3m up, 8m behind, wherever it's facing.")]
    public Vector3 myPos = new Vector3(0f, 3f, -8f);

    [Tooltip("The transform to follow (your car).")]
    public Transform myPlay;

    [Header("Smoothing (0 = snap instantly)")]
    public float positionLerpSpeed = 8f;
    public float rotationLerpSpeed = 6f;

    [Tooltip("If true, the camera looks at the target instead of copying its rotation.")]
    public bool lookAtTarget = true;

    [Tooltip("Ignore the target's roll/pitch — recommended for a car on slopes, keeps the horizon level.")]
    public bool yawOnly = true;

    void LateUpdate() // LateUpdate: runs after the car has moved this frame -> no jitter
    {
        if (myPlay == null) return;

        // Rotation used to place the offset around the target
        Quaternion targetRot = myPlay.rotation;
        if (yawOnly)
            targetRot = Quaternion.Euler(0f, myPlay.eulerAngles.y, 0f);

        // KEY CHANGE vs your script: the offset is rotated by the target's
        // rotation, so "behind the car" stays behind the car in every turn.
        Vector3 desiredPos = myPlay.position + targetRot * myPos;

        transform.position = positionLerpSpeed > 0f
            ? Vector3.Lerp(transform.position, desiredPos,
                           1f - Mathf.Exp(-positionLerpSpeed * Time.deltaTime))
            : desiredPos;

        Quaternion desiredLook = lookAtTarget
            ? Quaternion.LookRotation(myPlay.position + Vector3.up - transform.position, Vector3.up)
            : targetRot;

        transform.rotation = rotationLerpSpeed > 0f
            ? Quaternion.Slerp(transform.rotation, desiredLook,
                               1f - Mathf.Exp(-rotationLerpSpeed * Time.deltaTime))
            : desiredLook;
    }
}