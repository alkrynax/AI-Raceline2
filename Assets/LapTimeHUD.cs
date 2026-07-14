using UnityEngine;

/// <summary>
/// Optional: simple on-screen display of lap time, best lap and speed.
/// Drop it on any GameObject and assign the agent.
/// </summary>
public class LapTimeHUD : MonoBehaviour
{
    public CarAgent agent;
    public CarController car;

    float bestLap = float.MaxValue;
    float lastLapShown;

    void Update()
    {
        if (agent == null) return;
        // Detect lap reset (CurrentLapTime jumped back down)
        if (agent.CurrentLapTime < lastLapShown - 0.5f && lastLapShown > 5f)
            bestLap = Mathf.Min(bestLap, lastLapShown);
        lastLapShown = agent.CurrentLapTime;
    }

    void OnGUI()
    {
        if (agent == null) return;
        GUIStyle style = new GUIStyle(GUI.skin.label) { fontSize = 22 };
        GUI.Label(new Rect(15, 15, 400, 30), $"Lap: {agent.CurrentLapTime:F2}s", style);
        if (bestLap < float.MaxValue)
            GUI.Label(new Rect(15, 45, 400, 30), $"Best: {bestLap:F2}s", style);
        if (car != null)
            GUI.Label(new Rect(15, 75, 400, 30), $"Speed: {car.ForwardSpeed * 3.6f:F0} km/h", style);
    }
}
