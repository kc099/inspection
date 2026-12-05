using System;
using System.Drawing;

namespace RoboViz;

/// <summary>A frame handed to the inspection pipeline. The caller owns <see cref="Image"/>.</summary>
/// <param name="Image">Deep copy of the camera frame, in the camera's native pixel format (8bpp grey for Mono8).</param>
/// <param name="Sequence">Per-slot frame counter; increases by one for every frame the camera delivers.</param>
/// <param name="ArrivalTime">PC clock when the frame was fully received.</param>
/// <param name="CaptureTime">PC clock when the camera exposed the frame (from its timestamp), or null if not synced.</param>
public sealed record CameraFrame(Bitmap Image, long Sequence, DateTime ArrivalTime, DateTime? CaptureTime);

/// <summary>
/// Source of hardware-triggered frames for <see cref="TriggerService"/>. Implemented by <see cref="CameraManager"/>;
/// the benchmark substitutes a simulated source.
/// </summary>
public interface IFrameSource
{
    bool IsStreaming { get; }
    bool IsHardwareTrigger { get; }

    /// <summary>Sequence number of the latest frame on the slot (0 = none yet).</summary>
    long GetFrameSequence(int slot);

    /// <summary>
    /// Return the latest frame of <paramref name="slot"/> once its sequence is greater than
    /// <paramref name="afterSequence"/>: immediately if such a frame is already there, otherwise as soon as it
    /// arrives. Unlike a reset-then-wait event this never misses a frame that arrived while the caller was busy.
    /// Returns null on timeout.
    /// </summary>
    CameraFrame? WaitForFrameAfter(int slot, long afterSequence, int timeoutMs);

    /// <summary>
    /// The pipeline saw parts without a frame from <paramref name="slot"/> while the other cameras of its trigger group
    /// delivered (first such part at <paramref name="noFrameSince"/>). A camera source re-opens that camera if it has
    /// indeed received nothing since then. Default: nothing (simulated sources).
    /// </summary>
    void RequestReconnect(int slot, string reason, DateTime noFrameSince) { }
}
