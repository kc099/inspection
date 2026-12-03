using System;
using System.Diagnostics;
using MvCameraControl;

namespace RoboViz;

/// <summary>
/// Maps a camera's on-board timestamp clock (DevTimeStamp on each frame) to PC wall-clock time.
/// The camera latches DevTimeStamp when it captures the frame, so the converted value is the moment
/// the part was under the camera - independent of readout, GigE transfer and bitmap conversion on the PC.
///
/// Sync latches the camera clock (GevTimestampControlLatch), reads it back (GevTimestampValue) and pairs
/// it with the PC clock at the midpoint of the latch command round-trip. Camera and PC crystals drift
/// apart by tens of ppm, so the pair is refreshed every few seconds from the grab thread.
/// </summary>
public sealed class CameraClockSync
{
    private const double ResyncIntervalSec = 5.0;

    private readonly int _slot;
    private readonly double _tickFrequency; // camera ticks per second
    private readonly object _lock = new();
    private long _devTicksRef;
    private DateTime _hostTimeRef;
    private long _lastSyncSw;

    private CameraClockSync(int slot, double tickFrequency)
    {
        _slot = slot;
        _tickFrequency = tickFrequency;
    }

    /// <summary>
    /// Returns null if the camera does not expose the GigE timestamp nodes; callers then fall back to
    /// the PC frame-arrival time.
    /// </summary>
    public static CameraClockSync? TryCreate(IDevice device, int slot)
    {
        if (device.Parameters.GetIntValue("GevTimestampTickFrequency", out IIntValue freq) != MvError.MV_OK
            || freq.CurValue <= 0)
        {
            Debug.WriteLine($"[ClockSync] CAM {slot + 1}: GevTimestampTickFrequency unavailable, using PC arrival time");
            return null;
        }

        var sync = new CameraClockSync(slot, freq.CurValue);
        if (!sync.Resync(device))
            return null;

        Debug.WriteLine($"[ClockSync] CAM {slot + 1}: tick frequency {freq.CurValue} Hz");
        return sync;
    }

    public bool Resync(IDevice device)
    {
        var t0 = DateTime.Now;
        long sw0 = Stopwatch.GetTimestamp();
        int result = device.Parameters.SetCommandValue("GevTimestampControlLatch");
        long sw1 = Stopwatch.GetTimestamp();
        if (result != MvError.MV_OK)
        {
            Debug.WriteLine($"[ClockSync] CAM {_slot + 1}: GevTimestampControlLatch failed 0x{result:X}");
            return false;
        }

        if (device.Parameters.GetIntValue("GevTimestampValue", out IIntValue ts) != MvError.MV_OK)
        {
            Debug.WriteLine($"[ClockSync] CAM {_slot + 1}: GevTimestampValue read failed");
            return false;
        }

        double roundTripMs = (sw1 - sw0) * 1000.0 / Stopwatch.Frequency;
        lock (_lock)
        {
            _devTicksRef = ts.CurValue;
            _hostTimeRef = t0.AddMilliseconds(roundTripMs / 2);
            _lastSyncSw = sw1;
        }
        Debug.WriteLine($"[ClockSync] CAM {_slot + 1}: synced (latch round-trip {roundTripMs:F2}ms)");
        return true;
    }

    public void ResyncIfStale(IDevice device)
    {
        long lastSync;
        lock (_lock) { lastSync = _lastSyncSw; }
        if ((Stopwatch.GetTimestamp() - lastSync) / (double)Stopwatch.Frequency >= ResyncIntervalSec)
            Resync(device);
    }

    public DateTime ToHostTime(long devTicks)
    {
        lock (_lock)
        {
            return _hostTimeRef.AddMilliseconds((devTicks - _devTicksRef) * 1000.0 / _tickFrequency);
        }
    }
}
