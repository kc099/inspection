using System;
using System.Buffers;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Drawing;
using System.Drawing.Imaging;
using System.IO;
using System.Runtime.InteropServices;
using System.Threading;

namespace RoboViz;

/// <summary>
/// Pixel copy of one captured frame, detached from the source Bitmap so it can be
/// written to disk on another thread while inference keeps using the original.
/// </summary>
public sealed class FrameSnapshot
{
    public required byte[] Buffer { get; init; }   // rented from FrameSaver.Pool
    public required int Width { get; init; }
    public required int Height { get; init; }
    public required int Stride { get; init; }
    public required PixelFormat Format { get; init; }
    public ColorPalette? Palette { get; init; }     // only for indexed (mono) formats
}

/// <summary>
/// Background archiver for every hardware-triggered frame.
///
/// Cost on the inspection thread: one memcpy per frame (~1-3 ms for 2048x1536 RGB)
/// in <see cref="Snapshot"/>, done only while <see cref="Enabled"/> is true.
/// Encoding and disk I/O run on a single BelowNormal-priority thread. The queue is
/// bounded; when it is full (slow disk) new frames are DROPPED, never waited on,
/// so the trigger pipeline is never blocked.
///
/// Files: {RootFolder}\CAM{n}\yyyy-MM-dd\HHmmss_fff_T{group}_CAM{n}.bmp
/// (one folder per camera; the shared HHmmss_fff prefix ties the views of one part together).
/// BMP is used because it needs no CPU-side compression (YOLO geometry runs on CPU).
/// </summary>
public sealed class FrameSaver : IDisposable
{
    private const int QueueCapacity = 32;                     // ~300 MB worst case at 9.4 MB/frame
    private const long MinFreeDiskBytes = 2L * 1024 * 1024 * 1024;  // stop writing below 2 GB free

    internal static readonly ArrayPool<byte> Pool =
        ArrayPool<byte>.Create(maxArrayLength: 64 * 1024 * 1024, maxArraysPerBucket: QueueCapacity * 4);

    private readonly BlockingCollection<(FrameSnapshot Snap, string Path)> _queue =
        new(boundedCapacity: QueueCapacity);
    private readonly Thread _writer;
    private volatile bool _enabled;
    private int _savedCount;
    private int _droppedCount;
    private bool _disposed;

    /// <summary>Toggled from the UI. Checked once per trigger, before inference.</summary>
    public bool Enabled
    {
        get => _enabled;
        set => _enabled = value;
    }

    public string RootFolder { get; set; } =
        Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "CapturedFrames");

    public int SavedCount => Volatile.Read(ref _savedCount);
    public int DroppedCount => Volatile.Read(ref _droppedCount);
    public int PendingCount => _queue.Count;
    public string? LastError { get; private set; }

    public FrameSaver()
    {
        _writer = new Thread(WriterLoop)
        {
            IsBackground = true,
            Priority = ThreadPriority.BelowNormal,
            Name = "FrameSaver",
        };
        _writer.Start();
    }

    /// <summary>
    /// Copy pixel data of each frame into pooled buffers. Must be called before the
    /// frames are handed to inference (GDI+ forbids concurrent LockBits on one Bitmap).
    /// Null frames (and frames that fail to copy) produce null entries.
    /// </summary>
    public static FrameSnapshot?[] Snapshot(Bitmap?[] frames)
    {
        var snaps = new FrameSnapshot?[frames.Length];
        for (int i = 0; i < frames.Length; i++)
        {
            var bmp = frames[i];
            if (bmp == null) continue;

            try
            {
                var fmt = bmp.PixelFormat;
                var data = bmp.LockBits(new Rectangle(0, 0, bmp.Width, bmp.Height), ImageLockMode.ReadOnly, fmt);
                try
                {
                    int stride = Math.Abs(data.Stride);
                    int length = stride * bmp.Height;
                    byte[] buffer = Pool.Rent(length);
                    Marshal.Copy(data.Scan0, buffer, 0, length);
                    snaps[i] = new FrameSnapshot
                    {
                        Buffer = buffer,
                        Width = bmp.Width,
                        Height = bmp.Height,
                        Stride = stride,
                        Format = fmt,
                        Palette = (fmt & PixelFormat.Indexed) != 0 ? bmp.Palette : null,
                    };
                }
                finally
                {
                    bmp.UnlockBits(data);
                }
            }
            catch (Exception ex)
            {
                Debug.WriteLine($"[FrameSaver] Snapshot failed for index {i}: {ex.Message}");
            }
        }
        return snaps;
    }

    /// <summary>
    /// Queue snapshots for writing. Never blocks: if the queue is full the frame is dropped.
    /// Arrays are index-aligned (snapshot i belongs to camera slot slots[i]).
    /// </summary>
    public void Enqueue(FrameSnapshot?[] snaps, DateTime triggerTime, int triggerGroup, int[] slots)
    {
        string day = triggerTime.ToString("yyyy-MM-dd");
        string stamp = triggerTime.ToString("HHmmss_fff");

        for (int i = 0; i < snaps.Length; i++)
        {
            var snap = snaps[i];
            if (snap == null) continue;

            string cam = $"CAM{slots[i] + 1}";
            string name = $"{stamp}_T{triggerGroup}_{cam}.bmp";
            string path = Path.Combine(RootFolder, cam, day, name);
            bool queued = false;
            try
            {
                queued = !_disposed && _queue.TryAdd((snap, path));
            }
            catch (InvalidOperationException) { } // completed during shutdown

            if (!queued)
            {
                Interlocked.Increment(ref _droppedCount);
                Pool.Return(snap.Buffer);
            }
        }
    }

    private void WriterLoop()
    {
        foreach (var (snap, path) in _queue.GetConsumingEnumerable())
        {
            try
            {
                if (!HasFreeSpace(path))
                {
                    Interlocked.Increment(ref _droppedCount);
                    LastError = "Disk almost full - frame not saved";
                    continue;
                }

                Directory.CreateDirectory(Path.GetDirectoryName(path)!);

                var handle = GCHandle.Alloc(snap.Buffer, GCHandleType.Pinned);
                try
                {
                    using var bmp = new Bitmap(snap.Width, snap.Height, snap.Stride, snap.Format,
                        handle.AddrOfPinnedObject());
                    if (snap.Palette != null)
                        bmp.Palette = snap.Palette;
                    bmp.Save(path, ImageFormat.Bmp);
                }
                finally
                {
                    handle.Free();
                }

                Interlocked.Increment(ref _savedCount);
                LastError = null;
            }
            catch (Exception ex)
            {
                Interlocked.Increment(ref _droppedCount);
                LastError = ex.Message;
                Debug.WriteLine($"[FrameSaver] Write failed {path}: {ex.Message}");
            }
            finally
            {
                Pool.Return(snap.Buffer);
            }
        }
    }

    private static bool HasFreeSpace(string path)
    {
        try
        {
            string? root = Path.GetPathRoot(Path.GetFullPath(path));
            return root == null || new DriveInfo(root).AvailableFreeSpace > MinFreeDiskBytes;
        }
        catch
        {
            return true; // unknown drive type (e.g. network share) - just try to write
        }
    }

    /// <summary>Stops accepting frames and gives the writer up to 5 s to flush the queue.</summary>
    public void Dispose()
    {
        if (_disposed) return;
        _disposed = true;
        _queue.CompleteAdding();
        _writer.Join(5000);
    }
}
