using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;

namespace RoboViz;

/// <summary>
/// runtime.log next to the exe: camera and pipeline problems while the line runs (camera errors, lost packets,
/// disconnects and reconnects, cameras missing from a part, inspection failures). Kept across restarts, unlike
/// gpu_init.log, which is rewritten at every start; rolled over to runtime.old.log at 5 MB. The Release build has no
/// Debug output, so this file is where such events can be read on the line PC. Never throws.
/// </summary>
public static class RuntimeLog
{
    private static readonly string LogPath = Path.Combine(AppDomain.CurrentDomain.BaseDirectory, "runtime.log");
    private const long MaxBytes = 5_000_000;
    private static readonly object FileLock = new();
    private static readonly Dictionary<string, (DateTime Last, int Suppressed)> Limits = [];

    public static string FilePath => LogPath;

    public static void Write(string message)
    {
        Debug.WriteLine(message);
        try
        {
            lock (FileLock)
            {
                var fi = new FileInfo(LogPath);
                if (fi.Exists && fi.Length > MaxBytes)
                    File.Move(LogPath, Path.ChangeExtension(LogPath, ".old.log"), overwrite: true);
                File.AppendAllText(LogPath, $"{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff} {message}\n");
            }
        }
        catch { }
    }

    /// <summary>
    /// Write at most once per <paramref name="interval"/> for the same <paramref name="key"/>; the next line written
    /// for that key says how many were left out in between. For events that can repeat on every frame or part.
    /// </summary>
    public static void WriteLimited(string key, TimeSpan interval, Func<string> message)
    {
        int suppressed;
        lock (Limits)
        {
            var now = DateTime.Now;
            if (Limits.TryGetValue(key, out var e) && now - e.Last < interval)
            {
                Limits[key] = (e.Last, e.Suppressed + 1);
                return;
            }
            suppressed = e.Suppressed;
            Limits[key] = (now, 0);
        }
        Write(suppressed > 0 ? $"{message()} (+{suppressed} more like this since the last line)" : message());
    }
}
