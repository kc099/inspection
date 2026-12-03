using System;
using System.Collections.Generic;
using System.IO;

namespace RoboViz;

/// <summary>
/// Where RoboViz reads and writes its settings files: trigger_config.json, camera_slots.json and ui_state.json.
/// <para>
/// When the exe runs from inside the source tree (RoboViz.slnx in one of the folders above it, for example
/// E:\inspection-feature-hardware-trigger\RoboViz\bin\Release\net10.0-windows), the settings folder is the project's
/// Assets folder next to the solution file: &lt;solution folder&gt;\RoboViz\Assets. Debug, Release and RoboViz.Bench
/// then use the same files, and a rebuild or clean never replaces or deletes them. The whole tree can be moved to
/// another drive: the folder is found again from the exe's location.
/// </para>
/// <para>
/// When there is no RoboViz.slnx above the exe (the bin folder copied somewhere on its own), the Assets folder next to
/// the exe is used, as before 2026-12-03.
/// </para>
/// Models (.onnx), the threshold CSVs and background.bmp are still loaded from the Assets folder next to the exe.
/// </summary>
public static class ConfigPaths
{
    public const string SolutionFileName = "RoboViz.slnx";

    /// <summary>Folder holding RoboViz.slnx, or null when the exe does not run from inside the source tree.</summary>
    public static string? SolutionDir { get; }

    /// <summary>The settings folder.</summary>
    public static string Dir { get; }

    /// <summary>Where the settings files were read from before 2026-12-03: the Assets folder next to the exe.</summary>
    public static string ExeAssetsDir { get; } = Path.Combine(AppContext.BaseDirectory, "Assets");

    private static readonly HashSet<string> TakenOver = new(StringComparer.OrdinalIgnoreCase);
    private static readonly object TakeOverLock = new();

    static ConfigPaths()
    {
        SolutionDir = FindSolutionDir(AppContext.BaseDirectory);
        string? projectAssets = SolutionDir == null ? null : Path.Combine(SolutionDir, "RoboViz", "Assets");
        if (projectAssets != null && Directory.Exists(projectAssets))
        {
            Dir = projectAssets;
            CameraManager.LogStartup($"[Settings] settings folder {Dir} (next to {Path.Combine(SolutionDir!, SolutionFileName)})");
        }
        else
        {
            Dir = ExeAssetsDir;
            CameraManager.LogStartup(projectAssets == null
                ? $"[Settings] no {SolutionFileName} above {AppContext.BaseDirectory} - settings folder {Dir} (next to the exe)"
                : $"[Settings] {projectAssets} does not exist - settings folder {Dir} (next to the exe)");
        }
    }

    /// <summary>Nearest folder at or above <paramref name="startDir"/> that holds RoboViz.slnx, or null.</summary>
    public static string? FindSolutionDir(string startDir)
    {
        for (var d = new DirectoryInfo(Path.GetFullPath(startDir)); d != null; d = d.Parent)
            if (File.Exists(Path.Combine(d.FullName, SolutionFileName)))
                return d.FullName;
        return null;
    }

    /// <summary>
    /// Full path of a settings file in the settings folder. On the first call per file, a copy that an older version
    /// left next to the exe is taken over first (see <see cref="TakeOverOldCopy"/>).
    /// </summary>
    public static string Get(string fileName)
    {
        string path = Path.Combine(Dir, fileName);
        if (!string.Equals(Path.GetFullPath(Dir).TrimEnd('\\'), Path.GetFullPath(ExeAssetsDir).TrimEnd('\\'),
                           StringComparison.OrdinalIgnoreCase))
        {
            lock (TakeOverLock)
                if (TakenOver.Add(fileName))
                    TakeOverOldCopy(Path.Combine(ExeAssetsDir, fileName), path);
        }
        return path;
    }

    /// <summary>
    /// Before 2026-12-03 the settings files were read from the Assets folder next to the exe, so bin\Debug and
    /// bin\Release each had their own copy, and the one the line ran with (camera assignments, hand-edited coil
    /// settings) may exist only there. If <paramref name="oldPath"/> exists:
    /// <list type="bullet">
    /// <item>no file at <paramref name="newPath"/> yet: it is copied there;</item>
    /// <item>both exist and differ: the newer one (last write time) is kept at <paramref name="newPath"/>; when that is
    /// the old copy, the file it replaces is kept as &lt;name&gt;.&lt;yyyyMMdd-HHmmss&gt;.bak;</item>
    /// <item>then the old copy is renamed to &lt;name&gt;.moved, so nobody edits a file the program no longer reads.</item>
    /// </list>
    /// No content is deleted in any case. Every step is written to camera_startup.log. Failures are logged, not
    /// thrown: the program then uses what is at <paramref name="newPath"/>.
    /// </summary>
    public static void TakeOverOldCopy(string oldPath, string newPath)
    {
        if (!File.Exists(oldPath)) return;
        try
        {
            string note;
            if (!File.Exists(newPath))
            {
                File.Copy(oldPath, newPath);
                note = $"copied to {newPath}";
            }
            else if (File.ReadAllBytes(oldPath).AsSpan().SequenceEqual(File.ReadAllBytes(newPath)))
            {
                note = $"same content as {newPath}";
            }
            else if (File.GetLastWriteTimeUtc(oldPath) > File.GetLastWriteTimeUtc(newPath))
            {
                string backup = $"{newPath}.{DateTime.Now:yyyyMMdd-HHmmss}.bak";
                File.Copy(newPath, backup);
                File.Copy(oldPath, newPath, overwrite: true);
                note = $"newer than {newPath} and different: copied over it (the replaced file is kept as {Path.GetFileName(backup)})";
            }
            else
            {
                note = $"older than {newPath} and different: NOT used";
            }
            File.Move(oldPath, oldPath + ".moved", overwrite: true);
            CameraManager.LogStartup($"[Settings] old copy {oldPath}: {note}; renamed to {Path.GetFileName(oldPath)}.moved");
        }
        catch (Exception ex)
        {
            CameraManager.LogStartup($"[Settings] could not take over {oldPath} -> {newPath}: {ex.Message}");
        }
    }
}
