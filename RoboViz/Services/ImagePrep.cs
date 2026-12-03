using System;
using System.Drawing;
using System.Drawing.Imaging;
using System.Runtime.InteropServices;
using OpenCvSharp;

namespace RoboViz;

/// <summary>
/// Frame conversion and model-input preparation shared by the inspection pipeline.
///
/// Hikrobot Mono8 frames arrive as 8bpp indexed bitmaps with a grey palette. The previous code converted
/// every frame to 32bpp ARGB (new Bitmap(src), ~13-23 ms per frame) before using it. Here frames stay in their
/// native format and become an OpenCV Mat with a single memcpy. Model inputs are pixel-identical to before.
/// </summary>
public static class ImagePrep
{
    public const int ModelW = 512;
    public const int ModelH = 384;

    /// <summary>
    /// Copy a bitmap into a Mat: CV_8UC1 for 8bpp grey-palette frames, otherwise CV_8UC3 (BGR).
    /// </summary>
    public static Mat ToMat(Bitmap bmp)
    {
        if (bmp.PixelFormat == PixelFormat.Format8bppIndexed && HasGreyPalette(bmp))
            return CopyToMat(bmp, PixelFormat.Format8bppIndexed, MatType.CV_8UC1, 1);

        if (bmp.PixelFormat == PixelFormat.Format24bppRgb)
            return CopyToMat(bmp, PixelFormat.Format24bppRgb, MatType.CV_8UC3, 3);

        if (bmp.PixelFormat is PixelFormat.Format32bppArgb or PixelFormat.Format32bppRgb or PixelFormat.Format32bppPArgb)
        {
            // PArgb is read through LockBits as Argb, so GDI+ un-premultiplies; opaque camera frames are unaffected.
            using var bgra = CopyToMat(bmp, PixelFormat.Format32bppArgb, MatType.CV_8UC4, 4);
            var bgr = new Mat();
            Cv2.CvtColor(bgra, bgr, ColorConversionCodes.BGRA2BGR);
            return bgr;
        }

        // Anything else (e.g. colour-palette indexed): let GDI+ convert to 24bpp.
        return CopyToMat(bmp, PixelFormat.Format24bppRgb, MatType.CV_8UC3, 3);
    }

    /// <summary>
    /// Deep copy that keeps the source pixel format (and palette). Bitmap.Clone() can share pixel memory
    /// with the source, which is unsafe once the camera grab thread disposes the original.
    /// </summary>
    public static Bitmap DeepCopy(Bitmap src)
    {
        var fmt = src.PixelFormat;
        if (fmt is not (PixelFormat.Format8bppIndexed or PixelFormat.Format24bppRgb or PixelFormat.Format32bppArgb
                        or PixelFormat.Format32bppRgb))
            return new Bitmap(src);

        var dst = new Bitmap(src.Width, src.Height, fmt);
        if ((fmt & PixelFormat.Indexed) != 0)
            dst.Palette = src.Palette;

        var rect = new Rectangle(0, 0, src.Width, src.Height);
        var s = src.LockBits(rect, ImageLockMode.ReadOnly, fmt);
        var d = dst.LockBits(rect, ImageLockMode.WriteOnly, fmt);
        try
        {
            int rowBytes = Math.Min(Math.Abs(s.Stride), Math.Abs(d.Stride));
            unsafe
            {
                for (int y = 0; y < src.Height; y++)
                    Buffer.MemoryCopy((byte*)s.Scan0 + (long)y * s.Stride, (byte*)d.Scan0 + (long)y * d.Stride, rowBytes, rowBytes);
            }
        }
        finally
        {
            src.UnlockBits(s);
            dst.UnlockBits(d);
        }
        return dst;
    }

    /// <summary>
    /// Produce the 512x384 Mask R-CNN input:
    ///   2048x1536 (CAM3/CAM4): 4x4 block average with integer truncation, done on the native frame (~1 ms).
    ///     (Training rounds instead: about half the pixels are 1 grey level lower here, never more.)
    ///   anything else (e.g. 2448x2048 CAM1/CAM2): letterbox, scale min(512/W, 384/H), centred on black, shrunk with
    ///     <paramref name="trainingResize"/> = true: OpenCV INTER_AREA, the resize the training images are built
    ///       with (trainer_common.fit_image, handling "roboviz"), so the model sees what it was trained on.
    ///     <paramref name="trainingResize"/> = false: GDI+ HighQualityBicubic, the earlier RoboViz resize. It is
    ///       ~8% sharper than the training images; on CAM2 that alone raised false alarms on good Model 1 parts from
    ///       11 to 20 of 76 (2026-12-02). Drawing straight from the 8bpp frame gives the same bytes as drawing from
    ///       its 32bpp copy, so the old 32bpp conversion is skipped.
    /// Do not call concurrently on the same Bitmap from two threads (GDI+ restriction).
    /// </summary>
    public static Mat PrepareMaskRcnnInput(Bitmap raw, bool trainingResize = false)
    {
        if (raw.Width == ModelW * 4 && raw.Height == ModelH * 4)
        {
            using var frame = ToMat(raw);
            return Bin4x4(frame);
        }

        double scale = Math.Min((double)ModelW / raw.Width, (double)ModelH / raw.Height);
        int fittedW = Math.Max(1, (int)Math.Round(raw.Width * scale));
        int fittedH = Math.Max(1, (int)Math.Round(raw.Height * scale));
        int offsetX = (ModelW - fittedW) / 2;
        int offsetY = (ModelH - fittedH) / 2;

        if (trainingResize)
        {
            using var frame = ToMat(raw);
            using var small = new Mat();
            Cv2.Resize(frame, small, new OpenCvSharp.Size(fittedW, fittedH), 0, 0, InterpolationFlags.Area);
            var canvas = new Mat(ModelH, ModelW, frame.Type(), Scalar.All(0));
            using (var roi = new Mat(canvas, new OpenCvSharp.Rect(offsetX, offsetY, fittedW, fittedH)))
                small.CopyTo(roi);
            return canvas;
        }

        using var resized = new Bitmap(ModelW, ModelH, PixelFormat.Format24bppRgb);
        using (var g = Graphics.FromImage(resized))
        {
            g.Clear(Color.Black);
            g.InterpolationMode = System.Drawing.Drawing2D.InterpolationMode.HighQualityBicubic;
            g.PixelOffsetMode = System.Drawing.Drawing2D.PixelOffsetMode.HighQuality;
            g.DrawImage(raw, offsetX, offsetY, fittedW, fittedH);
        }
        return ToMat(resized);
    }

    /// <summary>
    /// GDI+ HighQualityBilinear stretch to <paramref name="w"/> x <paramref name="h"/> (24bpp), exactly as the
    /// YOLO contour input was always produced. Same GDI+ threading restriction as above.
    /// </summary>
    public static Mat ResizeGdiBilinear(Bitmap raw, int w, int h)
    {
        using var resized = new Bitmap(w, h, PixelFormat.Format24bppRgb);
        using (var g = Graphics.FromImage(resized))
        {
            g.InterpolationMode = System.Drawing.Drawing2D.InterpolationMode.HighQualityBilinear;
            g.PixelOffsetMode = System.Drawing.Drawing2D.PixelOffsetMode.HighQuality;
            g.DrawImage(raw, 0, 0, w, h);
        }
        return ToMat(resized);
    }

    /// <summary>
    /// Fill an NCHW float buffer (RGB order, values /255) from a 1- or 3-channel (BGR) 8-bit Mat.
    /// A grey Mat fills all three planes with the same value, exactly like a grey frame converted to RGB.
    /// </summary>
    public static void FillPlanarRgb(Mat img, float[] buffer)
    {
        int w = img.Width, h = img.Height, plane = w * h;
        if (buffer.Length < plane * 3)
            throw new ArgumentException($"buffer too small for {w}x{h}");

        int ch = img.Channels();
        long step = img.Step();
        unsafe
        {
            byte* basePtr = (byte*)img.Data;
            fixed (float* dst = buffer)
            {
                float* r = dst, g = dst + plane, b = dst + 2 * plane;
                for (int y = 0; y < h; y++)
                {
                    byte* row = basePtr + y * step;
                    int o = y * w;
                    if (ch == 1)
                    {
                        for (int x = 0; x < w; x++)
                        {
                            float v = row[x] / 255f; // division (not *1/255) to match the previous code bit-for-bit
                            r[o + x] = v; g[o + x] = v; b[o + x] = v;
                        }
                    }
                    else
                    {
                        for (int x = 0; x < w; x++)
                        {
                            byte* p = row + x * 3;
                            r[o + x] = p[2] / 255f;
                            g[o + x] = p[1] / 255f;
                            b[o + x] = p[0] / 255f;
                        }
                    }
                }
            }
        }
    }

    /// <summary>Grey (CV_8UC1) view of a frame Mat: returns the Mat itself or a new BGR->grey conversion.</summary>
    public static Mat ToGray(Mat src, out bool isNew)
    {
        if (src.Channels() == 1) { isNew = false; return src; }
        var gray = new Mat();
        Cv2.CvtColor(src, gray, ColorConversionCodes.BGR2GRAY);
        isNew = true;
        return gray;
    }

    /// <summary>3-channel BGR copy of a frame Mat (for drawing coloured overlays).</summary>
    public static Mat ToBgr(Mat src)
    {
        var bgr = new Mat();
        if (src.Channels() == 1) Cv2.CvtColor(src, bgr, ColorConversionCodes.GRAY2BGR);
        else src.CopyTo(bgr);
        return bgr;
    }

    // ── helpers ────────────────────────────────────────────────────────────

    private static bool HasGreyPalette(Bitmap bmp)
    {
        var entries = bmp.Palette.Entries;
        if (entries.Length < 256) return false;
        for (int i = 0; i < 256; i++)
        {
            var c = entries[i];
            if (c.R != i || c.G != i || c.B != i) return false;
        }
        return true;
    }

    private static Mat CopyToMat(Bitmap bmp, PixelFormat lockFormat, MatType type, int bytesPerPixel)
    {
        var mat = new Mat(bmp.Height, bmp.Width, type);
        var data = bmp.LockBits(new Rectangle(0, 0, bmp.Width, bmp.Height), ImageLockMode.ReadOnly, lockFormat);
        try
        {
            int rowBytes = bmp.Width * bytesPerPixel;
            long dstStep = mat.Step();
            unsafe
            {
                byte* dst = (byte*)mat.Data;
                for (int y = 0; y < bmp.Height; y++)
                    Buffer.MemoryCopy((byte*)data.Scan0 + (long)y * data.Stride, dst + y * dstStep, rowBytes, rowBytes);
            }
        }
        finally
        {
            bmp.UnlockBits(data);
        }
        return mat;
    }

    /// <summary>4x4 block average with integer truncation (sum / 16), per channel.</summary>
    private static Mat Bin4x4(Mat src)
    {
        int ch = src.Channels();
        int outW = src.Width / 4, outH = src.Height / 4;
        var dst = new Mat(outH, outW, src.Type());
        long sStep = src.Step(), dStep = dst.Step();
        unsafe
        {
            byte* s = (byte*)src.Data;
            byte* d = (byte*)dst.Data;
            for (int oy = 0; oy < outH; oy++)
            {
                byte* r0 = s + (oy * 4) * sStep;
                byte* r1 = r0 + sStep, r2 = r1 + sStep, r3 = r2 + sStep;
                byte* drow = d + oy * dStep;
                for (int ox = 0; ox < outW; ox++)
                {
                    int bx = ox * 4 * ch;
                    for (int c = 0; c < ch; c++)
                    {
                        int sum = 0;
                        for (int dx = 0; dx < 4; dx++)
                        {
                            int i = bx + dx * ch + c;
                            sum += r0[i] + r1[i] + r2[i] + r3[i];
                        }
                        drow[ox * ch + c] = (byte)(sum / 16);
                    }
                }
            }
        }
        return dst;
    }
}
