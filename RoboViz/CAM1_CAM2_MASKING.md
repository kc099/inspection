# How CAM1 and CAM2 find the O-ring (masking & background subtraction)

Both cameras need to turn a raw photo into a black/white **mask** (white = o-ring, black = everything else) before they can measure it. They do this in very different ways.

## Summary table

| | **CAM1** | **CAM2** |
|---|---|---|
| Method file | `OringMeasurement.Measure()` | `OringMeasurement.MeasureCam2()` |
| How it finds the o-ring | Classic image processing (OpenCV) | AI model (YOLO11n-seg) |
| Uses a real background photo? | **No** | **No** (even though one is loaded) |
| What it compares each pixel to | A flat constant brightness value (`24`) | Nothing — the AI model looks at the whole raw image directly |
| Is this "true" background subtraction? | Not really — it's a brightness cutoff, not a captured background | No — the background-subtraction code exists but is never called |
| Fallback if it fails | Otsu auto-threshold (still no background image) | None — just returns "not found" |

## CAM1 — flat-value threshold, not real background subtraction

CAM1's `BuildMask()` ([OringMeasurement.cs:258](Services/OringMeasurement.cs#L258)) does this:

1. Make a fake "background" image that is the exact same brightness (`24`) everywhere.
2. Subtract it from the real photo (`Absdiff`).
3. Anything that differs enough from `24` becomes white (foreground).
4. Clean up the mask (close small holes, remove small noise, keep only the biggest blob).

This works like a light/dark cutoff, not like true background subtraction. True background subtraction would use an actual photo of the empty background so that shadows, dirt, or uneven lighting in the real scene get cancelled out. CAM1 doesn't do that — it just assumes the background is *always* close to brightness `24`.

If this fails to find a clean o-ring shape, CAM1 falls back to `BuildMaskOtsu()` ([OringMeasurement.cs:304](Services/OringMeasurement.cs#L304)), which auto-picks a brightness cutoff instead of using a fixed number — but still no background image involved.

## CAM2 — an AI model looks directly at the raw image

CAM2's `MeasureCam2()` ([OringMeasurement.cs:170](Services/OringMeasurement.cs#L170)) doesn't build a mask with OpenCV at all. It hands the raw photo straight to a trained AI segmentation model (`YOLO11n-seg`), which directly outputs "this is the outer ring" and "this is the inner ring" shapes. No subtraction, no thresholding, no background image needed for this to work.

### The unused background code

There **is** real background-subtraction code written for CAM2 — `BuildMaskCam2()` ([OringMeasurement.cs:371](Services/OringMeasurement.cs#L371)). It:

1. Loads an actual photo of the empty background (`background.bmp`, loaded once at startup via `LoadCam2Background()`).
2. Divides the live image by that background photo (cancels out lighting/vignetting).
3. Thresholds and cleans up the result.

This is the "proper" way to do background subtraction — but **nothing in the app calls `BuildMaskCam2()`**. The background photo gets loaded into memory at startup for no reason; the live pipeline uses the YOLO model instead. It's leftover/dead code from an earlier version of the pipeline.

## Takeaway

- CAM1: real-time brightness cutoff against a fixed number (not a real background), with an auto-threshold fallback.
- CAM2: fully AI-based, no masking math at all — the background-subtraction code and background image are unused leftovers.
