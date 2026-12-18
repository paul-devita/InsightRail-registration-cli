# Rail crown detection · C++20 design notes

Companion to `rail_crown.hpp`. The mathematical source is *Automated Rail Crown Detection*, DCRizos File IR-P2-262611-1, November 25, 2026. Section numbers below refer to that document. These are contracts for a first implementation.

## The two quantities the code must keep straight

Imagine taking a cross section of the rail at every longitudinal station. At each station, ask **where across the rail is the top?** The answer is a transverse coordinate, in mm. Putting those answers in row order gives the path `path_y_mm`. Now ask **what height should represent the rail at this station?** The default answer is a median of measured heights near the path. Putting those answers in row order gives the longitudinal elevation profile. A lateral position inferred from a curve can lie between columns even when every height used in the final measurement comes directly from a pixel.

The four public operations are free functions. Each owns its output and borrows its inputs for the duration of the call. The eight functions in `detail` describe implementation boundaries. They can move into a single source file without affecting callers. The numerical solver stays there too. Eigen's column-pivoted QR would fit the existing C++ stack.

## Input and numerical contract · §§2, 10

- Supply an organized rectangular height map. For an unorganized XYZ cloud, defining a grid and handling multiple or missing points in a cell is an upstream decision. For a TIFF or registered height buffer, the upstream adapter is responsible for decoding, calibrating to mm, rotating once into rail coordinates, cropping the common AOI, and transposing if required. If the source uses a validity bitmap, check it **before reading the corresponding raw height**. Emit a quiet NaN for that cell. Preserve the calibration and preprocessing configuration with the dataset.
- For row i and column j, use x = i Δx and y = (j − (Nᵧ−1)/2) Δy. Do the subtraction in floating point. With four columns and Δy = 1 mm, the coordinates are −1.5, −0.5, +0.5, +1.5 mm. There is no zero column on that grid.
- At public boundaries, check nonempty dimensions, a representable rows × columns equal to the span length, finite positive spacings, and representable physical extents. Spans must refer to live contiguous data. Check path lengths, finite path coordinates, and common geometry before indexing. A common physical rail origin and orientation are caller-supplied facts. They cannot be inferred from matching array sizes.
- Require finite settings. Widths, filter lengths, Huber and Hampel thresholds, and IRLS tolerance are positive. Maximum deviations and shift bounds may be zero. Minimum fit samples must be at least three and the iteration cap at least one. Minimum R² is at most one, minimum correlation lies in [−1,1], and coverage lies in [0,1]. Guard mm-to-index conversions before casting. A window longer than the scan simply covers its available samples.
- Public input contract violations throw `std::invalid_argument`. Expected data failures have values in the API. An all-missing detection produces `std::nullopt`, a rejected row has no accepted peak, an unusable alignment applies zero shift, and a rejected profile has an empty cleaned elevation vector. Allocation failures propagate. Compute results in local storage before returning them.
- In these contracts, a median ignores missing inputs when specified. For an even number of retained values it averages the two middle values. A median over zero heights is NaN. Undefined scalar fit statistics use `std::optional` so callers have to distinguish them from zero.

## Public functions

### 1. `detectCrown` · §§3–6

**Question answered:** Where should a path following this rail run? Compute a representative cross section, identify its global crown, fit each transverse row around that common center, and smooth the accepted row positions along x. The output preserves three distinct pieces of evidence: the global peak, each row's fit and acceptance, and the path actually selected. A smoothed coordinate at a rejected row is a position inferred from other stations. Its presence does not turn that row into an accepted fit.

With `follow_crown = false`, the path is constant at the global y. The proposed implementation still evaluates the local fits, which permits fitted-apex diagnostics. A single finite pixel permits a discrete global location. Whether the resulting elevation profile has enough coverage is a separate decision in `cleanProfile`.

### 2. `makeReference` · §§8.1, 10, 12

**Question answered:** Which physical path have we agreed to reuse? Resample the detected or loaded path onto the first scan's physical x stations, then add the approved manual displacement to every y. For example, +0.4 mm moves a center at −1.2 mm to −0.8 mm. Store those accepted positions and the first scan's original column-median signature. The signature describes the measured rail and receives no manual displacement.

Extract the first profile using the returned `accepted_y_mm`. On reload, an already-offset trajectory takes a zero additional offset. The ±3 mm rule constrains local crown following before acceptance. Reapplying that clamp after the manual offset would silently undo part of an approved translation. An empty extraction band near an AOI edge is handled by `extractProfile`. This function accepts a saved path directly, so the first scan need not undergo crown fitting when an accepted path already exists.

### 3. `alignReference` · §§8.1–8.2

**Question answered:** Has the rail shifted sideways in this scan as a whole? Compute the current transverse signature and compare it with the stored one using `estimateShift`. Evaluate the accepted path at the current longitudinal stations, then add that one shift to every center. If the inferred translation is +0.6 mm, a center at −0.8 mm becomes −0.2 mm everywhere that the accepted path was −0.8 mm. The shape of the path is preserved.

Two scans may have different row counts when their physical x extents agree. The proposed interface requires the same transverse column count, spacing, center and orientation for signature correlation. A different transverse grid would require an explicit upstream conversion. The output includes both the applied shift and the best available correlation, including a finite score that failed the threshold.

### 4. `extractProfile` · §§7, 9

**Question answered:** What elevation do the selected pixels actually measure? For row i, retain finite pixels satisfying |yⱼ − path[i]| ≤ band_width/2, including the boundaries. With the 5 mm default and a center at 1 mm, the closed band is [−1.5, 3.5] mm. Save its median, or NaN for an empty band. A subpixel center changes which columns lie inside the band. There is no vertical interpolation here.

By default the selected elevation is the band median. Supplying local fits from the same scan chooses the accepted raw vertex height on successful rows and the band median elsewhere. This evaluates the apex at the **raw local vertex**, even when smoothing moved the extraction center. An accepted fit can supply an elevation even if the measured band is empty. Apply `cleanProfile` to the selected elevations. Keep the raw band medians available for comparison.

For an ideal, continuously and uniformly sampled parabola z(y) = zₘₐₓ + a(y−y꜀)² centered in a band of full width W, half of the band lies within W/4 of its center. Its median height is therefore zₘₐₓ + aW²/16. With a = −0.02/mm and W = 5 mm, the band median lies 0.03125 mm (31.25 µm) below the apex. This example explains how a curvature change can alter the measured median even if the apex height stays fixed.

## Implementation functions

### 5. `representativeProfile` · §3.1, Eq. 6

Fix one transverse column j and take the median of its finite heights across all longitudinal rows. Repeat independently for each column. For [10.0, 10.1, missing, 40.0] mm, the result is 10.1 mm. An isolated tall spike contributes one observation to the ordering. It cannot pull the median toward 40 the way it would pull the mean. Retain empty columns as NaN so every output index still refers to its original physical y. Both global localization and reference alignment consume this same statistic.

My interpretation, updated for row and column understanding: fix one transverse y positoon 

### 6. `locateGlobalCrown` · §§3.2–3.4, 4.5

Find the highest finite column median. Its coordinate y₀ is the discrete seed. Collect finite samples within ±20 mm of y₀ by default. If fewer than the minimum are present, expand to the entire finite representative profile. This expansion happens only for the global fit.

For z(y) = ay²+by+c the slope is 2ay+b. Setting that slope to zero gives yᵥ = −b/(2a). The second derivative is 2a. If a < 0 the curve bends downward and the vertex is a maximum. Its elevation is zᵥ = c−b²/(4a), equivalently z(yᵥ). A curve such as 10−0.02(y−1.25)² peaks at y = 1.25 mm, even on a 1 mm column grid.

Use the fitted peak only when a < 0, |a| > 10⁻¹⁵, the vertex and height are finite, and the vertex is within the **whole AOI's sampled transverse extent**. Otherwise return the discrete seed and its measured height. Retain global fit quality whenever a solve succeeded. Section 4.5 gives no global R² rejection threshold.

### 7. `fitQuadratic` · §§3.4, 4.1–4.4

Each input pair (yⱼ,zⱼ) contributes one linear equation in three unknown coefficients. The design matrix row is [yⱼ², yⱼ, 1]. Multiplying it by β = [a,b,c]ᵀ predicts a height. The **residual** rⱼ is measured height minus predicted height.

1. Solve the ordinary least-squares problem for the initial β. It minimizes the sum of squared residuals. Use a rank-revealing least-squares solver on the design matrix. Three distinct positions are necessary for three coefficients; reject numerically rank-deficient solves as well.
2. For the current β, calculate m = median(r) and MAD = median(|rⱼ−m|). MAD measures typical residual spread while limiting the effect of a few bad heights. Set s = max(1.4826 MAD, double machine epsilon).
3. The Huber weight is 1 when |rⱼ| ≤ h s and h s / |rⱼ| otherwise, with h = 1.35 by default. Thus an error three times the threshold gets weight 1/3. Use the absolute **raw residual** here. Centering at m belongs to the MAD calculation.
4. Multiply each design row **and its measured height** by √wⱼ and solve again. Squaring the transformed residual gives wⱼrⱼ², the intended objective. Recompute residuals and weights after every update. This is iteratively reweighted least squares (IRLS).
5. Stop after an update if ‖β_new−β_old‖₂ ≤ tol × max(1, ‖β_old‖₂), or after 30 updates by default. Apply this test in the stated physical-y coefficient basis if the solver uses an internal change of coordinates. A failed or nonfinite required solve yields no fit.
6. Using the final curve and **all original fit samples with equal weight**, compute SSE = Σrⱼ², SST = Σ(zⱼ−mean(z))², RMS = √(SSE/m_count) in mm, and R² = 1−SSE/SST. RMS measures typical vertical error in height units. R² compares the error to the spread around a constant mean height. R² can be negative and is undefined for effectively zero SST. A spike given little influence during fitting can still reduce the reported R² and cause local rejection.
### 8. `locateLocalCrown` · §5

At a single longitudinal row, take the finite samples within the inclusive ±8 mm default window around the same global y. Fit them using `fitQuadratic`. Using the same center for every fit prevents a bad result in one row from moving the fitting window for the next row.

Accept the raw vertex only if **all** of the following hold: at least seven valid points by default, a < 0 and |a| > 10⁻¹⁵, finite vertex and apex, finite R² ≥ 0.80, and |yᵥ − y_global| ≤ 3 mm. The default accepts exactly seven samples, R² exactly 0.80, and a deviation of exactly 3 mm. A 3.1 mm deviation is a rejection, even with R² = 0.99. Save the valid count and any solved fit for inspection. An absent accepted peak is a gap for smoothing. The document specifies the AOI vertex gate for the global fit; the local gate uses displacement from the global crown.

### 9. `smoothTrajectory` · §6

Convert the 25 mm smoothing length into an odd number of longitudinal samples: N = max(3, round(length/Δx)), then increment an even N. At Δx = 0.05 mm, this gives 501. Use a centered window with N/2 rounded down on either side. Truncate at the scan boundaries and take the median of **accepted raw y values** in that window. An empty window yields a gap.

Linearly interpolate gaps between finite smoothed positions. A station halfway between 0.4 and 1.0 mm gets 0.7 mm. Before the first or after the last finite position, use the nearest finite endpoint. Finally clip the path to [y_global−D, y_global+D]. When following is off or fewer than two **raw local fits** were accepted, return a constant global path immediately. This check occurs before smoothing: one accepted row could otherwise populate many overlapping median windows.

### 10. `resamplePath` · §§10, 12

Each stored y value has a physical x coordinate. To obtain y at an intermediate target x, take the two bracketing source stations and their fractional distance t = (x−x₀)/(x₁−x₀); the interpolated y is (1−t)y₀ + ty₁. A 3-row path with Δx = 1 mm and a 5-row target with Δx = 0.5 mm both span 0 through 2 mm, so the new stations have a physical meaning. Two 3-row grids with spacings 1 mm and 2 mm cover different lengths and must not be treated as equivalent.

Require the same longitudinal origin/direction and matching endpoint extents (rows−1)Δx within floating-point tolerance. Copy identical grids directly. A singleton can be copied to a singleton at the same origin. Reject extrapolation to a different physical AOI. This applies both to loading a saved path for the first scan and to using the reference on a later scan.

### 11. `estimateShift` · §8.2

Interpolate missing signature heights along y, extend endpoints by their nearest finite value, subtract each signature's median, and divide by its population standard deviation. A signature with fewer than two finite observations or zero usable scale contributes no reliable shift. Search integer lags ℓ from −L to +L where L = round(max_shift/Δy), restricted to overlaps that exist. For each lag form pairs (current[j+ℓ], reference[j]) without wrapping the indices.

Compute **Pearson correlation on the overlap**: subtract each overlap's own mean, sum the products of the centered values and divide by the product of their Euclidean norms. A flat overlap or an overlap shorter than two has undefined correlation. Positive lag means the current feature sits at a larger column index. If reference column 10 matches current column 12 at Δy = 0.25 mm, the integer correction is **+0.50 mm**.

Choose the largest finite correlation. If none exists or the best is below 0.80 by default, return zero shift. At an interior winning lag use its finite neighbors ρ₋, ρ₊ and peak ρ₀ to estimate the fractional correction

    δ = 0.5 (ρ₋ − ρ₊) / (ρ₋ − 2ρ₀ + ρ₊).

Three samples define a parabola locally; δ is the location of its vertex relative to the integer peak. Use it only with a sufficiently nonzero denominator and finite |δ| ≤ 1. Otherwise retain the integer lag. Return (ℓ+δ)Δy, with δ = 0 when refinement is unavailable, and retain the measured integer-peak score for QC. The document calls ±2 mm *nominal*: rounding to integer lags can place a boundary lag slightly beyond the nominal physical limit. A strict physical cap would change this rule.

### 12. `cleanProfile` · §9

Count the finite heights in the original selected elevation series. Reject if count < 2 or count/rows < 0.70 by default. For instance, seven finite values out of ten pass the coverage gate, while six fail even if interpolation could fill the other four. For an accepted scan, fill interior gaps by linear interpolation along x; the proposed endpoint convention uses the nearest finite height.

Run the isolated-spike Hampel filter on that completed series. At each row i, find the rolling median mᵢ over the 3 mm window. Then take the following steps in order, using an unchanged input series until all replacements have been decided:

1. Form dₖ = |pₖ − mₖ| at **each sample's own** rolling median.
2. At i, find sᵢ = 1.4826 median(dₖ in the window of i). This follows the specific nested rolling statistic printed in §9.
3. Mark a candidate if sᵢ > 0 and |pᵢ−mᵢ| > 4sᵢ by default.
4. Replace pᵢ with mᵢ only when it is an isolated candidate. Preserve adjacent candidate runs. A zero local scale leaves the sample unchanged, including a spike on a perfectly flat background if its local scale is zero.

Interpolation and spike replacement affect the cleaned elevation output. The recorded coverage and band medians retain the original measurement evidence.

## Calling the module

Default frozen-reference comparison (the enclosing function supplies the calibrated views `first` and `current`):

```cpp
using namespace rail_crown;
Settings settings;
auto detection = detectCrown(first, settings);
if (!detection) {
    return;  // No finite reference height.
}
const auto reference = makeReference(first, {detection->path_y_mm, first.dx_mm});
const auto first_profile = extractProfile(first, reference.accepted_y_mm, settings);
if (first_profile.elevation_mm.empty()) {
    return;  // Reference profile failed coverage.
}
const auto aligned = alignReference(current, reference, settings);
const auto current_profile = extractProfile(current, aligned.path_y_mm, settings);
// An empty current_profile.elevation_mm records a rejected scan.
```

If an accepted path already exists, pass it and its spacing directly to `makeReference` and omit `detectCrown`. For independent detection, run `detectCrown` on each scan and extract on its own `path_y_mm`. To select §7.3 fitted-apex extraction for that scan, call `extractProfile(map, d.path_y_mm, settings, d.local)` where `d` is its successful detection. Frozen comparisons use band medians on both the first and subsequent scans. Independent fit diagnostics can be computed on demand without changing the frozen path.

For QC, keep the path actually used, the accepted reference, the applied shift and correlation, global fallback/fit quality, original profile coverage, and the exact settings, strategy, extraction choice, manual offset and input geometry. From each `LocalCrown` you can report fitted apex, accepted/rejected counts, and vertical second derivative 2a (also the signed geometric curvature at the horizontal apex). For each accepted row with a finite band median, subtract that median from the fitted apex to compare the two height measurements before cleanup. Local fit acceptance uses total longitudinal rows as its denominator. These values require no additional mathematical stage.

## Decisions to review against the source implementation

| Underspecified case | Proposed first-version behavior |
|---|---|
| Global window expanded, but fewer than seven finite samples exist in the entire profile | Use the discrete maximum. Section 3.3 gives the expansion rule and §11 lists seven as the minimum. Retain no fit when the expanded data still miss that minimum. |
| Equal discrete maxima or equal lag scores | Choose the lowest column for equal heights. For equal correlations prefer the smallest absolute lag, then the lower signed lag. |
| “Effectively zero” SST and near-zero correlation refinement denominator | Use explicit scale-aware tolerances. One starting choice for SST is RMS height spread ≤ machine epsilon × max(1 mm, largest absolute input height). For the dimensionless correlation denominator, use an absolute threshold of 8 × double epsilon. Compute spreads from centered differences. |
| Matching physical grids | Use a small roundoff allowance for mm equality, e.g. 8 × double epsilon × max(1 mm, absolute magnitudes compared). A real origin, orientation or coverage change belongs in upstream geometry. |
| Gap and filter boundaries not fully specified in §§8–9 | Extend finite endpoints during signature/profile interpolation; use nearest-integer rounding with positive half ties upward. Use the same odd-window conversion and truncated end windows for Hampel as for path smoothing. |
| Meaning of “neighbors similarly extreme” in §9 | Use each neighbor's own candidate flag, computed before replacement. Require two neighbors to replace a point, leaving the two endpoints untouched. |
| Failure of a numerical fit | Use the discrete peak globally or reject the affected row locally. Preserve the last full-rank update when the IRLS iteration cap is reached normally. |

These choices isolate the places where two correct-looking implementations could disagree on the same input.
