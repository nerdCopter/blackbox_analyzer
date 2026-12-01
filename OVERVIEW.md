## Code Overview and Step Response Calculation

## Table of Contents
- [Code Overview and Step Response Calculation](#code-overview-and-step-response-calculation)
  - [Configuration](#configuration)
  - [Core Functionality](#core-functionality)
  - [RC Command Step Detection](#rc-command-step-detection)
  - [Stick Position Distribution](#stick-position-distribution)
  - [Filtering Delay Calculation](#filtering-delay-calculation)
  - [Enhanced Cross-Correlation Method (Primary Implementation)](#enhanced-cross-correlation-method-primary-implementation)
  - [Implementation Details](#implementation-details)
  - [Filter Response Curves](#filter-response-curves)
  - [Filter Group Delay](#filter-group-delay)
  - [Bode Plot Analysis (Optional)](#bode-plot-analysis-optional)
  - [Output and Tuning Recommendations](#output-and-tuning-recommendations)
    - [Scope: Tuning Workflow](#scope-tuning-workflow)
  - [Optimal P Estimation (Optional, Experimental)](#optimal-p-estimation-optional-experimental)
  - [Step-Response Comparison with Other Analysis Tools](#step-response-comparison-with-other-analysis-tools)
    - [Compared to PIDtoolbox/Matlab (PTstepcalc.m)](#compared-to-pidtoolboxmatlab-ptstepcalcm)
    - [Compared to PlasmaTree/Python (PID-Analyzer.py)](#compared-to-plasmatreepython-pid-analyzerpy)

The Rust program processes Betaflight/EmuFlight Blackbox BBL, BFL, or CSV logs to generate various plots. Here's a concise overview:

### Configuration

All analysis parameters, thresholds, plot dimensions, and algorithmic constants are centrally defined in `src/constants.rs`, making the implementation highly configurable for different analysis needs and flight controller characteristics.

### Core Functionality

1.  **Argument Parsing (`src/main.rs`):**
    * Parses command-line arguments: input CSV/BBL/BFL file(s), an optional `--dps` parameter (requires a numeric threshold value for detailed step response plots with low/high split), an optional `--output-dir` for specifying the output directory, and plot-selection flags (`--core` [default], `--extended`, `--step`, `--bode`, `--desync`).
    * Additional options include `--help` and `--version` for user assistance.
    * The `--output-dir` parameter now requires a directory path when specified. If omitted, plots are saved in the source folder (input file's directory).
    * Handles multiple input files. Output names never get a source-folder prefix. Within one output folder, an input holding the same bytes as an earlier one (under any file name) is the same log and is skipped with a note (also before `--estimate-optimal-p` profiling, so it counts once); a different log that shares a file name gets a numeric suffix (`name_2`). Each input path is processed once: a repeated argument, a path found twice, a BBL named both directly and through its folder, and a path already analyzed this run.
    * **BBL input expansion (`src/data_input/bbl_reader.rs`):** a `.bbl`/`.BBL` input (or its `.bfl`/`.BFL` synonym — the raw SD-card filename some flight controllers use for the same binary log format) is decoded via the `bbl_parser` crate and exported to a scratch CSV/`.headers.csv` pair per flight, reusing the existing CSV parser unchanged instead of duplicating its motor/eRPM channel-alignment logic. A multi-flight `.bbl`/`.bfl` expands to multiple entries (matching the `.01.csv`/`.02.csv` convention). Output defaults to the source file's own folder, not the scratch directory; scratch files are removed after that file's own processing.
    * **Expansion timing (`BblExpansionOptions.eager`):** by default, a `.bbl`/`.bfl`'s decode+export is deferred until immediately before its own `process_file` call, so a multi-file run reads and processes one file at a time — the same file-by-file order a plain `.csv` batch already has — instead of exporting every `.bbl`/`.bfl` up front. `--estimate-optimal-p` forces eager expansion instead: its aircraft-grouping/torque-inertia-profiling phase needs every flight's real file materialized before any of that group can be processed, which is an existing, unrelated two-phase requirement (present for `.csv` input too) that predates BBL support.
    * `bbl_parser`'s low-value-flight heuristic (too short / low data density / minimal gyro activity — ground tests, arm checks) is applied per flight; `-F`/`--force-export` overrides it, matching `bbl_parser`'s own CLI flag. A per-flight export failure is skipped, not fatal to sibling flights in the same `.bbl`/`.bfl`.
    * `--keep` writes flight CSV/`.headers.csv` directly to the resolved output location (source folder, or `-O`/`--output-dir`) instead of the scratch directory, and skips the scratch-cleanup pass entirely — the exported files persist as a normal side effect, matching what a manual `bbl_parser` CLI export would produce. A later `--keep` run uses the matching CSV/`.headers.csv` pairs already in that location (a colliding stem must carry its own tag; a CSV is used with or without its `.headers.csv`) instead of decoding again; `-F`/`--force-export` re-extracts and overwrites. An interrupted or forced export is not detected, so `-F` is also the way to refresh it.

2.  **File Processing (`src/main.rs:process_file`):**
    * For each input CSV:
        * **Path Setup:** Determines input and output paths.
        * **Data Parsing (`src/data_input/log_parser.rs:parse_log_file`):** Reads the CSV, extracts log data (time, gyro, setpoint, F-term, etc.), sample rate, and checks for the presence of essential data headers.
        * **Time-Window Trim (optional `--start`/`--end`):** When either flag is given, rows outside the requested window (seconds relative to the start of the log) are dropped from the in-memory dataset before any analysis or plot runs, so every module — step response, gyro/motor/D-term analysis — sees only the trimmed subset. Motor Desync Detection is the one exception: it also receives the full untrimmed dataset for its baseline statistics (see the note below). Useful for zooming into a short event (e.g. a brief motor desync near the end of a long log) that a full-log plot would render too small to read. Trimmed output filenames get a `_trimSs-Es` suffix to avoid colliding with a full-log run; the report's Metadata section records the applied window and row count. See README.md's "Time-Window Trim: How To Pick `--start`/`--end`" for the recommended workflow and a worked desync example.
            * **Motor Desync Detection baseline uses the full log (fixed, IT #182):** `detect_motor_desync` (`src/plot_functions/motor_desync.rs`) takes the full, untrimmed log plus the trim window separately. Every baseline/threshold — `detect_de_facto`'s own-motor high-command baseline (`MOTOR_DESYNC_MIN_BASELINE_SAMPLES` samples elsewhere in the *full* log), `detect_possible`'s 90th-percentile eRPM reference, `detect_fallback`'s 97th-percentile tracking-error threshold — is computed from the full log regardless of `--start`/`--end`, so it can't shrink or shift with a tight trim. Only which flagged events get reported is restricted to the trim window. Before this fix, the baseline was built from the trimmed rows only, so a window tight enough to make the `Motor_vs_eRPM` plot clearly readable could make the table flag disappear even though the event was still visible in the plot — see IT #182's original audit for the confirmed repro.
            * **Caveat — Optimal P Estimation (`--estimate-optimal-p`):** trimming has no well-defined effect on this feature. Phase 1 profiling (`profile_aircraft_group`, torque-inertia ratio across the aircraft group) re-parses each input file from disk directly and always uses the full file, regardless of `--start`/`--end`; only the Phase 2 Td measurement (from step response) and D-term HF energy use the trimmed data. Don't rely on `--start`/`--end` to scope this feature — no code change is planned for this (see IT #182).
        * **Step Response Data Preparation:**
            * Filters log data, excluding the start and end seconds (constants `EXCLUDE_START_S`, `EXCLUDE_END_S` from `src/constants.rs`) to create contiguous segments of time, setpoint, and gyro data for each axis. This data is stored in `contiguous_sr_input_data`.
        * **Step Response Calculation (`src/data_analysis/calc_step_response.rs:calculate_step_response`):**
            * This is the core of the step response analysis. It implements **non-parametric system identification** using Wiener deconvolution rather than traditional first-order or second-order curve fitting. This approach directly extracts the system's actual step response without assuming a specific mathematical model, allowing it to capture complex, higher-order dynamics and non-linearities.
            * For each axis (Roll, Pitch, Yaw):
                * It takes the prepared time, setpoint, and filtered gyro data arrays (no extra smoothing is applied) and the sample rate.
                * **Windowing:** The input signals (setpoint and gyro) are segmented into overlapping windows (`winstacker_contiguous`) of `FRAME_LENGTH_S` duration — intentionally longer than the displayed `RESPONSE_LENGTH_S` to improve frequency-domain resolution for the Wiener deconvolution; only the first `RESPONSE_LENGTH_S` of each estimated step response is retained for display and analysis. A Tukey window (`tukeywin` with `TUKEY_ALPHA`) is applied to each segment to reduce spectral leakage.
                * **Movement Threshold:** Windows are discarded if the maximum absolute setpoint value within them is below `MOVEMENT_THRESHOLD_DEG_S`.
                * **Deconvolution:** For each valid window, Wiener deconvolution (`wiener_deconvolution_window`) is performed between the windowed setpoint (input) and gyro (output) signals in the frequency domain. This estimates the impulse response of the system. A regularization term (`WIENER_REGULARIZATION`, `0.0001`) stabilizes the deconvolution; both spectra are first scaled by 1/n (window length), as in PIDtoolbox, so the term acts as `0.0001 * n^2` on unscaled FFTs. Without that scaling the term is negligible and the estimate is noisy and too fast.
                * **Impulse to Step Response:** The resulting impulse response is converted to a step response by cumulative summation (`cumulative_sum`). This step response is then truncated to `RESPONSE_LENGTH_S`.
                * **Y-Correction (Normalization):**
                    * If `APPLY_INDIVIDUAL_RESPONSE_Y_CORRECTION` is true, each individual step response window is normalized. The mean of its steady-state portion (defined by `STEADY_STATE_START_S` and `STEADY_STATE_END_S`) is calculated. If this mean is significant (abs > `Y_CORRECTION_MIN_UNNORMALIZED_MEAN_ABS`), the entire response window is divided by this mean, aiming to make its steady-state value approach 1.0.
                * **Quality Control (QC):**
                    * Each (potentially Y-corrected) step response window undergoes QC. The minimum and maximum values of its steady-state portion are checked against `NORMALIZED_STEADY_STATE_MIN_VAL` and `NORMALIZED_STEADY_STATE_MAX_VAL`.
                    * No mean check: Y-correction sets each window's steady-state mean to 1.0, so a mean bound could never reject a window. PIDtoolbox has none either.
                    * Only windows passing QC are kept.
                * **Launch / landing / collision handling:**
                    * **Fixed edge trim:** the first `EXCLUDE_START_S` and last `EXCLUDE_END_S` (3 s each) of the analyzed interval are dropped before windowing. If `--start`/`--end` is given, the interval is the trimmed one, not the whole log. This is a fixed time, not a detection.
                    * **Generic per-window filters only:** the Movement Threshold and the steady-state QC (above) can reject windows affected by an event. Other processing (incomplete windows, failed normalization) can also drop data, so the effect on any one event is indirect. An event may affect multiple overlapping windows, and some may pass.
                    * **No dedicated detection:** the step response does not use throttle, armed state or crash events to find launch, landing or collisions. A crash-affected window can therefore contribute to the average if it passes QC.
                    * **Manual trim:** `--start`/`--end` keep one contiguous interval (see "Time-Window Trim" above), so they can cut off an event at either end but not remove one in the middle.
                * The function returns:
                    1.  A time vector for the step response plot (`response_time`).
                    2.  A 2D array (`valid_stacked_responses`) containing all step response windows that passed QC.
                    3.  A 1D array (`valid_window_max_setpoints`) of the maximum setpoint values for each corresponding valid window.
        * **Plot Generation (various functions in `src/plot_functions/`):**
            * `plot_step_response` (in `src/plot_functions/plot_step_response.rs`): Takes the results from `calculate_step_response`.
                * Separates the QC'd responses into "low" and "high" setpoint groups based on the `setpoint_threshold` if the `--dps` parameter (and thus `show_legend`) is provided.
                * **Averaging & Final Normalization (`calc_step_response::displayed_response`, shared by the plot, console and report):**
                    * The QC'd responses (either low, high, or combined) are averaged using `calc_step_response::average_responses`.
                    * The averaged response is not smoothed. A trailing or centered moving average would delay or blur the rise, and PIDtoolbox plots the raw average.
                    * No first-sample shift is applied, as in PIDtoolbox. The time axis is `i / sample_rate`.
                    * A **final normalization** step is performed: the mean of the steady-state portion of this *averaged* response is calculated. The entire response is then divided by this mean to ensure the plotted average response aims for a steady-state of 1.0.
                * The peak is read on this unsmoothed, renormalized curve. The combined legend Peak (the only legend entry without `--dps`), the console "Actual Peak" and report "Peak Value", and the P:D zones all use the same value. With `--dps`, the low- and high-setpoint legend entries use subset masks, so their peaks can differ from the combined peak. The legend prints two decimals; console and report print three.
                * Calculates peak value and delay time (Td) for each plotted average response using `calc_step_response::find_axis_peak_value` and `calc_step_response::calculate_delay_time`.
                    * **Delay Time (Td) Calculation:** The delay time is calculated as the time for the step response to reach 50% of its final value. Linear interpolation is used for precise determination of the 50% threshold crossing. A fixed offset of -1ms is applied to the calculated time (in milliseconds) before converting to seconds, and the result is constrained to be non-negative.
                * Generates and saves the step response plot. The y-axis floor is always 0, so the origin is (0, 0) as in PIDtoolbox; samples below 0 are clipped by the axis only.
        * **P:D Ratio Recommendations (`src/main.rs`):**
            * Based on step response peak analysis, the system provides tuning recommendations:
                * **Important:** Peak value is the maximum finite sample of the displayed response (`find_peak_value`). The initial transient dip (visible in first ~30ms) is normal system behavior; it lies below 1.0, so it does not set the maximum. `find_axis_peak_value` is the one peak function for console, report, plot legends and P:D zones. Roll and pitch search only samples before 150 ms (`PEAK_SEARCH_MAX_S_ROLL_PITCH`, the PIDtoolbox `PTstepcalc.m` range, so a peak in the steady-state window cannot set the zone); yaw searches the full 500 ms response, because its slow response peaks after 150 ms in many flights and PIDtoolbox yaw peaks are not directly comparable. BBA peaks read about +0.03 above PIDtoolbox for the same data by design: BBA divides the window by its steady-state mean (exact), PIDtoolbox scales by (2 − mean).
                * **Peak Analysis Ranges (based on step response overshoot/undershoot):** Simplified 6-zone structure aligned with real-world practical tuning:
                    * **< 1.00 (Undershoot):** Too much D damping. Recommendation (conservative): P:D × (1.05 / peak) — proportional decrease targeting sweet-spot centre.
                    * **1.00–1.02 (Near Optimal):** Critically damped transition zone. Recommendation (none) + optional D−1 hint for fine-tuning.
                    * **1.02–1.08 (Optimal / Pro Sweet Spot):** Ideal response with responsive feel. Recommendation (none) — no adjustment needed.
                    * **1.08–1.12 (Acceptable):** Slight bounce but still locked-in. Recommendation (conservative): P:D×0.98 (increase D by ~2%).
                    * **1.12–1.20 (Overshoot):** Visible overshoot but manageable. Recommendation (conservative): P:D×0.92 (increase D by ~8.7%) + Recommendation (moderate): P:D×0.75 (increase D by ~33%).
                    * **> 1.20 (Significant Overshoot):** Excessive oscillation indicating P is too high. Recommendation (conservative) + (moderate) + Recommendation (aggressive): P:D×0.65 (increase D by ~54%).
                * **Multi-Tiered Recommendations:**
                    * **Conservative** (PD_RATIO_CONSERVATIVE_MULTIPLIER = 0.85): Reduces P:D ratio by 15%, increasing D by ~18%. Safe for most pilots.
                    * **Moderate** (PD_RATIO_MODERATE_MULTIPLIER = 0.75): Reduces P:D ratio by 25%, increasing D by ~33%. For experienced pilots.
                    * **Aggressive** (PD_RATIO_AGGRESSIVE_MULTIPLIER = 0.65): Reduces P:D ratio by 35%, increasing D by ~54%. For tuning significant overshoot zones (>1.20).
                * **D-Min/D-Max Support:**
                    * Detects dynamic D per log from the `d_min` header (BF 4.0–4.5, base D = max) or the `d_max` header (BF 2025.12+, base D = min); active when `0 < D-Min < D-Max`
                    * When enabled: plot titles, legends, console and report show D-Min/D-Max and recommend proportional D-Min and D-Max values
                    * When disabled (no range, or the D-Max slider at 0): shows and recommends only base D
                    * Feedforward is shown as `FF:n` (`DF:n` for EmuFlight, which hides a zero)
                * **Safety Features:**
                    * Warnings for severe overshoot (Peak > 1.5) suggesting mechanical issues
                    * Warnings for unreasonable P:D ratios (< 0.3 or > 3.0)
                    * Only displays recommendations when change exceeds PD_RATIO_MIN_CHANGE_THRESHOLD (5%)
                    * A tier whose D (or D-Min and D-Max) rounds to the axis's current values is dropped (`AxisPid::d_tier_visibility`, shared by console, report and plot legend); when every tier is dropped, one line says the P:D target is within rounding of the current D. The Optimal P `D≈` suffix is dropped the same way
                    * Shows recommendations for improvable responses (acceptable/minor/moderate/significant overshoot)
                    * Clear disclaimers that recommendations are starting points, not absolute values
                    * Works for all aircraft sizes including 10"+ where D > P (P:D < 1.0)
                * Recommendations appear in both console output and step response plot legends
            * **Other plots generated (`src/plot_functions/`):** Which plots are generated is controlled by the `PlotConfig` struct. The default (no flag) enables the core set; `--extended` enables all plots except Bode. Plots are gated per-field in `PlotConfig`:
                * **Core plots (default — no flag required):**
                    * `plot_setpoint_vs_gyro`: Setpoint and filtered gyro time-domain comparison for each axis.
                    * `plot_gyro_vs_unfilt`: Filtered vs. unfiltered gyro time-domain comparison for each axis. Includes enhanced cross-correlation filtering delay calculation.
                    * `plot_gyro_spectrums`: Frequency-domain amplitude spectrums of filtered and unfiltered gyro data with intelligent peak detection and labeling using scale-aware thresholds (`FILTERED_GYRO_MIN_THRESHOLD` for filtered gyro data). Includes enhanced cross-correlation filtering delay calculation and flight firmware filter response curve overlays.
                    * `plot_d_term_spectrums`: Frequency-domain amplitude spectrums of D-term data with intelligent peak detection using scale-aware thresholds (`FILTERED_D_TERM_MIN_THRESHOLD` for filtered D-term data). Includes enhanced cross-correlation filtering delay calculation with intelligent D-term activity detection (skips axes where D gain = 0).
                    * `plot_motor_spectrums`: Motor output frequency analysis.
                    * `plot_rc_command_activity`: Setpoint vs. RC Command time-domain overlay for each axis, to visually correlate blocky/unfiltered stick input against the flight controller's response. Also runs RC Command step detection (see below) for the markdown report.
                * **Extended plots (`--extended` adds these to the core set):**
                    * `plot_pidsum_error_setpoint`: PIDsum (P+I+D), PID Error (Setpoint - GyroADC), and Setpoint time-domain traces for each axis.
                    * `plot_pid_activity`: P, I, D term activity over time.
                    * `plot_setpoint_derivative`: Setpoint rate-of-change (feed-forward proxy) for each axis.
                    * `plot_psd`: Power Spectral Density plots in dB scale with peak labeling. Includes enhanced cross-correlation filtering delay calculation.
                    * `plot_d_term_psd`: Power Spectral Density plots of D-term data in dB scale with intelligent threshold filtering (`PSD_PEAK_LABEL_MIN_VALUE_DB` for filtered data) and enhanced formatting. Includes enhanced cross-correlation filtering delay calculation with intelligent D-term activity detection (skips axes where D gain = 0).
                    * `plot_d_term_heatmap`: D-term throttle-frequency heatmaps showing PSD vs. throttle (Y-axis) and frequency (X-axis) to analyze D-term energy distribution across different throttle levels.
                    * `plot_psd_db_heatmap`: Spectrograms showing PSD vs. time as heatmaps using Short-Time Fourier Transform (STFT) with configurable window duration and overlap.
                    * `plot_throttle_freq_heatmap`: Heatmaps showing PSD vs. throttle (Y-axis) and frequency (X-axis) to analyze noise characteristics across different throttle levels.
                    * `plot_motor_erpm`: One row per motor, commanded output and eRPM telemetry overlaid, each normalized to its own 0-100% range within the log (raw motor/eRPM units aren't a comparable scale). Vertical markers at every `Motor Desync Detection` event timestamp for that motor — De Facto or Possible only, since `Fallback` events occur only in logs with no eRPM telemetry at all, where this plot is skipped entirely.
                * **Report-only statistics (`src/data_analysis/`, not gated by any plot flag — always computed, same as Metadata and PID Tuning):**
                    * `stick_distribution`: Per-axis stick position and rate-utilization statistics. See [Stick Position Distribution](#stick-position-distribution) below.

### RC Command Step Detection

* **Purpose:** Diagnoses raw, unsmoothed RX-link input reaching the PID loop — visible as a staircase in RC Command, and as jitter in the Setpoint response (`src/plot_functions/plot_rc_command_activity.rs`).
* **Metric:** For each axis (Roll, Pitch, Yaw), walks the RC Command time series and measures the **median "plateau" duration** — how long the value is held flat before jumping to a new value (any change at or above `RC_STEP_MIN_JUMP_SIZE` counts, including a single rcCommand unit; only sub-unit float-precision noise is excluded). A smoothly-interpolated signal changes almost every sample (short plateaus); a raw, unsmoothed RX-link signal is held flat for the RX update interval (long plateaus).
* **Classification:** An axis is flagged **Blocky** when its median plateau duration is at or above `RC_STEP_BLOCKY_MEDIAN_PLATEAU_MS` (12.0 ms); otherwise **Smooth**. Below `RC_STEP_MIN_COUNT_FOR_ASSESSMENT` (20) qualifying transitions, the axis is left unclassified (N/A) rather than guessed — a median computed from only a handful of transitions is unreliable. `Median Plateau (ms)` and `Step Count` are shown in the `## Stick Input Smoothness` section of the markdown report; the section is omitted entirely when the log has no rcCommand headers, no RC movement, or when `--step`/`--bode`/`--desync` mode disabled the plot (detection runs only alongside `plot_rc_command_activity`).
* **Calibration:** Thresholds were set by measuring median plateau duration on 5 real flight logs (Betaflight and EmuFlight): smooth logs measured ~4 ms, logs with a visible RC Command staircase measured 20–140 ms. Re-validated against 56 additional real logs spanning multiple firmware branches and sample rates (1–16 kHz): 149 classified axes clustered at 0.6–7 ms for smooth input, with exactly one log crossing into Blocky territory at 19.8–20.8 ms — a clean ~5x gap with zero samples in an 8–16 ms gray zone. That one flagged log was independently confirmed (Betaflight Blackbox Explorer, plus the pilot's own knowledge of the craft) to have visibly blocky RC Command input. This is a heuristic, not a certified diagnostic, but is now backed by both a wide statistical separation and a confirmed true positive.
* **Recommendation:** When any axis is flagged Blocky, the report adds a note to review the aircraft's `rc_smoothing_*` settings or confirm the RX link update rate.

### Stick Position Distribution

* **Purpose:** Reports how a flight's stick input was distributed and how much rate headroom was used — raw data only, no tuning advice (`src/data_analysis/stick_distribution.rs`). Always computed, not gated by any plot-selection flag. No plot; `rc_command` over time is shown by `plot_rc_command_activity` when that plot is enabled.
* **Deflection zones:** Center (<15%), Mid (15–75%), High (≥75%), and Saturation (≥95%, a subset of High, not additional to it) — all as a % of true full-stick `|rc_command|` (500, the fixed clamp both Betaflight and EmuFlight apply before the rate curve), not this flight's own peak. Peak Stick (the flight's own observed max, as a % of that same 500) is reported alongside for context. Saturation Events counts separate excursions into that zone, not cumulative time.
* **Center reversal rate:** RC Command sign changes while continuously inside the Center zone, in Hz, relative to time spent in that zone (not total flight time).
* **Rate utilization:** P95 Setpoint vs. P95 Gyro Achieved per axis (95th percentile, not raw max, to avoid crash/tumble outliers). No per-instant tracking-error metric here — see Step Response Analysis for tracking quality.
* **Configured max rate / Rate Headroom:** `src/data_analysis/rate_curve.rs` computes the setpoint at full stick deflection from the header's `rates_type`/`rc_rates`/`rc_expo`/`rates`/`rate_limits` fields — all 5 Betaflight rate curve families, byte-identical to EmuFlight's `fc_rc.c` for the 4 it shares. `None` when `rc_rates`, `rc_expo`, or `rates` is missing or malformed, or when `rate_limits` is present but malformed. An absent `rate_limits` defaults to 1998 deg/s and an absent `rates_type` defaults to Betaflight. It is also `None` for an axis whose parsed values give a negative rate limit or a non-finite result. Rate Headroom is the unused % of Configured Max Rate (100% minus P95 Setpoint's % of it).
* **Report:** `## Stick Position & Rate Analysis`, omitted only when no axis has at least two usable RC Command samples.

### Filtering Delay Calculation

***

### Enhanced Cross-Correlation Method (Primary Implementation)

* **Algorithm:** For each axis (Roll, Pitch, Yaw), calculates normalized cross-correlation between filtered (`gyroADC`) and unfiltered (`gyroUnfilt`) gyro signals at different time delays using double-precision (f64) arithmetic throughout.
* **Delay Detection:** Identifies the delay that produces the highest correlation coefficient and converts from samples to milliseconds using the sample rate.
* **Subsample Precision:** Uses parabolic interpolation around the peak correlation to achieve subsample delay accuracy, addressing precision limitations of basic sample-rate resolution.
* **Quality Control:** Requires correlation coefficients above configurable thresholds (`MIN_CORRELATION_THRESHOLD`, `FALLBACK_CORRELATION_THRESHOLD`) with fallback mechanisms for challenging signal conditions.
* **Error Handling:** Provides detailed error reporting (`DelayCalculationError`) for insufficient data, low correlation, and signal mismatches.
* **Precision Consistency:** All correlation calculations use f64 precision throughout for maximum accuracy.

***

### Implementation Details

* **Data Validation:** Performs comprehensive data availability diagnostics across all axes before analysis.
* **Averaging:** Individual axis delays are averaged to provide an overall system delay measurement when sufficient correlation is achieved.
* **Bounds Checking:** Comprehensive bounds checking with `saturating_sub()` and explicit runtime verification prevents array access violations. Limits maximum delay search range (`MAX_DELAY_FRACTION`, `MAX_DELAY_SAMPLES`) to prevent unrealistic results and ensures robust parabolic interpolation.
* **Confidence Value Clamping:** Confidence values are clamped to the valid range [0, 1] to handle numerical noise in correlation calculations that could cause values to slightly exceed 1.0.
* **Configurable Thresholds:** All correlation thresholds and delay search parameters are defined as named constants in `src/constants.rs` for maintainability and tuning.
* **Display:** Results are shown in console output with confidence metrics (as percentages), and estimates are integrated into plot legends as "Delay: X.Xms(c:XX%)" for `_GyroVsUnfilt_stacked.png`, `_Gyro_Spectrums_comparative.png`, and `_Gyro_PSD_comparative.png` outputs.

### Filter Response Curves

* **Flight Firmware Integration:** Automatically detects and parses filter configurations from Betaflight, EmuFlight, and INAV blackbox headers including filter types (PT1, PT2, PT3, PT4, BIQUAD), cutoff frequencies, and dynamic filter ranges.
* **Butterworth Correction Visualization (Optional):** When enabled with the `--butterworth` command-line parameter, displays per-stage PT1 implementation details for PT2/PT3/PT4 filters on gyro and D-term spectrum plots:
    * PT2/PT3/PT4 filters are implemented as cascaded PT1 stages with Butterworth correction factors (PT2: 1.554×, PT3: 1.961×, PT4: 2.299×)
    * Main curves (colored) show user-configured filter response (e.g., "LPF1 (PT2 @ 90Hz)")
    * Per-stage curves (gray, prefixed with ≈) show actual PT1 implementation (e.g., "≈ LPF1 (Two PT1 @ 140Hz per-stage)")
    * Vertical cutoff lines: solid for configured cutoff, dotted for per-stage cutoff
    * Formula: per-stage cutoff = configured cutoff × correction factor
    * Applies to all firmware (Betaflight, EmuFlight, INAV) using PT2/PT3/PT4 filters
    * IMUF configurations include version information when available (e.g., "IMUF v256")
* **Gyro Rate Detection:** `extract_gyro_rate` (`src/data_analysis/filter_response.rs`) reads an explicit rate header (`gyroSampleRateHz` and similar) first, then the `looptime` header (µs → Hz), then an 8 kHz default for known firmware. Key matching is case-insensitive. A rate is accepted only from `GYRO_RATE_MIN_HZ` to `GYRO_RATE_MAX_HZ` (100 to 32,500 Hz). `gyro_sync_denom` is not read: EmuFlight and Betaflight already write `looptime` scaled by it, so applying it again would double-count. INAV writes a PID period, which is why the lower bound is 100 Hz.
* **Mathematical Implementation:**
    * **PT1 (1st order)**: $H(s) = 1/(1 + s/\omega_c)$ - Standard single-pole lowpass
    * **PT2 (2nd order)**: $H(s) = 1/(1 + \sqrt{2}\cdot s/\omega_c + (s/\omega_c)^2)$ - Butterworth response yielding -3dB at cutoff
    * **PT3 (3rd order)**: $|H(j\omega)| = 1/\sqrt{1 + (\omega/\omega_c)^6}$ - Simplified 3rd order approximation maintaining -3dB at cutoff
    * **PT4 (4th order)**: $|H(j\omega)| = 1/\sqrt{1 + (\omega/\omega_c)^8}$ - Simplified 4th order approximation maintaining -3dB at cutoff
    * **BIQUAD (2nd order)**: Currently implemented as PT2 Butterworth response (Q=0.707). Ready for Q-factor enhancement with $H(s) = \omega_0^2/(s^2 + (\omega_0/Q)\cdot s + \omega_0^2)$ where $\omega_0 = 2\pi\cdot f_c$
    * Note: $\omega_c$ represents angular cutoff frequency ($\omega_c = 2\pi\cdot f_c$ where $f_c$ is cutoff in Hz)
* **Curve Generation:** Logarithmic frequency spacing from 10% of cutoff frequency to gyro Nyquist frequency (gyro\_rate/2) with 1000 points for smooth visualization. Includes division-by-zero protection and edge case handling.
* **Visualization Integration:** Filter response curves are overlaid on spectrum plots (`plot_gyro_spectrums`) as red curves with clear legends showing filter type and cutoff frequency, enhancing spectrum analysis with theoretical filter characteristics. Betaflight RPM filter curves are drawn at multiples of the median motor frequency, taken from the logged `eRPM[]` converted with the header `motor_poles` (Hz = eRPM×100/60/(poles/2)). The gyro spectrum plot pools all motors and draws the same curves on every axis; `plot_motor_spectrums` draws each motor's curves from that motor's own `eRPM[]` channel. The legend reads `RPM Filter (N) @ median eRPM: W% @ Hz, ...` for N configured harmonics, noting any above the plot range. The 10th–90th percentile motor frequency range (pooled, per harmonic and per motor) is printed to the console and written to the report under the RPM Filter line. The curve shape is Betaflight's RPM notch magnitude (band-pass subtracted from the input, warped by the RPM filter rate (the `looptime` rate, or 8 kHz if unusable, divided by `pid_process_denom`), weight-scaled, faded within `rpm_filter_fade_range_hz` of `rpm_filter_min_hz`), checked in a unit test against Betaflight's difference equations. Each curve is drawn only where it attenuates by 5% or more (`RPM_FILTER_CURVE_MIN_ATTENUATION`); the filter acts slightly beyond that span, the trim only shortens the drawn line. With no `eRPM[]` or `motor_poles`, the curves are not drawn and the legend says so; no frequency is guessed.
* **Quality Assurance:** Comprehensive unit tests verify -3dB magnitude response at cutoff frequencies for all filter types and validate gyro rate extraction accuracy.

### Filter Group Delay

* **Definition:** group delay $\tau(\omega) = -d\varphi/d\omega$ with $\varphi = \arg H(j\omega)$, shown in milliseconds against frequency in Hz. The delays of cascaded stages add. It is the theoretical delay of the configured lowpass chain, computed from the header filter settings, not measured from flight data (the measured single value is the cross-correlation filtering delay above).
* **Stage models** (`src/data_analysis/filter_group_delay.rs`): PT1 $\tau = 1/(\omega_0(1+(\omega/\omega_0)^2))$, so $\tau(0) = 1/\omega_0$. PT2/PT3/PT4 are $n$ cascaded PT1 stages at the configured cutoff times the PTn correction (`calculate_ptn_per_stage_cutoff`), as in the firmware filter code. BIQUAD $\tau = (1+r^2)/(\omega_0 Q((1-r^2)^2+(r/Q)^2))$ with $r = \omega/\omega_0$ and the same Q clamp and default as the magnitude model, so $\tau(0) = 1/(\omega_0 Q)$. The closed forms need no phase unwrapping; a unit test checks them against the numeric derivative of the unwrapped phase. Frequency 0 gives the DC delay; a cutoff of 0 or less is no filtering (zero delay).
* **Chain:** per axis, gyro and D-term separately: dynamic LPF1 (a static LPF1 if not dynamic), LPF2, and for EmuFlight the IMUF PTn filter when a cutoff is configured. A dynamic LPF1 is drawn at its minimum cutoff (the largest delay at DC) and, when the maximum is larger, again at the maximum; the two curves can cross, so the table values are the two endpoints, not a delay range. Notch, dynamic notch and RPM filters, and the IMUF pseudo-Kalman filter are not part of the chain.
* **Accuracy:** the stages are continuous-time models, like the filter response curves. The firmware filters are discrete; the DC delay is the same, but above the cutoff the discrete delay is lower than the model and can become negative near the filter Nyquist (a PT1 at 8 kHz with a 100 Hz cutoff crosses zero near 489 Hz). The model uses the corrected PTn cutoff, which matches Betaflight master and EmuFlight and the Betaflight D-term path; Betaflight 4.5-maintenance initializes a static gyro PT2/PT3 with the uncorrected cutoff (`gyro_init.c`), so there the model understates the gyro delay (the dynamic update path is corrected).
* **Output:** `*_Filter_Group_Delay_stacked.png` and a console and report table (DC, 100 Hz and 200 Hz) from the same `delays_text` function. "a to b" is the value at the dynamic LPF1 minimum cutoff to the value at its maximum cutoff. Written with `--extended`. The measured filtering delay covers every filter in the signal path, so it is not expected to equal this lowpass-only value.

### Bode Plot Analysis (Optional)

* **Purpose:** Transfer function visualization for system identification via magnitude, phase, and coherence plots. Reveals frequency-domain behavior and control loop characteristics.
* **Activation:** Disabled by default; enable with `--bode` flag (requires explicit user action).
* **Recommended Use:** Controlled test flights with system-identification inputs (chirp/PRBS) on a tethered or otherwise secured aircraft. Provides reliable transfer function estimates with high coherence (γ² ≥ 0.6).
* **Limitations:** Normal operational flight logs produce low coherence due to nonlinearities, closed-loop feedback, and nonstationary maneuvers. Results in such cases are unreliable and not recommended for tuning decisions.
* **Warning:** A runtime warning is displayed when `--bode` is used to inform users of these requirements and recommend spectrum analysis for normal flights.

### Output and Tuning Recommendations

#### Generated PNG Plots

With `--extended`, all plots below are generated. The default (`--core`) generates only the core subset (see [README.md](README.md#output) for the exact split); `--step`, `--bode`, and `--desync` each restrict output to their own single plot:

- **`*_Step_Response_stacked_plot_*.png`** — Step response visualization with P:D recommendations overlay; each axis title shows its P, I, D (or D-Min/D-Max) and FF
- **`*_PIDsum_PIDerror_Setpoint_stacked.png`** — Time-domain traces of PIDsum, PID error, and setpoint
- **`*_SetpointVsGyro_stacked.png`** — Setpoint command vs. filtered gyro response comparison
- **`*_GyroVsUnfilt_stacked.png`** — Filtered vs. unfiltered gyro comparison with calculated filtering delay
- **`*_Gyro_Spectrums_comparative.png`** — Frequency-domain amplitude spectrums (filtered and unfiltered gyro)
- **`*_Gyro_PSD_comparative.png`** — Gyro power spectral density in dB scale with peak detection
- **`*_D_Term_Spectrums_comparative.png`** — D-term frequency-domain amplitude spectrums with intelligent thresholding
- **`*_D_Term_PSD_comparative.png`** — D-term power spectral density with intelligent D-term activity detection
- **`*_D_Term_Heatmap_comparative.png`** — D-term energy distribution across throttle levels and frequencies. Carries the same RPM harmonic lines as the throttle-frequency heatmap (same conditions)
- **`*_Gyro_PSD_Spectrogram_comparative.png`** — Gyro spectrogram (PSD vs. time) using Short-Time Fourier Transform
- **`*_Throttle_Freq_Heatmap_comparative.png`** — System noise characteristics across throttle levels and frequencies. On Betaflight logs with `eRPM[]` and a header `motor_poles`, red lines mark RPM filter harmonics 1 to `rpm_filter_harmonics` (harmonic 1 is the motor fundamental), each listed in a legend (`RPM Filter Harmonic <n>`): per throttle bin (same binning as the heatmap), the pooled median motor frequency times the harmonic number. Motor-driven noise follows these diagonals; a fixed resonance forms a vertical streak that crosses them. A bin needs 20 usable eRPM samples, a drawn run needs five consecutive on-plot points, and a harmonic is listed only if a run is drawn. The lines show harmonics of the measured motor frequency, not active notch centers (a harmonic with weight 0 is still drawn). No lines without eRPM, `motor_poles` or Betaflight (EmuFlight has no RPM filter)
- **`*_Motor_vs_eRPM_stacked.png`** — Commanded output vs. eRPM per motor, normalized, with Motor Desync Detection event markers
- **`*_Filter_Group_Delay_stacked.png`** — Theoretical group delay (ms) vs. frequency of the configured gyro and D-term lowpass chain per axis; see [Filter Group Delay](#filter-group-delay). Extended only.
- **`*_PID_Activity_stacked.png`** — P, I, D term activity over time for each axis (Roll, Pitch, Yaw). Displays all three PID components on the same time-domain plot with unified Y-axis scaling for visual comparison. Each term shows min/avg/max statistics in the legend. Useful for visualizing PID contribution balance during flight and identifying control issues (persistent P-term offset, I-term wind direction, D-term phase lag).
- **`*_RC_Command_Activity_stacked.png`** — Setpoint vs. RC Command overlay for each axis (Roll, Pitch, Yaw). Visualizes blocky/unfiltered stick input against the flight controller's response; see [RC Command Step Detection](#rc-command-step-detection).

#### Generated Reports

- **`*_report.md`** — Structured markdown flight report written alongside PNGs on every run. Content is assembled from typed result structs returned by each analysis pass — no CSV re-reading. Sections: Metadata (firmware revision, craft name, PIDs, sample rate, gyroUnfilt source warning), Gyro Filter Configuration (per-axis LPF1/LPF2 table, with an IMUF / Pseudo-Kalman column added only for EmuFlight logs, plus Dynamic Notch, RPM filter), PID Tuning (per-axis gains: P, I, D or D-Min/D-Max, FF, and P:D ratios), Step Response Analysis (Roll/Pitch: peak value, assessment, setpoint authority, P:D recommendations), Gyro Analysis (per-axis filtering delay with confidence, spectrum peaks), D-Term Analysis (per-axis filtering delay with N/A disambiguation, spectrum peaks), Motor Oscillation table (per-motor sliding-window spectrum check, catches a brief burst a whole-log average would dilute away), Motor Desync Detection (per-motor motor[N] vs eRPM[N] divergence table, self-relative to that same motor's own behavior elsewhere in the flight; De Facto/Possible confidence tiers require bidirectional DShot telemetry; a lower-confidence Fallback tier runs instead when it's absent), Stick Input Smoothness (RC Command step detection, with an rc_smoothing recommendation when an axis is classified Blocky), Stick Position & Rate Analysis (computed regardless of plot selection, not gated by `--core`/`--extended`/etc. — per-axis Center/Mid/High/Saturation zone-time percentages, Saturation Events, Center reversal rate, P95 Setpoint/P95 Gyro Achieved, Configured Max Rate and Rate Headroom from the header's rate-curve config — no tuning advisory; omitted from the report only when no axis has at least two usable RC Command samples), and relative links to all generated PNGs. Optimal P Estimation and Bode Analysis sections are included when those features produce results.
  With `--extended`, a Filter Group Delay section lists the per-axis, per-signal chain with its delay at DC, 100 Hz and 200 Hz.
  A Skipped Plots section lists any enabled plot type with no plottable data; omitted when nothing was skipped.


#### Scope: Tuning Workflow

The tool reports filter configuration, filtering delay and noise spectra. It gives no filter-tuning advice; read the spectrum and delay plots against your own judgment.
P:D recommendations assume a filter setup already chosen. Tune filters first, then PID, with Feed-Forward OFF.
The tool does not read a Feed-Forward setting. It checks the parsed F-term samples per axis. An axis with any non-zero sample is titled "Invalid due to Feed-Forward" in the step-response plot. The flag does not suppress otherwise eligible P:D recommendations for that axis.

General practice (not computed by the tool):
- Firmware defaults are a good starting point for filters.
- With RPM filter: change filters in small steps. After each change check gyro and D-term noise, motor temperature and flight behavior. RPM filtering does not remove all noise, and reduced D-term filtering can overheat motors.
- Without RPM filter: use firmware-specific LPF and notch guidance to attenuate the noise peaks, never too low. Lower cutoffs add filtering delay (see the delay plots). Too much delay can cause oscillation.
- PID: with Feed-Forward OFF, aim for a step response that reaches 1.0 quickly with slight overshoot at most, then settles at 1.0.

#### P:D Ratio Recommendations

The system provides intelligent P:D tuning recommendations based on step-response peak analysis:

- **Conservative recommendations** (+≈18% D): Safe incremental steps; 2–3 iterations to optimal
- **Moderate recommendations** (+≈33% D): For experienced pilots; 1–2 iterations to optimal
- Automatically handles D-Min/D-Max systems (Betaflight 4.0+)
- Shows only base D when D-Min/D-Max is not configured (no range, or the D-Max slider at 0)
- Works for all aircraft sizes, including 10+ inch, where D can exceed P
- Includes warnings for severe overshoot or unreasonable P:D ratios
- Shows recommendations only when the step response needs improvement (no adjustment for 1.02 ≤ peak < 1.08; 1.00 ≤ peak < 1.02 can show an optional D−1 hint; peak ≥ 1.08 can show a D recommendation; see zones above)
- **Note:** Peak value is the maximum finite sample of the displayed response; the initial transient dip is normal system behavior

#### Optimal P Estimation (Optional, Experimental)

Physics-derived P gain optimization using a Torque-Inertia Profiler that measures aircraft-specific dynamics directly from flight log throttle-punch events. No prop-size input is required — the aircraft's torque-to-inertia ratio is derived from the logs.

Needs step-response windows, header metadata with the P gain (`.headers.csv` or embedded header lines) and at least `TORQUE_PROFILER_MIN_EVENTS` punches. D-term data is optional: it enables the noise assessment, and without it the noise level is `UNKNOWN` and the recommendation uses Td only. The P:D recommendation does not depend on it; it needs valid step-response windows and the P and D gains from the PID metadata.

- **Activation:** Disabled by default; enable with `--estimate-optimal-p` flag.
- **Requires:** Header metadata with the P gain (D gain is optional: without it the D target is omitted): a `.headers.csv` file alongside each input CSV (produced by `blackbox_decode`, or automatically by BBL/BFL input expansion — see above) or embedded header lines in the CSV. Without the P gain, optimal P estimation is skipped with a skip-reason shown in console and PNG. P:D recommendations need both gains and a nonzero D. Other analyses (step response, spectrums) remain unaffected.
- **⚠️ Status:** Experimental. `TORQUE_PROFILER_ACHIEVABILITY_FACTOR` bridges the gap between the theoretical physics formula and real-world flight performance (ESC lag, prop-wash, motor startup). It is empirically calibrated and may need adjustment for aircraft significantly different from a mid-size freestyle build.

##### Torque-Inertia Profiler (`src/data_analysis/torque_inertia_profiler.rs`)

- **Phase 1 — Aircraft Profiling (per group, before per-file processing):**
  - All logs sharing an aircraft key are processed together via `profile_aircraft_group()`.
  - `extract_punch_ratios()` detects throttle-punch events: `setpoint[3]` increases ≥ `THROTTLE_PUNCH_MIN_DELTA` within `THROTTLE_PUNCH_WINDOW_MS`.
  - For each punch, peak angular acceleration `|Δgyro/Δt|` in the response window (after `TORQUE_PROFILER_SETTLE_MS` of ESC/motor settle time, converted to samples at runtime from the actual log sample rate) is divided by the normalised throttle command delta → `torque_inertia_ratio`.
  - Ratios are aggregated into `AircraftProfile` (median + half-IQR spread per axis, Roll and Pitch only). Yaw ratios are collected but not used in optimal-P analysis because Yaw dynamics differ from Roll/Pitch and the current formula is not calibrated for Yaw.
  - Requires ≥ `TORQUE_PROFILER_MIN_EVENTS` punch events. If insufficient, a skip message appears in both console and PNG overlay.

- **Phase 2 — Per-File Optimal-P Analysis:**
  - Physics formula: `Td_ms = TORQUE_PROFILER_TD_CALC_K / sqrt((P / TORQUE_PROFILER_P_SCALE) × torque_inertia_ratio) × TORQUE_PROFILER_ACHIEVABILITY_FACTOR`
  - Per-file Td samples are collected from all valid step response windows and compared against the physics-derived target.
  - HF noise energy from D-term spectral analysis informs whether noise limits further P increase.
  - `OptimalPAnalysis` classifies the result as `Increase`, `Optimal`, `Decrease`, or `Investigate`.

- **Aircraft Grouping (`extract_aircraft_key()`):**
  - Strips `_YYYYMMDD_HHMMSS` timestamp from filename stem so logs from the same aircraft across multiple sessions share one key.
  - When the prefix ends with `BLACKBOX_LOG` (generic Betaflight/EmuFlight naming), the craft name following the timestamp is appended to prevent distinct aircraft from collapsing into one group (e.g., `BTFL_BLACKBOX_LOG_YYYYMMDD_HHMMSS_CRAFTNAME.NN.csv` → key `BTFL_BLACKBOX_LOG_CRAFTNAME`).

- **Key Constants (`src/constants.rs`):**
  - `THROTTLE_PUNCH_MIN_DELTA` — minimum throttle step (0–1000 units) to qualify as a punch
  - `THROTTLE_PUNCH_WINDOW_MS` — detection window for the throttle rise (100 ms; a manually applied throttle rise takes 100–250 ms, so a 50 ms window missed most punches)
  - `THROTTLE_RESPONSE_WINDOW_MS` — gyro response measurement window
  - `TORQUE_PROFILER_SETTLE_MS` — settle time (ms) skipped at response start (ESC/motor lag allowance); converted to samples at runtime so it is correct at all loop rates
  - `TORQUE_PROFILER_MIN_EVENTS` — minimum punches required for a reliable profile
  - `TORQUE_PROFILER_P_SCALE` — converts raw firmware P gain to physical units
  - `TORQUE_PROFILER_TD_CALC_K` — Td numerator constant (π × 500)
  - `TORQUE_PROFILER_ACHIEVABILITY_FACTOR` — empirical calibration coefficient (currently 2.0), set from a limited set of logs; one value cannot centre every aircraft, so Optimal P stays experimental

- **Recommendation Types:**
  - **P Increase:** Td slower than target with acceptable noise → P is conservative
  - **Optimal:** Td within target range or at physical limits → P is well-matched. The low-noise cases are in the table below.
  - **P Decrease:** Td faster than target with high noise → P is too high (rare)
  - **Investigate:** Measurements suggest mechanical issues or abnormal dynamics
  - **Recommendation table** (Td deviation = (measured − target) / target; noise from D-term energy above `DTERM_HF_CUTOFF_HZ`: LOW below `DTERM_HF_ENERGY_MODERATE`, MODERATE below `DTERM_HF_ENERGY_THRESHOLD`, else HIGH; pinned by the unit test `recommendation_table_follows_td_zone_and_noise`):

    | Td vs target | LOW noise | MODERATE | HIGH | Unknown |
    |---|---|---|---|---|
    | more than 30% slower | P +10% | Investigate | Investigate | P +5%, watch motor heat |
    | 15–30% slower | P +5% | P +5% | Investigate | P +5%, watch motor heat |
    | within ±15% | P +5% only at 0% or slower; faster is Optimal | Optimal | Optimal, watch motor heat | Optimal |
    | more than 15% faster | Optimal, headroom possible (not quantified) | Optimal | P −5% | Optimal |

    Increases carry the matching D (D follows the recommended P:D ratio when one is available, otherwise the current P:D ratio); the multipliers are `P_HEADROOM_CONSERVATIVE_MULTIPLIER` (+5%), `P_HEADROOM_MODERATE_MULTIPLIER` (+10%) and `P_REDUCTION_MODERATE_MULTIPLIER` (−5%). Td is measured against a per-axis physics target, so a slower axis is judged against its own target, not against another axis.

- **Output:** the console, report and PNG legend show these lines per axis, in this order. The legend omits `Current P=` (the axis title shows it); the console prints it after `Recommendation`; the report uses bullets:
  - `Recommendation` — one of `(Conservative)` (P increase), `(Decrease)`, `Current P is optimal`, `No change suggested, headroom possible` (Td faster than target with low noise; headroom is not quantified), or `Investigate —` with reason. Increases and decreases include the calculated D adjustment.
  - `Td (median):` — measured Td, the median of the per-window Td values, with the target `±tolerance`. The first legend line `Td:` is the Td of the averaged curve, so the two can differ slightly.
  - `Flight clip:` — seconds of log time available to the step-response windows (the span between the first and last retained rows after `--start`/`--end` and the 3 s start/end margins), for example `218s`; rejected windows can leave part of it unused
  - `Deviation:` — % difference between measured Td and physics target, with zone label
  - `Noise:` — HF D-term energy level (`LOW` / `MODERATE` / `HIGH` / `UNKNOWN`) for the current flight
  - `Td source:` — flights, punches and spread of the throttle punches that produced the physics target, for example `4 flights, 14 punches, spread 32%`. The spread is the half inter-quartile range of the punch ratios over their median; a wide spread means the punches disagree and the target is less certain.
  - `Reliable:` / `Unreliable:` — always shows both `Consistency=N% (⊢≥70%)` and `CV=N% (⊢≤40%)`; `Unreliable` is highlighted in orange when either threshold is not met
  - `Setpoint Authority:` — always shown; classifies flight inputs as `LOW`, `MODERATE`, or `HIGH` based on the **mean** of per-window max setpoints (see below). Orange for `LOW`.
  - When profiling is skipped (insufficient punch events), a skip reason replaces the above in the console, PNG and report. See **Consistency and Reliability Interpretation** below.
  - The window count is not shown: neighbouring windows overlap (stride = 2 s / `SUPERPOSITION_FACTOR`), so it overstates independent data. `Flight clip` gives the log time used.

- **Consistency and Reliability Interpretation (CV):**
  - **Td value:** the **median** of the individual Td measurements across all valid step-response windows (a plain mean follows the few windows that fail deconvolution and return Td of 100 ms or more).
  - **CV (robust coefficient of variation)** = `TD_MAD_TO_SIGMA` (1.4826) × median absolute deviation / median. It quantifies how scattered the typical windows are, and a few outlier windows do not inflate it.
  - **Consistency** = fraction of windows within `TD_COEFFICIENT_OF_VARIATION_MAX` (40%) of the median. It must be at least `TD_CONSISTENCY_MIN_THRESHOLD`.
  - **Low CV:** Td measurements are tightly clustered — the log contains clean, repeatable dynamics and recommendations are trustworthy.
  - **High CV (exceeds `TD_COEFFICIENT_OF_VARIATION_MAX`):** Td measurements vary widely across windows — `Unreliable:` is shown (orange) in both console and PNG. Recommendations should be treated with caution.
  - **CV = N/A:** Fewer than `TD_SAMPLES_MIN_FOR_STDDEV` valid Td samples were available; the spread cannot be computed. The median is still reported and `CV=N/A` appears in the reliability line.
  - **Setpoint Authority classification:** Always-visible line in both console and PNG. Uses the **mean** of per-window max setpoints (not the maximum) to classify the flight:
    - `LOW` (`mean < 100 dps`, orange) — hover/slow-cruise inputs; all P:D recommendations are still shown, but the pilot should treat them with caution.
    - `MODERATE` (`100–250 dps`) — normal sport/freestyle inputs.
    - `HIGH` (`> 250 dps`) — aggressive or race-pace inputs.
    Format: `Setpoint Authority: LOW (mean=68dps ⊢≥100dps)`. Using the mean rather than the max prevents a single high-input window from masking an otherwise gentle hover log.
  - **Why hover logs produce high CV:** Small setpoint inputs → deconvolution is noise-sensitive → each window captures a different noise realisation. The averaged response may appear plausible (noise averages out) while individual window variance remains high. CV exposes this where the mean alone cannot.
  - **Over-P limitation:** **When P is already too high and the aircraft oscillates, the profiler may report "Optimal" rather than "Decrease P."** An oscillatory step response produces a short, aggressive measured Td — which, fed into the physics formula, yields a P_optimal close to the current (excessive) P. The profiler cannot reliably distinguish a well-tuned fast response from an over-tuned oscillating one using Td alone. The indirect signal is CV: severe oscillation typically scatters Td samples widely and triggers the consistency warning. **If your gains feel high or the craft exhibits oscillation, start from a lower P before relying on these recommendations.** Optimal P estimation is most accurate when the craft is in a reasonable tuning range — it is a validator and refinement tool, not a recovery tool for badly mis-tuned aircraft. Only experienced pilots are likely to recognise this situation by feel.
  - **High CV without LOW authority:** If the consistency warning fires but `Setpoint Authority` is `MODERATE` or `HIGH`, the scatter is not caused by low-energy hover inputs. Remaining causes include propwash, inconsistent maneuvers, and oscillation from over-P. **If gains feel high, treat this combination as a prompt to verify the craft is not oscillating before acting on any recommendation.**
  - **Summary of dependability signals in output:**
    - `Flight clip:` — seconds of log time available for the Td; rejected windows can leave part of it unused
    - `Td source:` — flight and punch counts that calibrated the physics target; more than one flight means data was pooled across multiple logs
    - `Reliable:` / `Unreliable:` with `Consistency %` and `CV` — how repeatable the per-flight step-response measurements are (independent of how many punches fed the physics target)
    - `Setpoint Authority:` — mean setpoint level across valid windows; `LOW` indicates hover/gentle inputs that may reduce step-response quality
    - Noise level (`LOW` / `MODERATE` / `HIGH`) — HF D-term energy for the current flight; high noise limits safe P increase

- **Relationship to P:D Recommendations:**
  - P:D ratio recommendations: analyze peak overshoot → adjust D relative to P
  - Optimal P estimation: analyze response timing → adjust P magnitude
  - Both features are complementary; both appear in console output and PNG legend simultaneously

### Step-Response Comparison with Other Analysis Tools

This implementation provides detailed and configurable analysis of flight controller performance. The modular design and centralized configuration system make it adaptable for various analysis requirements.

#### Compared to PIDtoolbox/Matlab (`PTstepcalc.m`)
    * **Deconvolution Method:** Both use Wiener deconvolution with a regularization term on spectra scaled by 1/n (window length).
    * **Windowing:** This implementation uses Tukey (`TUKEY_ALPHA`) on input/output before FFT; Matlab uses Hann.
    * **Smoothing:** Neither implementation smooths the averaged response, and this implementation applies no gyro smoothing. Matlab can smooth the raw gyro (centered lowess) when the user selects it; its default is off.
    * **Time axis:** This implementation uses the log's mean sample rate (`1e6 / mean(dt)`). Matlab uses `round(1000/median(diff(time_us)) * 10) / 10` kHz, rounded to 0.1 kHz. A 1.88 kHz log is plotted at 1.9 kHz, so Matlab's axis is about 1% compressed (features appear ~1 ms earlier per 100 ms).
    * **Normalization/Y-Correction:**
        * This implementation: Optional individual response Y-correction (normalize by own steady-state mean, `APPLY_INDIVIDUAL_RESPONSE_Y_CORRECTION`, `Y_CORRECTION_MIN_UNNORMALIZED_MEAN_ABS`) followed by final normalization of the averaged response to target 1.0.
        * Matlab: Optional Y-correction on individual responses by calculating an offset to make the mean 1.0.
    * **Quality Control (QC):** Both apply QC to individual responses based on steady-state characteristics. This implementation uses `NORMALIZED_STEADY_STATE_MIN_VAL`, `NORMALIZED_STEADY_STATE_MAX_VAL`. Matlab uses `min(steadyStateResp) > 0.5 && max(steadyStateResp) < 3`.
    * **Output:** This implementation can plot low/high/combined responses based on `setpoint_threshold` if `--dps` is provided with a value. Matlab stacks all valid responses.

#### Compared to PlasmaTree/Python (`PID-Analyzer.py`)
    * **Deconvolution Method:** PlasmaTree also uses Wiener deconvolution with a signal-to-noise ratio (`sn`) term in the denominator, derived from a `cutfreq` parameter and smoothed, effectively acting as frequency-dependent regularization. This implementation uses a simpler constant regularization term (`WIENER_REGULARIZATION`, `0.0001`) on spectra scaled by 1/n, as Matlab does, so it acts as `0.0001 * n^2` on unscaled FFTs.
    * **Windowing:** PlasmaTree uses a Hanning window by default (or Tukey) applied to input and output segments before deconvolution. This implementation uses a Tukey window.
    * **Input for Deconvolution:** PlasmaTree calculates an `input` signal by reconstructing the setpoint as seen by the PID loop. This implementation directly uses the logged setpoint values.
    * **Smoothing:** PlasmaTree uses a 2D histogram and Gaussian smoothing to find the "mode" response, different from this implementation's direct average of the time-domain responses.
    * **Normalization/Y-Correction:**
        * This implementation: Individual responses can be normalized to their steady-state mean, followed by final normalization of the averaged response.
        * PlasmaTree: Uses `weighted_mode_avr` to find the most common trace shape from response collections, which inherently handles variations without explicit Y-correction.
    * **Quality Control (QC):** PlasmaTree has a `resp_quality` metric based on deviation from initial average and uses a `toolow_mask` for low input responses. This implementation uses direct steady-state value checks.
    * **Averaging:**
        * This implementation: `average_responses` performs weighted average of QC'd responses.
        * PlasmaTree: `weighted_mode_avr` uses 2D histogram analysis to determine representative traces.
    * **Output:** Both can plot low and high input responses based on configurable thresholds.

This Rust implementation offers a comprehensive and configurable analysis pipeline for flight controller performance evaluation with sophisticated signal processing techniques and detailed visualization capabilities.
