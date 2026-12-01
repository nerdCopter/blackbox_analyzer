// src/plot_functions/plot_gyro_spectrums.rs

use ndarray::{s, Array1};
use std::error::Error;

use crate::axis_names::AXIS_NAMES;
use crate::constants::{
    COLOR_GYRO_VS_UNFILT_FILT, COLOR_GYRO_VS_UNFILT_UNFILT, LINE_WIDTH_PLOT,
    PEAK_LABEL_MIN_AMPLITUDE, RPM_FILTER_COLOR, SPECTRUM_NOISE_FLOOR_HZ, SPECTRUM_Y_AXIS_FLOOR,
    SPECTRUM_Y_AXIS_HEADROOM_FACTOR, TUKEY_ALPHA,
};
use crate::data_analysis::calc_step_response; // For tukeywin
use crate::data_analysis::fft_utils; // For fft_forward
use crate::data_analysis::filter_delay;
use crate::data_analysis::filter_response;
use crate::data_input::log_data::LogRowData;
use crate::plot_framework::{
    draw_dual_spectrum_plot, AxisSpectrum, PlotConfig, PlotSeries, CUTOFF_LINE_DOTTED_PREFIX,
    CUTOFF_LINE_PREFIX,
};
use crate::plot_functions::peak_detection::find_and_sort_peaks_with_threshold;
use crate::types::AllFFTData;
use plotters::style::RGBColor;

/// Per-axis spectrum peaks and filtering delay (unfiltered gyro)
pub struct GyroSpectrumAxisResult {
    pub axis_name: &'static str,
    pub peaks: Vec<(f64, f64)>, // (freq_hz, amplitude); [0] = primary, rest = subordinates
    pub delay_ms: Option<f32>,
    pub delay_confidence: Option<f32>, // 0.0–1.0
}

/// Gyro spectrum analysis: per-axis peaks and filtering delay
pub struct GyroAnalysisResult {
    pub axes: Vec<GyroSpectrumAxisResult>,
}

/// Generates a stacked plot with two columns per axis, showing Unfiltered and Filtered Gyro spectrums.
/// Now includes filter response curve overlays based on header metadata.
pub fn plot_gyro_spectrums(
    log_data: &[LogRowData],
    root_name: &str,
    sample_rate: Option<f64>,
    header_metadata: Option<&[(String, String)]>,
    show_butterworth: bool,
    using_debug_fallback: bool,
    debug_mode_name: Option<&str>,
) -> Result<GyroAnalysisResult, Box<dyn Error>> {
    // Clone debug mode name to move into closures
    let debug_mode_name_owned = debug_mode_name.map(|s| s.to_string());
    let output_file = format!("{root_name}_Gyro_Spectrums_comparative.png");
    let plot_type_name = "Gyro Spectrums";

    let sr_value = if let Some(sr) = sample_rate {
        sr
    } else {
        println!("\nINFO: Skipping Gyro Spectrum Plot: Sample rate could not be determined.");
        return Ok(GyroAnalysisResult { axes: vec![] });
    };

    // Calculate filtering delay using enhanced cross-correlation
    let delay_analysis =
        filter_delay::calculate_average_filtering_delay_comparison(log_data, sr_value);
    let axis_delays = delay_analysis.axis_delays.clone();
    let delay_comparison_results = if !delay_analysis.results.is_empty() {
        Some(delay_analysis.results)
    } else {
        None
    };

    let filter_config = header_metadata.map(filter_response::parse_filter_config);

    // Extract gyro rate once for proper Nyquist calculation
    let gyro_rate_hz = filter_response::extract_gyro_rate(header_metadata).unwrap_or(8000.0); // Default 8kHz

    // Extract dynamic notch range for graphical visualization
    let dynamic_notch_range = filter_response::extract_dynamic_notch_range(header_metadata);

    // The RPM notch runs at the PID loop rate (gyro rate / pid_process_denom)
    let rpm_filter_rate_hz = filter_response::extract_rpm_filter_rate(header_metadata);

    // Extract RPM filter configuration for Betaflight
    let rpm_filter_config = filter_response::extract_rpm_filter_config(header_metadata);

    // Debug output for RPM filter detection
    if let Some(ref config) = rpm_filter_config {
        let weights_str = config.weights_percent_display();
        println!(
            "RPM Filter detected: {} harmonics, Q: {:.0}, min: {:.0}Hz, weights: [{}]",
            config.harmonics, config.q_factor, config.min_hz, weights_str
        );
    }

    // Median motor fundamental from logged eRPM and header motor_poles (same for every axis).
    // No eRPM or no pole count: the RPM overlay is not drawn; no frequency is guessed.
    let rpm_base_hz = rpm_filter_config
        .as_ref()
        .and_then(|c| filter_response::rpm_motor_frequencies(log_data, c, &[]))
        .map(|f| f.pooled);

    let mut all_fft_raw_data: AllFFTData = Default::default();
    let mut global_max_y_unfilt = 0.0f64;
    let mut global_max_y_filt = 0.0f64;
    let mut overall_max_y_amplitude = 0.0f64;

    // Iterate safely over the minimum of AXIS_NAMES.len() and the fixed array size
    let axis_count = AXIS_NAMES.len().min(3); // gyro arrays are [Option<f64>; 3]
    for axis_idx in 0..axis_count {
        let axis_name = AXIS_NAMES[axis_idx];

        // No unfiltered/debug-fallback data anywhere for this axis: render filtered gyro alone.
        let filtered_only = super::axis_lacks_unfiltered_data(log_data, axis_idx);

        let mut unfilt_samples: Vec<f32> = Vec::new();
        let mut filt_samples: Vec<f32> = Vec::new();

        if filtered_only {
            for row in log_data {
                if let Some(filt_val) = row.gyro[axis_idx] {
                    filt_samples.push(filt_val as f32);
                }
            }
        } else {
            // Matched-pair extraction keeps the two vectors index-aligned for the
            // cross-correlation delay calculation below.
            for row in log_data {
                if let (Some(unfilt_val), Some(filt_val)) =
                    (row.gyro_unfilt[axis_idx], row.gyro[axis_idx])
                {
                    unfilt_samples.push(unfilt_val as f32);
                    filt_samples.push(filt_val as f32);
                }
            }
        }

        if filt_samples.is_empty() {
            println!(
                "  No filtered gyro data for {axis_name} axis. Skipping spectrum peak analysis."
            );
            continue;
        }

        let min_len = if filtered_only {
            filt_samples.len()
        } else {
            unfilt_samples.len().min(filt_samples.len())
        };
        if min_len == 0 {
            println!("  Not enough common gyro data for {axis_name} axis. Skipping spectrum peak analysis.");
            continue;
        }

        let filt_samples_slice = &filt_samples[0..min_len];
        let window_func = calc_step_response::tukeywin(min_len, TUKEY_ALPHA);
        let fft_padded_len = min_len.next_power_of_two();

        let mut padded_filt = Array1::<f32>::zeros(fft_padded_len);
        padded_filt
            .slice_mut(s![0..min_len])
            .assign(&(&Array1::from_vec(filt_samples_slice.to_vec()) * &window_func));
        let filt_spec = fft_utils::fft_forward(&padded_filt);

        if filt_spec.is_empty() {
            println!("  FFT computation failed or resulted in empty spectrum for {axis_name} axis. Skipping spectrum peak analysis.");
            continue;
        }

        let freq_step = sr_value / fft_padded_len as f64;
        let num_unique_freqs = if fft_padded_len % 2 == 0 {
            fft_padded_len / 2 + 1
        } else {
            fft_padded_len.div_ceil(2)
        };

        if filtered_only {
            let filt_series_data: Vec<(f64, f64)> = (0..num_unique_freqs)
                .map(|i| (i as f64 * freq_step, filt_spec[i].norm() as f64))
                .collect();

            let noise_floor_sample_idx = (SPECTRUM_NOISE_FLOOR_HZ / freq_step).max(0.0) as usize;
            let max_amp_after_noise_floor_filt = filt_series_data
                .get(noise_floor_sample_idx..)
                .map_or(0.0, |data_slice| {
                    data_slice
                        .iter()
                        .map(|&(_, amp)| amp)
                        .fold(0.0f64, |max_val, amp| max_val.max(amp))
                });
            let y_max_filt_for_range = SPECTRUM_Y_AXIS_FLOOR
                .max(max_amp_after_noise_floor_filt * SPECTRUM_Y_AXIS_HEADROOM_FACTOR);

            // No peak detection on filtered-only plots; no unfiltered series/peaks in this mode.
            all_fft_raw_data[axis_idx] =
                Some((Vec::new(), Vec::new(), filt_series_data, Vec::new()));
            global_max_y_filt = global_max_y_filt.max(y_max_filt_for_range);
            continue;
        }

        let unfilt_samples_slice = &unfilt_samples[0..min_len];
        let mut padded_unfilt = Array1::<f32>::zeros(fft_padded_len);
        padded_unfilt
            .slice_mut(s![0..min_len])
            .assign(&(&Array1::from_vec(unfilt_samples_slice.to_vec()) * &window_func));
        let unfilt_spec = fft_utils::fft_forward(&padded_unfilt);

        if unfilt_spec.is_empty() {
            println!("  FFT computation failed or resulted in empty spectrums for {axis_name} axis. Skipping spectrum peak analysis.");
            continue;
        }

        let mut unfilt_series_data: Vec<(f64, f64)> = Vec::new();
        let mut filt_series_data: Vec<(f64, f64)> = Vec::new();
        let freq_step = sr_value / fft_padded_len as f64;
        let num_unique_freqs = if fft_padded_len % 2 == 0 {
            fft_padded_len / 2 + 1
        } else {
            fft_padded_len.div_ceil(2)
        };

        let mut primary_peak_unfilt: Option<(f64, f64)> = None;
        let mut primary_peak_filt: Option<(f64, f64)> = None;

        for i in 0..num_unique_freqs {
            let freq_val = i as f64 * freq_step;
            let amp_unfilt = unfilt_spec[i].norm() as f64;
            let amp_filt = filt_spec[i].norm() as f64;
            unfilt_series_data.push((freq_val, amp_unfilt));
            filt_series_data.push((freq_val, amp_filt));

            if freq_val >= SPECTRUM_NOISE_FLOOR_HZ {
                if amp_unfilt > primary_peak_unfilt.map_or(0.0, |(_, amp)| amp) {
                    primary_peak_unfilt = Some((freq_val, amp_unfilt));
                }
                if amp_filt > primary_peak_filt.map_or(0.0, |(_, amp)| amp) {
                    primary_peak_filt = Some((freq_val, amp_filt));
                }
            }
        }

        let unfilt_peaks_for_plot = find_and_sort_peaks_with_threshold(
            &unfilt_series_data,
            primary_peak_unfilt,
            axis_name,
            "Unfiltered",
            PEAK_LABEL_MIN_AMPLITUDE,
        );
        // Per issue #92: Skip peak detection on filtered plots entirely - they won't be rendered
        let filt_peaks_for_plot = Vec::new();

        let noise_floor_sample_idx = (SPECTRUM_NOISE_FLOOR_HZ / freq_step).max(0.0) as usize;
        let max_amp_after_noise_floor_unfilt = unfilt_series_data
            .get(noise_floor_sample_idx..)
            .map_or(0.0, |data_slice| {
                data_slice
                    .iter()
                    .map(|&(_, amp)| amp)
                    .fold(0.0f64, |max_val, amp| max_val.max(amp))
            });
        let max_amp_after_noise_floor_filt =
            filt_series_data
                .get(noise_floor_sample_idx..)
                .map_or(0.0, |data_slice| {
                    data_slice
                        .iter()
                        .map(|&(_, amp)| amp)
                        .fold(0.0f64, |max_val, amp| max_val.max(amp))
                });

        let y_max_unfilt_for_range = SPECTRUM_Y_AXIS_FLOOR
            .max(max_amp_after_noise_floor_unfilt * SPECTRUM_Y_AXIS_HEADROOM_FACTOR);
        let y_max_filt_for_range = SPECTRUM_Y_AXIS_FLOOR
            .max(max_amp_after_noise_floor_filt * SPECTRUM_Y_AXIS_HEADROOM_FACTOR);

        all_fft_raw_data[axis_idx] = Some((
            unfilt_series_data,
            unfilt_peaks_for_plot,
            filt_series_data,
            filt_peaks_for_plot,
        ));
        global_max_y_unfilt = global_max_y_unfilt.max(y_max_unfilt_for_range);
        global_max_y_filt = global_max_y_filt.max(y_max_filt_for_range);
    }

    overall_max_y_amplitude = overall_max_y_amplitude
        .max(global_max_y_unfilt)
        .max(global_max_y_filt);
    if overall_max_y_amplitude < SPECTRUM_Y_AXIS_FLOOR {
        overall_max_y_amplitude = SPECTRUM_Y_AXIS_FLOOR;
    }

    // Extract per-axis peaks and delay before the closure takes ownership of all_fft_raw_data
    let gyro_axes: Vec<GyroSpectrumAxisResult> = (0..axis_count)
        .map(|axis_idx| {
            let peaks = all_fft_raw_data[axis_idx]
                .as_ref()
                .map_or(vec![], |(_, unfilt_peaks, _, _)| unfilt_peaks.clone());
            let (delay_ms, delay_confidence) = axis_delays
                .get(axis_idx)
                .and_then(|d| *d)
                .map_or((None, None), |(d, c)| (Some(d), Some(c)));
            GyroSpectrumAxisResult {
                axis_name: AXIS_NAMES[axis_idx],
                peaks,
                delay_ms,
                delay_confidence,
            }
        })
        .collect();

    draw_dual_spectrum_plot(&output_file, root_name, plot_type_name, move |axis_index| {
        if let Some((unfilt_series_data, unfilt_peaks, filt_series_data, filt_peaks)) =
            all_fft_raw_data[axis_index].as_ref().cloned()
        {
            // No unfiltered spectrum data for this axis (filtered-only mode) —
            // skip building the unfiltered column entirely so it falls through to the
            // existing "Data Unavailable" rendering instead of showing filter-curve
            // overlays with no underlying spectrum trace.
            let filtered_only = unfilt_series_data.is_empty();

            let max_freq_val = sr_value / 2.0;
            let x_range = 0.0..max_freq_val * 1.05;
            let y_range_for_all_clone = 0.0..overall_max_y_amplitude;

            let unfiltered_plot_config = if filtered_only {
                None
            } else {
                // Build series in Betaflight signal path order:
                // 1. Unfiltered Gyro (raw)
                // 2. Dynamic Notch (first applied filter)
                // 3. RPM Filter (if configured - not yet implemented)
                // 4. Gyro LPF1 (static or dynamic)
                // 5. Gyro LPF2 (static)
                // 6. IMUF (if configured)
                let mut unfilt_plot_series = vec![];

                // 1. Unfiltered Gyro (raw data)
                unfilt_plot_series.push(PlotSeries {
                    data: unfilt_series_data,
                    label: {
                        // Check if dynamic LPF is being used to enhance the legend
                        let base_label = if let Some(ref config) = filter_config {
                            let (has_dynamic, min_cutoff, max_cutoff) =
                                filter_response::check_gyro_dynamic_lpf_usage(config);
                            if has_dynamic {
                                format!(
                                    "Unfiltered Gyro (Dynamic LPF {:.0}-{:.0}Hz)",
                                    min_cutoff, max_cutoff
                                )
                            } else {
                                "Unfiltered Gyro".to_string()
                            }
                        } else {
                            "Unfiltered Gyro".to_string()
                        };
                        super::format_debug_suffix(
                            &base_label,
                            using_debug_fallback,
                            debug_mode_name_owned.as_deref(),
                        )
                    },
                    color: *COLOR_GYRO_VS_UNFILT_UNFILT,
                    stroke_width: LINE_WIDTH_PLOT,
                });

                // 2. Dynamic Notch (second in signal path - if configured)
                // Check if dynamic notch applies to this axis (Emuflight can exclude Yaw)
                let dynamic_notch_config = dynamic_notch_range.as_ref();
                let show_dynamic_notch = if let Some(config) = dynamic_notch_config {
                    // axis_index: 0=Roll, 1=Pitch, 2=Yaw
                    if axis_index == 2 && !config.applies_to_yaw {
                        false // Skip Yaw if dynamic notch is RP-only
                    } else {
                        true
                    }
                } else {
                    false
                };

                // Add Dynamic Notch legend entry in correct signal path position (before RPM filter)
                if show_dynamic_notch {
                    if let Some(config) = dynamic_notch_config {
                        unfilt_plot_series.push(PlotSeries {
                            data: vec![], // No data - just for legend
                            label: format!(
                                "Dynamic Notch range: {:.0}-{:.0}Hz, {} notch{}, Q: {:.0}{}",
                                config.min_hz,
                                config.max_hz,
                                config.notch_count,
                                if config.notch_count > 1 { "es" } else { "" },
                                config.q_factor,
                                if !config.applies_to_yaw {
                                    " (RP only)"
                                } else {
                                    ""
                                }
                            ),
                            color: RGBColor(147, 112, 219), // Medium purple - matches shading
                            stroke_width: 1,
                        });
                    }
                }

                // 3. RPM Filter (if configured - Betaflight only)
                // Signal path order: Dynamic Notch → RPM Filter → Gyro LPF1 → Gyro LPF2 → IMUF
                if let (Some(rpm_config), Some(motor_base_hz)) =
                    (rpm_filter_config.as_ref(), rpm_base_hz)
                {
                    // Generate RPM filter notch curves
                    let rpm_curves = filter_response::generate_rpm_filter_curves(
                        rpm_config,
                        motor_base_hz.median,
                        max_freq_val,
                        1000, // Number of points for smooth curves
                        rpm_filter_rate_hz,
                    );

                    // Use subtle blue color to distinguish from other filters
                    let rpm_filter_color =
                        RGBColor(RPM_FILTER_COLOR.0, RPM_FILTER_COLOR.1, RPM_FILTER_COLOR.2); // Steel blue

                    // Draw individual RPM curves

                    for item in rpm_curves.iter() {
                        let (_harmonic_num, _label, rpm_curve_data, _center_hz) = item;
                        if !rpm_curve_data.is_empty() {
                            // Scale RPM filter response to overlay on spectrum
                            let filter_curve_amplitude = overall_max_y_amplitude * 0.3;
                            let filter_curve_offset = overall_max_y_amplitude * 0.05;

                            let scaled_rpm_response: Vec<(f64, f64)> = rpm_curve_data
                                .iter()
                                .filter(|(freq, _)| *freq <= max_freq_val)
                                .map(|(freq, response)| {
                                    let scaled_amplitude =
                                        filter_curve_offset + (response * filter_curve_amplitude);
                                    (*freq, scaled_amplitude)
                                })
                                .collect();

                            // Add curve with empty label (won't appear in legend)
                            unfilt_plot_series.push(PlotSeries {
                                data: scaled_rpm_response,
                                label: String::new(), // Empty label = no legend entry
                                color: rpm_filter_color,
                                stroke_width: 1,
                            });
                        }
                    }

                    // Add single legend-only series (no data, just for legend)
                    unfilt_plot_series.push(PlotSeries {
                        data: vec![], // No data - just for legend
                        label: filter_response::rpm_filter_legend_text(
                            rpm_config,
                            &motor_base_hz,
                            max_freq_val,
                            rpm_filter_rate_hz,
                        ),
                        color: rpm_filter_color,
                        stroke_width: 1,
                    });
                } else if let Some(rpm_config) = rpm_filter_config.as_ref() {
                    unfilt_plot_series.push(PlotSeries {
                        data: vec![], // No data - just for legend
                        label: format!(
                            "RPM Filter ({}): not drawn, log has no eRPM or motor_poles",
                            rpm_config.harmonics
                        ),
                        color: RGBColor(RPM_FILTER_COLOR.0, RPM_FILTER_COLOR.1, RPM_FILTER_COLOR.2),
                        stroke_width: 1,
                    });
                }

                // 4-6. Gyro LPF1, LPF2, IMUF filters
                // Add filter response curves to unfiltered plot if available
                if let Some(ref config) = filter_config {
                    // Use gyro rate for Nyquist, not logging rate - filters operate at gyro frequency
                    let max_freq = gyro_rate_hz / 2.0; // Proper gyro Nyquist frequency
                    let num_points = 1000; // More points for smooth curves

                    // Generate individual filter response curves for this axis
                    let filter_curves = filter_response::generate_individual_filter_curves(
                        &config.gyro[axis_index],
                        max_freq,
                        num_points,
                        show_butterworth,
                    );

                    // Filter colors matching Betaflight signal path order:
                    // LPF1 (4th filter) - Crimson/Red
                    // LPF2 (5th filter) - Orange
                    // IMUF (6th filter) - Brown/Dark Red
                    let filter_colors = [
                        RGBColor(220, 20, 60), // Crimson for LPF1 (first in filter chain after notches)
                        RGBColor(255, 140, 0), // Dark orange for LPF2
                        RGBColor(139, 69, 19), // Saddle brown for IMUF
                    ];

                    for (curve_idx, (label, curve_data, cutoff_hz_ref)) in
                        filter_curves.iter().enumerate()
                    {
                        if !curve_data.is_empty() {
                            // Show filter response as a normalized curve overlaid on the spectrum
                            // Use a fixed amplitude scale that makes the cutoff frequency visible
                            let filter_curve_amplitude = overall_max_y_amplitude * 0.3; // 30% of max spectrum height
                            let filter_curve_offset = overall_max_y_amplitude * 0.05; // Offset from bottom

                            let scaled_response: Vec<(f64, f64)> = curve_data
                                .iter()
                                // Keep overlay within the plotted spectrum range
                                .filter(|(freq, _)| *freq <= max_freq_val)
                                .map(|(freq, response)| {
                                    // Scale response from [0,1] to [offset, offset + amplitude]
                                    let scaled_amplitude =
                                        filter_curve_offset + (response * filter_curve_amplitude);
                                    (*freq, scaled_amplitude)
                                })
                                .collect();

                            // Create filter response series - use gray for per-stage curves
                            let curve_color = if label.contains("per-stage") {
                                RGBColor(128, 128, 128) // Gray for per-stage PT1 cutoffs
                            } else {
                                filter_colors[curve_idx % filter_colors.len()] // Standard colors for combined response curves
                            };

                            unfilt_plot_series.push(PlotSeries {
                                data: scaled_response,
                                label: label.clone(),
                                color: curve_color,
                                stroke_width: 2,
                            });

                            // Add vertical cutoff indicator line (no legend entry)
                            let cutoff_hz = *cutoff_hz_ref;
                            if !cutoff_hz.is_finite() {
                                continue;
                            }

                            // Use dotted line and different color for IMUF per-stage cutoffs
                            let (cutoff_prefix, cutoff_color) = if label.contains("per-stage") {
                                // Per-stage cutoffs: dotted line with muted gray color to show Butterworth correction
                                (CUTOFF_LINE_DOTTED_PREFIX, RGBColor(128, 128, 128))
                            // Gray for per-stage values
                            } else {
                                // Combined cutoffs: solid line with filter color to show effective response
                                (
                                    CUTOFF_LINE_PREFIX,
                                    filter_colors[curve_idx % filter_colors.len()],
                                )
                            };

                            unfilt_plot_series.push(PlotSeries {
                                data: vec![(cutoff_hz, 0.0), (cutoff_hz, overall_max_y_amplitude)],
                                label: format!("{}{}", cutoff_prefix, cutoff_hz), // Special prefix to avoid legend
                                color: cutoff_color,
                                stroke_width: 1,
                            });
                        }
                    }

                    // Add IMUF parameters to legend (Q and W parameters)
                    if let Some(ref imuf) = config.gyro[axis_index].imuf {
                        let imuf_label = format!(
                            "IMUF Config: Q={:.1}, W={:.0}",
                            imuf.q_factor,
                            imuf.pseudo_kalman_w.unwrap_or(0.0)
                        );
                        unfilt_plot_series.push(PlotSeries {
                            data: vec![], // No data - just for legend
                            label: imuf_label,
                            color: RGBColor(200, 200, 200), // Light gray - no visible line
                            stroke_width: 0,
                        });
                    }
                }

                // Create dynamic notch frequency range visualization if configured
                // Only show on axes where dynamic notch applies (respect RP-only setting)
                // Note: Legend entry is added in series above, this only adds the shaded region
                let frequency_ranges = if show_dynamic_notch {
                    if let Some(config) = dynamic_notch_config {
                        use crate::plot_framework::FrequencyRange;
                        use plotters::style::RGBColor;

                        Some(vec![FrequencyRange {
                            min_hz: config.min_hz,
                            max_hz: config.max_hz,
                            color: RGBColor(147, 112, 219), // Medium purple
                            opacity: 0.15,                  // Semi-transparent
                            label: String::new(), // Empty label - legend already added above
                        }])
                    } else {
                        None
                    }
                } else {
                    None
                };

                Some(PlotConfig {
                    title: format!("{} Unfiltered Gyro Spectrum", AXIS_NAMES[axis_index]),
                    x_range: x_range.clone(),
                    y_range: y_range_for_all_clone.clone(),
                    series: unfilt_plot_series,
                    x_label: "Frequency (Hz)".to_string(),
                    y_label: "Amplitude".to_string(),
                    peaks: unfilt_peaks,
                    // MINIMAL CHANGE: Initialize new fields to Some for linear amplitude plots
                    peak_label_threshold: Some(PEAK_LABEL_MIN_AMPLITUDE),
                    peak_label_format_string: Some("{:.0}".to_string()),
                    frequency_ranges, // Dynamic notch only on unfiltered plot
                })
            };

            let filt_plot_series = vec![PlotSeries {
                data: filt_series_data,
                label: if let Some(ref results) = delay_comparison_results {
                    // Show comparison of both methods if available - NO AVERAGING
                    let mut method_strings = Vec::new();
                    for result in results.iter() {
                        if let Some(freq) = result.frequency_hz {
                            method_strings.push(format!(
                                "{}: {:.1}ms@{:.0}Hz(c:{:.0}%)",
                                match result.method.as_str() {
                                    "Enhanced Cross-Correlation" => "Delay",
                                    _ => "Unknown",
                                },
                                result.delay_ms,
                                freq,
                                result.confidence * 100.0
                            ));
                        } else {
                            method_strings.push(format!(
                                "{}: {:.1}ms(c:{:.0}%)",
                                match result.method.as_str() {
                                    "Enhanced Cross-Correlation" => "Delay",
                                    _ => "Unknown",
                                },
                                result.delay_ms,
                                result.confidence * 100.0
                            ));
                        }
                    }
                    if method_strings.is_empty() {
                        "Filtered Gyro".to_string()
                    } else {
                        format!("Filtered Gyro - {}", method_strings.join(" vs "))
                    }
                } else {
                    "Filtered Gyro".to_string()
                },
                color: *COLOR_GYRO_VS_UNFILT_FILT,
                stroke_width: LINE_WIDTH_PLOT,
            }];

            let filtered_plot_config = Some(PlotConfig {
                title: format!("{} Filtered Gyro Spectrum", AXIS_NAMES[axis_index]),
                x_range,
                y_range: y_range_for_all_clone,
                series: filt_plot_series,
                x_label: "Frequency (Hz)".to_string(),
                y_label: "Amplitude".to_string(),
                peaks: filt_peaks,
                peak_label_threshold: None, // No peak labels on filtered plot per issue #92
                peak_label_format_string: None,
                frequency_ranges: None, // No dynamic notch on filtered plot (already applied)
            });

            Some(AxisSpectrum {
                unfiltered: unfiltered_plot_config,
                filtered: filtered_plot_config,
            })
        } else {
            Some(AxisSpectrum {
                unfiltered: None,
                filtered: None,
            })
        }
    })?;

    Ok(GyroAnalysisResult { axes: gyro_axes })
}

// src/plot_functions/plot_gyro_spectrums.rs
