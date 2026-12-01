// src/data_input/log_parser.rs

use csv::ReaderBuilder;
use std::error::Error;
use std::fs::File;
use std::io::{BufRead, BufReader, Seek, SeekFrom};
use std::path::Path;

use crate::constants::{DEBUG_MODE_GYRO_SCALED, HEADER_METADATA_DEBUG_SAMPLE_LIMIT};
use crate::data_input::log_data::LogRowData;
use crate::types::LogParseResult;

/// Reads a separate .headers.csv file and extracts header metadata key-value pairs
fn read_headers_csv(headers_file_path: &Path) -> Result<Vec<(String, String)>, Box<dyn Error>> {
    let mut header_metadata = Vec::new();
    let file = File::open(headers_file_path)?;
    let mut reader = ReaderBuilder::new()
        .has_headers(false) // Headers files typically don't have a header row
        .trim(csv::Trim::All)
        .from_reader(BufReader::new(file));

    for result in reader.records() {
        match result {
            Ok(record) => {
                if record.len() >= 2 {
                    let key = record
                        .get(0)
                        .unwrap_or("")
                        .trim()
                        .trim_matches('"')
                        .to_string();
                    let value = record
                        .get(1)
                        .unwrap_or("")
                        .trim()
                        .trim_matches('"')
                        .to_string();
                    if !key.is_empty() {
                        header_metadata.push((key, value));
                    }
                }
            }
            Err(e) => {
                println!("⚠️  Error parsing headers CSV line: {e}");
                // Continue processing other lines
            }
        }
    }

    Ok(header_metadata)
}

/// Detects dynamically-indexed CSV columns matching `<prefix><N>]` (e.g. `eRPM[0]`), returning
/// (channel_num, csv_idx) pairs sorted by channel number. Channel numbers are preserved (not
/// compacted to discovery order) so callers can align against another independently-gapped
/// channel set — see erpm_indices construction above, which aligns to motor channel numbers.
fn find_indexed_channel_pairs(
    header_record: &csv::StringRecord,
    prefix: &str,
    debug_mode: bool,
    label: &str,
) -> Vec<(usize, usize)> {
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for (csv_idx, header) in header_record.iter().enumerate() {
        if let Some(num_str) = header
            .trim()
            .strip_prefix(prefix)
            .and_then(|s| s.strip_suffix(']'))
        {
            if let Ok(num) = num_str.parse::<usize>() {
                pairs.push((num, csv_idx));
            }
        }
    }
    pairs.sort_by_key(|&(num, _)| num);

    if !pairs.is_empty() {
        let mut expected = 0usize;
        for &(num, _) in &pairs {
            if debug_mode && expected < num {
                println!(
                    "⚠️  Gap detected in {label} indices: {label}[{expected}] through {label}[{}]",
                    num - 1
                );
            }
            expected = num.saturating_add(1);
        }
        if debug_mode {
            println!(
                "Detected {} {} channels: {label}[{}] through {label}[{}]",
                pairs.len(),
                label,
                pairs.first().map(|&(n, _)| n).unwrap_or(0),
                pairs.last().map(|&(n, _)| n).unwrap_or(0)
            );
        }
    }

    pairs
}

/// Aligns a set of (channel_num, csv_idx) pairs to a reference channel-number sequence,
/// returning one slot per reference entry: `Some(csv_idx)` if that exact channel number has
/// data, `None` otherwise. Used to keep `erpms[i]` pointing at the same physical motor channel
/// as `motors[i]` even when motor[] and eRPM[] have different gaps — see erpm_indices above.
fn align_channel_indices(
    reference_channel_numbers: &[usize],
    available: Vec<(usize, usize)>,
) -> Vec<Option<usize>> {
    let by_channel: std::collections::HashMap<usize, usize> = available.into_iter().collect();
    reference_channel_numbers
        .iter()
        .map(|ch| by_channel.get(ch).copied())
        .collect()
}

/// Decides whether debug[0-2] should be used as a gyroUnfilt fallback, and the console
/// message (if any) explaining the decision. Pulled out of `parse_log_file` so the
/// header-coverage/debug_mode branching can be unit tested without file I/O.
///
/// `have_gyro_unfilt` only requires Roll+Pitch (`ROLL_PITCH_AXIS_COUNT`): some firmware
/// configs legitimately omit Yaw from gyroUnfilt logging, so Yaw's absence alone must not
/// disable the fallback — the per-axis merge in `parse_log_file` still picks gyroUnfilt over
/// debug per axis when both exist, so Yaw independently falls back to debug when needed.
/// debug[0-2] fallback is only valid when debug_mode=GYRO_SCALED (6); other debug modes do
/// not populate debug[0-2] with raw gyro data.
fn resolve_gyro_unfilt_fallback(
    gyro_unfilt_header_found: &[bool; 3],
    debug_header_found: &[bool; 4],
    debug_mode_val: Option<u32>,
) -> (bool, Option<String>) {
    let have_gyro_unfilt = gyro_unfilt_header_found
        .iter()
        .take(crate::axis_names::ROLL_PITCH_AXIS_COUNT)
        .all(|&found| found);
    let have_debug_axes = debug_header_found.iter().take(3).any(|&found| found);

    if have_gyro_unfilt {
        (false, None)
    } else if have_debug_axes {
        match debug_mode_val {
            Some(DEBUG_MODE_GYRO_SCALED) => (
                true,
                Some(
                    "  ⚠️  Using debug[0-2] as gyroUnfilt fallback (debug_mode=GYRO_SCALED)"
                        .to_string(),
                ),
            ),
            Some(mode) => (
                false,
                Some(format!(
                    "  ⚠️  Skipping debug[0-2] gyroUnfilt fallback: debug_mode={mode} is not GYRO_SCALED ({DEBUG_MODE_GYRO_SCALED}) — unfiltered gyro analysis unavailable"
                )),
            ),
            None => (
                true,
                Some(
                    "  ⚠️  Using debug[0-2] as gyroUnfilt fallback (debug_mode unknown, assuming GYRO_SCALED)"
                        .to_string(),
                ),
            ),
        }
    } else {
        (
            false,
            Some(
                "  ⚠️  No gyroUnfilt (Roll/Pitch) or debug[0-2] fallback available — unfiltered gyro analysis unavailable, affected plots will be skipped"
                    .to_string(),
            ),
        )
    }
}

// (key-value pairs, CSV data start offset, sidecar .headers.csv actually contributed entries)
type HeaderMetadata = (Vec<(String, String)>, u64, bool);

/// Reads header metadata only (separate `.headers.csv` sidecar, then embedded header lines),
/// stopping at the CSV data row. Shared by `parse_log_file` and the aircraft-grouping pre-scan
/// so header lines are never read as part of the full data-row parse.
///
/// Returns the collected metadata, the byte offset where the CSV data header row starts, and
/// whether a `.headers.csv` sidecar actually contributed entries (vs. merely existing but
/// failing to parse, or not existing at all — both fall through to the embedded scan below).
fn read_header_metadata(
    input_file_path: &Path,
    debug_mode: bool,
) -> Result<HeaderMetadata, Box<dyn Error>> {
    let mut header_metadata: Vec<(String, String)> = Vec::new();

    // First, check for separate .headers.csv file (Type 1)
    let headers_file_path = {
        let file_stem = input_file_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("");
        input_file_path.with_file_name(format!("{file_stem}.headers.csv"))
    };

    let mut used_headers_file = false;
    if headers_file_path.exists() {
        if debug_mode {
            println!("Found separate headers file: {headers_file_path:?}");
        }
        match read_headers_csv(&headers_file_path) {
            Ok(mut headers_metadata) => {
                if debug_mode {
                    println!(
                        "Successfully read {} entries from headers file",
                        headers_metadata.len()
                    );
                }
                used_headers_file = !headers_metadata.is_empty();
                header_metadata.append(&mut headers_metadata);
            }
            Err(e) => {
                println!("⚠️  Failed to read headers file: {e}");
            }
        }
    }

    let csv_start_position: u64;

    // Next, extract embedded header metadata from the CSV file itself (Type 2)
    // Single-pass file reading: extract header metadata and find CSV start position
    {
        let mut file = File::open(input_file_path)?;
        let mut reader = BufReader::new(&mut file);
        let mut line_buffer = String::new();
        let mut current_position = 0u64;

        loop {
            line_buffer.clear();
            let bytes_read = reader.read_line(&mut line_buffer)?;
            if bytes_read == 0 {
                return Err("Reached end of file without finding CSV headers".into());
            }

            let trimmed_line = line_buffer.trim();

            // Skip empty lines
            if trimmed_line.is_empty() {
                current_position += bytes_read as u64;
                continue;
            }

            // Check if this line contains the CSV headers
            if trimmed_line.contains("time")
                && (trimmed_line.contains("axisP") || trimmed_line.contains("gyroADC"))
            {
                csv_start_position = current_position;
                if debug_mode {
                    println!("Found CSV headers at file position {csv_start_position}");
                }
                break;
            }

            // Parse metadata line directly without CSV reader (more efficient)
            if trimmed_line.contains(',') {
                let parts: Vec<&str> = trimmed_line.splitn(2, ',').collect();
                if parts.len() == 2 {
                    let key = parts[0].trim().trim_matches('"').to_string();
                    let value = parts[1].trim().trim_matches('"').to_string();
                    if !key.is_empty() {
                        header_metadata.push((key, value));
                    }
                }
            }

            current_position += bytes_read as u64;
        }
    }

    if debug_mode && !header_metadata.is_empty() {
        println!("Sample header metadata:");
        for (i, (key, value)) in header_metadata
            .iter()
            .take(HEADER_METADATA_DEBUG_SAMPLE_LIMIT)
            .enumerate()
        {
            println!("  {}: '{}' = '{}'", i + 1, key, value);
        }
        if header_metadata.len() > HEADER_METADATA_DEBUG_SAMPLE_LIMIT {
            println!(
                "  ... and {} more",
                header_metadata.len() - HEADER_METADATA_DEBUG_SAMPLE_LIMIT
            );
        }
    }

    Ok((header_metadata, csv_start_position, used_headers_file))
}

/// Reads only the header metadata for a log file and returns the `Craft name` value, when
/// present and non-empty. Used by aircraft grouping, before the full per-file parse, so a
/// craft-identity check never requires reading the (much larger) data rows.
///
/// Read failures (missing/unreadable file, no header found) fall back to `None` rather than
/// propagating an error — grouping is best-effort here, and any real parse failure surfaces
/// later when the file is actually parsed.
pub fn peek_craft_name(input_file_path: &Path, debug_mode: bool) -> Option<String> {
    let (header_metadata, _, _) = read_header_metadata(input_file_path, debug_mode).ok()?;
    header_metadata.iter().find_map(|(key, value)| {
        let value = value.trim();
        if key.eq_ignore_ascii_case("Craft name") && !value.is_empty() {
            Some(value.to_string())
        } else {
            None
        }
    })
}

/// Flags axes whose PID header (`rollPID`/`pitchPID`/`yawPID`) carries a zero D gain. Betaflight,
/// EmuFlight and INAV log `axisD[n]` only when `pid[n].D != 0`, which is the third field of that
/// header; D-Min/D-Max settings do not affect it. Returns false when the header is missing or its
/// P, I or D field is unparseable, so absence is never assumed to be zero.
fn zero_d_gain_axes(header_metadata: &[(String, String)]) -> [bool; 3] {
    let zero_d = |key: &str| {
        header_metadata
            .iter()
            .find(|(k, _)| k.trim().eq_ignore_ascii_case(key))
            .and_then(|(_, v)| {
                let mut fields = v.split(',').map(|f| f.trim().parse::<u32>());
                match (fields.next(), fields.next(), fields.next()) {
                    (Some(Ok(_)), Some(Ok(_)), Some(Ok(d))) => Some(d == 0),
                    _ => None,
                }
            })
            .unwrap_or(false)
    };
    [zero_d("rollPID"), zero_d("pitchPID"), zero_d("yawPID")]
}

/// Parses the CSV log file, extracts data, determines header presence, and calculates sample rate.
///
/// Returns a tuple containing:
/// 1. `Vec<LogRowData>`: All parsed log data rows.
/// 2. `Option<f64>`: The estimated sample rate in Hz.
/// 3. `[bool; 3]`: Flags indicating if f_term[0-2] headers were found.
/// 4. `[bool; 4]`: Flags indicating if setpoint[0-3] headers were found.
/// 5. `[bool; 3]`: Flags indicating if gyroADC[0-2] headers were found.
/// 6. `[bool; 3]`: Flags indicating if gyroUnfilt[0-2] headers were found.
/// 7. `[bool; 4]`: Flags indicating if debug[0-3] headers were found.
/// 8. `bool`: Whether debug[0-2] is being used as a gyroUnfilt fallback (debug_mode-validated).
/// 9. `Vec<(String, String)>`: Header metadata key-value pairs found before CSV headers.
/// 10. `Vec<usize>`: `motor[N]` header channel numbers, ascending; entry `i` is the channel of `LogRowData::motors[i]`.
pub fn parse_log_file(input_file_path: &Path, debug_mode: bool) -> LogParseResult {
    // --- Header Definition and Index Mapping ---
    let target_headers = [
        "time (us)", // 0
        "axisP[0]",
        "axisP[1]",
        "axisP[2]", // 1, 2, 3
        "axisI[0]",
        "axisI[1]",
        "axisI[2]", // 4, 5, 6
        "axisD[0]",
        "axisD[1]",
        "axisD[2]", // 7, 8, 9
        "axisF[0]",
        "axisF[1]",
        "axisF[2]", // 10, 11, 12
        "setpoint[0]",
        "setpoint[1]",
        "setpoint[2]",
        "setpoint[3]", // 13, 14, 15, 16 (setpoint[3] is throttle)
        "gyroADC[0]",
        "gyroADC[1]",
        "gyroADC[2]", // 17, 18, 19
        "gyroUnfilt[0]",
        "gyroUnfilt[1]",
        "gyroUnfilt[2]", // 20, 21, 22
        "debug[0]",
        "debug[1]",
        "debug[2]",
        "debug[3]", // 23, 24, 25, 26
        "rcCommand[0]",
        "rcCommand[1]",
        "rcCommand[2]",
        "rcCommand[3]", // 27, 28, 29, 30 (rcCommand[3] is throttle)
    ];

    // --- Header Metadata Extraction and CSV Position Tracking ---
    let (header_metadata, csv_start_position, used_headers_file) =
        read_header_metadata(input_file_path, debug_mode)?;

    if used_headers_file {
        println!(
            "Extracted {} total header metadata (separate header file)",
            header_metadata.len()
        );
    } else {
        println!(
            "Extracted {} total header metadata (embedded)",
            header_metadata.len()
        );
    }

    let mut setpoint_header_found = [false; 4];
    let mut gyro_header_found = [false; 3];
    let mut gyro_unfilt_header_found = [false; 3];
    let mut debug_header_found = [false; 4];
    let mut f_term_header_found = [false; 3];
    // Per-axis: axisD[axis] column is absent and treated as an intentional zero D term.
    let mut d_term_omitted = [false; 3];
    let mut rc_command_header_found = [false; 4];

    let header_indices: Vec<Option<usize>>;
    let mut motor_indices: Vec<usize> = Vec::new();
    let mut motor_channel_numbers: Vec<usize> = Vec::new();
    // Indexed to match motor_indices/motors (not raw channel number): erpm_indices[i] is the
    // CSV column for the same channel number as motor_indices[i], or None if that channel has
    // no eRPM column. Required because motor[] and eRPM[] can each independently have gaps —
    // compacting both by discovery order alone would misalign them when the gaps differ.
    let erpm_indices: Vec<Option<usize>>;
    let using_debug_fallback: bool;

    // Read CSV header and map target headers to indices.
    {
        let mut file = File::open(input_file_path)?;
        file.seek(SeekFrom::Start(csv_start_position))?;
        let mut reader = ReaderBuilder::new()
            .has_headers(true)
            .trim(csv::Trim::All)
            .from_reader(BufReader::new(file));
        let header_record = reader.headers()?.clone();
        if debug_mode {
            println!("Flight data keys found in CSV: {header_record:?}");
        }

        // Detect motor channels dynamically (motor[0] through motor[N-1])
        // Collect all motor headers with their (motor_num, csv_idx) pairs, allowing out-of-order
        let mut motor_pairs: Vec<(usize, usize)> = Vec::new();

        for (csv_idx, header) in header_record.iter().enumerate() {
            let trimmed = header.trim();
            if trimmed.starts_with("motor[") && trimmed.ends_with(']') {
                if let Some(num_str) = trimmed
                    .strip_prefix("motor[")
                    .and_then(|s| s.strip_suffix(']'))
                {
                    if let Ok(motor_num) = num_str.parse::<usize>() {
                        motor_pairs.push((motor_num, csv_idx));
                    }
                }
            }
        }

        // Sort by motor number to ensure consistent ordering
        motor_pairs.sort_by_key(|&(motor_num, _)| motor_num);

        // Validate sequence and collect any missing motor indices
        if !motor_pairs.is_empty() {
            let mut missing_indices: Vec<usize> = Vec::new();
            let mut expected_motor = 0usize;

            for &(motor_num, _) in &motor_pairs {
                // Collect all missing indices between expected and found
                while expected_motor < motor_num {
                    missing_indices.push(expected_motor);
                    expected_motor += 1;
                }
                expected_motor = motor_num + 1;
            }

            // Emit single consolidated warning if debug_mode and gaps detected
            if debug_mode && !missing_indices.is_empty() {
                let missing_str = missing_indices
                    .iter()
                    .map(|i| i.to_string())
                    .collect::<Vec<_>>()
                    .join(", ");
                println!(
                    "⚠️  Gap(s) detected in motor indices. Missing: motor[{}]",
                    missing_str
                );
            }

            // Populate motor_indices from sorted pairs
            for &(motor_num, csv_idx) in &motor_pairs {
                motor_indices.push(csv_idx);
                motor_channel_numbers.push(motor_num);
            }

            if debug_mode {
                println!(
                    "Detected {} motor outputs: motor[{}] through motor[{}]",
                    motor_indices.len(),
                    motor_pairs.first().map(|&(n, _)| n).unwrap_or(0),
                    motor_pairs.last().map(|&(n, _)| n).unwrap_or(0)
                );
            }
        }

        // Detect eRPM telemetry channels dynamically (eRPM[0] through eRPM[N-1]). Missing
        // entirely on logs without bidirectional DShot telemetry. Aligned to
        // motor_channel_numbers by channel number, not by discovery order, since motor[] and
        // eRPM[] can each independently have gaps.
        let erpm_pairs = find_indexed_channel_pairs(&header_record, "eRPM[", debug_mode, "eRPM");
        erpm_indices = align_channel_indices(&motor_channel_numbers, erpm_pairs);

        header_indices = target_headers
            .iter()
            .enumerate()
            .map(|(i, &target_header)| {
                if i == 0 {
                    // Special case for time header: check for both "time (us)" and "time"
                    header_record.iter().position(|h| {
                        let trimmed = h.trim();
                        trimmed == "time (us)" || trimmed == "time"
                    })
                } else {
                    header_record.iter().position(|h| h.trim() == target_header)
                }
            })
            .collect();

        if debug_mode {
            println!("Flight data key mapping:");
        }
        let mut essential_pid_headers_found = true;

        // D columns (Indices 7-9) are omitted by firmware when the axis D gain is zero.
        // Yaw D is always optional; roll/pitch D may be absent only with zero-gain metadata.
        let zero_d_gain = zero_d_gain_axes(&header_metadata);
        for axis in 0..crate::axis_names::AXIS_NAMES.len() {
            d_term_omitted[axis] =
                header_indices[7 + axis].is_none() && (axis == 2 || zero_d_gain[axis]);
        }

        // Check essential headers (Time, P, I; D unless omitted with zero gain).
        for i in 0..=8 {
            let name = target_headers[i];
            let found = header_indices[i].is_some();
            let omitted_d = i >= 7 && d_term_omitted[i - 7];
            if debug_mode {
                println!(
                    "  '{}': {}",
                    name,
                    if found {
                        "Found"
                    } else if omitted_d {
                        "Not Found (zero D gain, defaults to 0.0)"
                    } else {
                        "Not Found"
                    }
                );
            }
            if !found && !omitted_d {
                essential_pid_headers_found = false;
            }
        }

        // Check optional 'axisD[2]' header (Index 9).
        let axis_d2_found_in_csv = header_indices[9].is_some();
        if debug_mode {
            println!(
                "  '{}': {} (Optional, defaults to 0.0 if not found)",
                target_headers[9],
                if axis_d2_found_in_csv {
                    "Found"
                } else {
                    "Not Found"
                }
            );
        }

        // Check f_term headers (Indices 10-12).
        for axis in 0..crate::axis_names::AXIS_NAMES.len() {
            f_term_header_found[axis] = header_indices[10 + axis].is_some();
            if debug_mode {
                println!(
                    "  '{}': {} (Optional, defaults to 0.0 if not found)",
                    target_headers[10 + axis],
                    if f_term_header_found[axis] {
                        "Found"
                    } else {
                        "Not Found"
                    }
                );
            }
        }

        // Check setpoint headers (Indices 13-16).
        for axis in 0..4 {
            // Check setpoint[0] to setpoint[3]
            setpoint_header_found[axis] = header_indices[13 + axis].is_some();
            if debug_mode {
                let purpose = if axis < 3 {
                    format!("Essential for Setpoint plots and Step Response Axis {axis}")
                } else {
                    "Throttle (setpoint[3])".to_string()
                };
                println!(
                    "  '{}': {} ({})",
                    target_headers[13 + axis],
                    if setpoint_header_found[axis] {
                        "Found"
                    } else {
                        "Not Found"
                    },
                    purpose
                );
            }
        }

        // Check gyro (filtered) headers (Indices 17-19).
        for axis in 0..crate::axis_names::AXIS_NAMES.len() {
            gyro_header_found[axis] = header_indices[17 + axis].is_some();
            if debug_mode {
                println!(
                    "  '{}': {} (Essential for Step Response, Gyro plots, and PID Error Axis {})",
                    target_headers[17 + axis],
                    if gyro_header_found[axis] {
                        "Found"
                    } else {
                        "Not Found"
                    },
                    axis
                );
            }
        }

        // Check gyroUnfilt headers (Indices 20-22).
        for axis in 0..crate::axis_names::AXIS_NAMES.len() {
            gyro_unfilt_header_found[axis] = header_indices[20 + axis].is_some();
            if debug_mode {
                println!(
                    "  '{}': {} (Fallback for Gyro vs Unfilt Axis {})",
                    target_headers[20 + axis],
                    if gyro_unfilt_header_found[axis] {
                        "Found"
                    } else {
                        "Not Found"
                    },
                    axis
                );
            }
        }

        // Check debug headers (Indices 23-26).
        for idx_offset in 0..4 {
            debug_header_found[idx_offset] = header_indices[23 + idx_offset].is_some();
            if debug_mode {
                let purpose = if idx_offset < 3 {
                    "Fallback for gyroUnfilt[0-2]"
                } else {
                    "Optional debug channel"
                };
                println!(
                    "  '{}': {} ({})",
                    target_headers[23 + idx_offset],
                    if debug_header_found[idx_offset] {
                        "Found"
                    } else {
                        "Not Found"
                    },
                    purpose
                );
            }
        }

        // Check rcCommand headers (Indices 27-30).
        for axis in 0..4 {
            // Check rcCommand[0] to rcCommand[3]
            rc_command_header_found[axis] = header_indices[27 + axis].is_some();
            if debug_mode {
                let purpose = if axis < 3 {
                    format!("Optional for RC Command Activity plot Axis {axis}")
                } else {
                    "Throttle (rcCommand[3])".to_string()
                };
                println!(
                    "  '{}': {} ({})",
                    target_headers[27 + axis],
                    if rc_command_header_found[axis] {
                        "Found"
                    } else {
                        "Not Found"
                    },
                    purpose
                );
            }
        }

        if !essential_pid_headers_found {
            let missing_essentials: Vec<String> = (0..=8)
                .filter(|&i| header_indices[i].is_none() && !(i >= 7 && d_term_omitted[i - 7]))
                .map(|i| format!("'{}'", target_headers[i]))
                .collect();
            return Err(format!(
                "Error: Missing essential headers for PIDsum calculation: {}. Aborting.",
                missing_essentials.join(", ")
            )
            .into());
        }

        let debug_mode_val = header_metadata
            .iter()
            .find(|(k, _)| k == "debug_mode")
            .and_then(|(_, v)| v.parse::<u32>().ok());
        let (fallback, warning) = resolve_gyro_unfilt_fallback(
            &gyro_unfilt_header_found,
            &debug_header_found,
            debug_mode_val,
        );
        using_debug_fallback = fallback;
        if let Some(msg) = warning {
            println!("{msg}");
        }
    }

    // --- Data Reading and Storage ---
    let mut all_log_data: Vec<LogRowData> = Vec::new();
    println!("\nReading data rows...");
    {
        let mut file = File::open(input_file_path)?;
        file.seek(SeekFrom::Start(csv_start_position))?;
        let mut reader = ReaderBuilder::new()
            .has_headers(true)
            .trim(csv::Trim::All)
            .from_reader(BufReader::new(file));

        for (row_index, result) in reader.records().enumerate() {
            match result {
                Ok(record) => {
                    let mut current_row_data = LogRowData::default();

                    let parse_f64_by_target_idx = |target_idx: usize| -> Option<f64> {
                        header_indices
                            .get(target_idx)
                            .and_then(|opt_csv_idx| opt_csv_idx.as_ref())
                            .and_then(|&csv_idx| record.get(csv_idx))
                            .and_then(|val_str| val_str.parse::<f64>().ok())
                    };

                    // Parse Time (us)
                    let time_us = parse_f64_by_target_idx(0); // Index 0
                    if let Some(t_us) = time_us {
                        current_row_data.time_sec = Some(t_us / 1_000_000.0);
                    } else {
                        eprintln!(
                            "⚠️  Skipping row {} due to missing or invalid 'time (us)'",
                            row_index + 1
                        );
                        continue;
                    }

                    // Parse P, I, D, F, Gyro (for axes 0-2)
                    #[allow(clippy::needless_range_loop)]
                    for axis in 0..crate::axis_names::AXIS_NAMES.len() {
                        current_row_data.p_term[axis] = parse_f64_by_target_idx(1 + axis); // Indices 1,2,3
                        current_row_data.i_term[axis] = parse_f64_by_target_idx(4 + axis); // Indices 4,5,6

                        // D term: an omitted column (zero D gain) is 0.0; a present but
                        // malformed value stays None.
                        current_row_data.d_term[axis] = if d_term_omitted[axis] {
                            Some(0.0)
                        } else {
                            parse_f64_by_target_idx(7 + axis) // Indices 7,8,9
                        };

                        // F term with optional axisF[0-2] fallback
                        let f_target_idx = 10 + axis; // Indices 10,11,12
                        if f_term_header_found[axis] {
                            current_row_data.f_term[axis] = parse_f64_by_target_idx(f_target_idx);
                        } else {
                            current_row_data.f_term[axis] = Some(0.0);
                        }
                        current_row_data.gyro[axis] = parse_f64_by_target_idx(17 + axis);
                        // Indices 17,18,19
                    }

                    // Parse Setpoint (for axes 0-3)
                    for (axis, setpoint) in current_row_data.setpoint.iter_mut().enumerate() {
                        *setpoint = parse_f64_by_target_idx(13 + axis);
                        // Indices 13,14,15,16
                    }

                    // Parse rcCommand (for axes 0-3)
                    #[allow(clippy::needless_range_loop)]
                    for axis in 0..4 {
                        if rc_command_header_found[axis] {
                            current_row_data.rc_command[axis] = parse_f64_by_target_idx(27 + axis);
                            // Indices 27,28,29,30
                        }
                    }

                    // Parse gyroUnfilt and debug
                    let mut parsed_gyro_unfilt = [None; 3];
                    let mut parsed_debug = [None; 4];
                    for axis in 0..crate::axis_names::AXIS_NAMES.len() {
                        if gyro_unfilt_header_found[axis] {
                            parsed_gyro_unfilt[axis] = parse_f64_by_target_idx(20 + axis);
                            // Indices 20,21,22
                        }
                    }

                    for idx_offset in 0..4 {
                        if debug_header_found[idx_offset] {
                            parsed_debug[idx_offset] = parse_f64_by_target_idx(23 + idx_offset);
                            // Indices 23,24,25,26
                        }
                        current_row_data.debug[idx_offset] = parsed_debug[idx_offset];
                    }

                    // Apply Fallback Logic for gyro_unfilt (debug[0-2] --> gyroUnfilt[0-2])
                    // Fallback is only valid when debug_mode=GYRO_SCALED (6); see using_debug_fallback.
                    for axis in 0..crate::axis_names::AXIS_NAMES.len() {
                        current_row_data.gyro_unfilt[axis] = match parsed_gyro_unfilt[axis] {
                            Some(val) => Some(val),
                            None if using_debug_fallback => parsed_debug[axis],
                            None => None,
                        };
                    }

                    // Parse motor outputs
                    current_row_data.motors = Vec::with_capacity(motor_indices.len());
                    for &motor_csv_idx in &motor_indices {
                        let motor_val = record
                            .get(motor_csv_idx)
                            .and_then(|val_str| val_str.parse::<f64>().ok());
                        current_row_data.motors.push(motor_val);
                    }

                    // Parse eRPM telemetry (channel-aligned to motors; see erpm_indices doc comment)
                    current_row_data.erpms = Vec::with_capacity(erpm_indices.len());
                    for erpm_csv_idx in &erpm_indices {
                        let erpm_val = erpm_csv_idx
                            .and_then(|idx| record.get(idx))
                            .and_then(|val_str| val_str.parse::<f64>().ok());
                        current_row_data.erpms.push(erpm_val);
                    }

                    all_log_data.push(current_row_data);
                }
                Err(e) => {
                    eprintln!(
                        "⚠️  Skipping row {} due to CSV read error: {}",
                        row_index + 1,
                        e
                    );
                }
            }
        }
    }

    println!("Finished reading {} data rows.", all_log_data.len());

    // --- Calculate Average Sample Rate ---
    let mut sample_rate: Option<f64> = None;
    if all_log_data.len() > 1 {
        let mut total_delta = 0.0;
        let mut count = 0;
        let mut prev_time: Option<f64> = None;
        for row in &all_log_data {
            if let Some(current_time) = row.time_sec {
                if let Some(pt) = prev_time {
                    let delta = current_time - pt;
                    if delta > 1e-9 {
                        total_delta += delta;
                        count += 1;
                    }
                }
                prev_time = Some(current_time);
            }
        }
        if count > 0 {
            let avg_delta = total_delta / count as f64;
            sample_rate = Some(1.0 / avg_delta);
            if let Some(sr) = sample_rate {
                println!("Estimated Sample Rate: {:.2} Hz", sr);
            }
        }
    }
    if sample_rate.is_none() {
        println!("⚠️  Could not determine sample rate (need >= 2 data points with distinct timestamps). Step response calculation might be affected.");
    }

    Ok((
        all_log_data,
        sample_rate,
        f_term_header_found,
        setpoint_header_found,
        gyro_header_found,
        gyro_unfilt_header_found,
        debug_header_found,
        using_debug_fallback,
        header_metadata,
        motor_channel_numbers,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_gyro_unfilt_disables_fallback_no_warning() {
        let (fallback, msg) = resolve_gyro_unfilt_fallback(&[true, true, true], &[false; 4], None);
        assert!(!fallback);
        assert!(msg.is_none());
    }

    #[test]
    fn roll_pitch_only_gyro_unfilt_disables_fallback_no_warning() {
        // Yaw missing gyroUnfilt is acceptable (some firmware omits it) — must not warn.
        let (fallback, msg) = resolve_gyro_unfilt_fallback(&[true, true, false], &[false; 4], None);
        assert!(!fallback);
        assert!(msg.is_none());
    }

    #[test]
    fn debug_mode_gyro_scaled_enables_fallback() {
        let (fallback, msg) = resolve_gyro_unfilt_fallback(
            &[false, false, false],
            &[true, true, true, false],
            Some(DEBUG_MODE_GYRO_SCALED),
        );
        assert!(fallback);
        assert!(msg.unwrap().contains("GYRO_SCALED"));
    }

    #[test]
    fn debug_mode_unknown_assumes_gyro_scaled_enables_fallback() {
        let (fallback, msg) =
            resolve_gyro_unfilt_fallback(&[false, false, false], &[true, true, true, false], None);
        assert!(fallback);
        assert!(msg.unwrap().contains("debug_mode unknown"));
    }

    #[test]
    fn debug_mode_not_gyro_scaled_disables_fallback_with_warning() {
        let (fallback, msg) = resolve_gyro_unfilt_fallback(
            &[false, false, false],
            &[true, true, true, false],
            Some(3),
        );
        assert!(!fallback);
        assert!(msg.unwrap().contains("debug_mode=3"));
    }

    #[test]
    fn neither_source_disables_fallback_with_warning() {
        let (fallback, msg) =
            resolve_gyro_unfilt_fallback(&[false, false, false], &[false; 4], None);
        assert!(!fallback);
        assert!(msg.unwrap().contains("No gyroUnfilt"));
    }

    #[test]
    fn partial_roll_only_treated_as_neither_when_no_debug() {
        // Roll present but Pitch missing still requires the fallback path (ROLL_PITCH_AXIS_COUNT).
        let (fallback, msg) =
            resolve_gyro_unfilt_fallback(&[true, false, false], &[false; 4], None);
        assert!(!fallback);
        assert!(msg.is_some());
    }

    #[test]
    fn find_indexed_channel_pairs_sorts_and_ignores_unrelated_columns() {
        let header =
            csv::StringRecord::from(vec!["time", "eRPM[2]", "junk", "eRPM[0]", "motor[0]"]);
        let pairs = find_indexed_channel_pairs(&header, "eRPM[", false, "eRPM");
        assert_eq!(pairs, vec![(0, 3), (2, 1)]);
    }

    #[test]
    fn align_channel_indices_preserves_gaps_instead_of_compacting() {
        // Regression test: motor[] has channels 0-3 with no gap, but eRPM[] is missing
        // channel 1 (e.g. that ESC has no bidirectional-DShot telemetry wired). Compacting
        // eRPM by discovery order would put channel 2's csv_idx in slot 1, silently pairing
        // motor 1's command with motor 2's eRPM. The aligned result must instead carry None
        // for the missing channel, leaving every other slot correctly matched.
        let motor_channel_numbers = vec![0, 1, 2, 3];
        let erpm_pairs = vec![(0, 10), (2, 12), (3, 13)]; // channel 1 absent
        let aligned = align_channel_indices(&motor_channel_numbers, erpm_pairs);
        assert_eq!(aligned, vec![Some(10), None, Some(12), Some(13)]);
    }

    #[test]
    fn align_channel_indices_handles_reference_gaps_too() {
        // motor[] itself skips channel 1; alignment must still match by channel number.
        let motor_channel_numbers = vec![0, 2, 3];
        let erpm_pairs = vec![(0, 10), (1, 11), (2, 12), (3, 13)];
        let aligned = align_channel_indices(&motor_channel_numbers, erpm_pairs);
        assert_eq!(aligned, vec![Some(10), Some(12), Some(13)]);
    }
    /// Writes a synthetic log into a unique temp dir and parses it. `pid_lines` are the
    /// `key,value` header lines before the CSV, `columns` is the CSV header row, and each
    /// entry of `rows` must have as many fields as `columns`. The returned `TempDir` must stay
    /// alive until the caller is done with the result.
    fn parse_synthetic(
        pid_lines: &[&str],
        columns: &[&str],
        rows: &[&str],
    ) -> (tempfile::TempDir, LogParseResult) {
        let dir = tempfile::tempdir().expect("temp dir");
        let path = dir.path().join("synthetic.csv");
        let mut contents = String::new();
        for line in pid_lines {
            contents.push_str(line);
            contents.push('\n');
        }
        contents.push_str(&columns.join(","));
        contents.push('\n');
        for row in rows {
            contents.push_str(row);
            contents.push('\n');
        }
        std::fs::write(&path, contents).expect("write synthetic log");
        let result = parse_log_file(&path, false);
        (dir, result)
    }

    const PID_COLS_NO_D: [&str; 7] = [
        "time (us)",
        "axisP[0]",
        "axisP[1]",
        "axisP[2]",
        "axisI[0]",
        "axisI[1]",
        "axisI[2]",
    ];

    fn columns_with<'a>(d_cols: &[&'a str]) -> Vec<&'a str> {
        let mut cols: Vec<&str> = PID_COLS_NO_D.to_vec();
        cols.extend_from_slice(d_cols);
        cols.push("gyroADC[0]");
        cols
    }

    const ROWS_1_D: [&str; 2] = ["0,1,2,3,4,5,6,7,0", "1000,1,2,3,4,5,6,7,0"];

    #[test]
    fn omitted_pitch_d_with_zero_gain_parses_as_zero() {
        // Reproduces the PR #216 report: pitchPID D = 0, axisD[1] and axisD[2] absent.
        let cols = columns_with(&["axisD[0]"]);
        let rows = ["0,1,2,3,4,5,6,7,0", "1000,1,2,3,4,5,6,7,0"];
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,0,0,0", "yawPID,26,35,0"],
            &cols,
            &rows,
        );
        let data = result.expect("zero-gain pitch D must parse").0;
        assert_eq!(data[0].d_term, [Some(7.0), Some(0.0), Some(0.0)]);
    }

    #[test]
    fn omitted_roll_d_with_zero_gain_parses_as_zero() {
        let cols = columns_with(&["axisD[1]"]);
        let (_dir, result) = parse_synthetic(
            &["rollPID,0,0,0", "pitchPID,26,35,13", "yawPID,26,35,0"],
            &cols,
            &ROWS_1_D,
        );
        let data = result.expect("zero-gain roll D must parse").0;
        assert_eq!(data[0].d_term, [Some(0.0), Some(7.0), Some(0.0)]);
    }

    #[test]
    fn omitted_d_without_zero_gain_evidence_is_rejected() {
        // Nonzero D gain but the column is missing: unexplained, must not become zero.
        let cols = columns_with(&["axisD[0]"]);
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,13", "yawPID,26,35,0"],
            &cols,
            &ROWS_1_D,
        );
        let err = result.expect_err("must reject").to_string();
        assert!(err.contains("axisD[1]"), "{err}");
    }

    #[test]
    fn omitted_d_without_pid_metadata_is_rejected() {
        let cols = columns_with(&["axisD[0]"]);
        let (_dir, result) = parse_synthetic(&[], &cols, &ROWS_1_D);
        assert!(result.is_err());
    }

    #[test]
    fn omitted_d_with_zero_d_and_nonzero_d_max_parses_as_zero() {
        // Firmware gates axisD on the PID-string D field alone; D-Max does not log the column.
        let cols = columns_with(&["axisD[0]"]);
        let (_dir, result) = parse_synthetic(
            &[
                "rollPID,26,35,13",
                "pitchPID,26,35,0,40,0",
                "yawPID,26,35,0",
                "d_max,13,40,0",
                "d_min,13,0,0",
            ],
            &cols,
            &ROWS_1_D,
        );
        let data = result.expect("D=0 must parse regardless of D-Max").0;
        assert_eq!(data[0].d_term, [Some(7.0), Some(0.0), Some(0.0)]);
    }

    #[test]
    fn omitted_d_with_unparseable_d_field_is_rejected() {
        let cols = columns_with(&["axisD[0]"]);
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,x", "yawPID,26,35,0"],
            &cols,
            &ROWS_1_D,
        );
        assert!(result.is_err());
    }

    #[test]
    fn omitted_d_with_truncated_pid_string_is_rejected() {
        let cols = columns_with(&["axisD[0]"]);
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35", "yawPID,26,35,0"],
            &cols,
            &ROWS_1_D,
        );
        assert!(result.is_err());
    }

    #[test]
    fn malformed_present_d_value_is_not_zeroed() {
        let cols = columns_with(&["axisD[0]", "axisD[1]", "axisD[2]"]);
        let rows = ["0,1,2,3,4,5,6,7,8,abc,0", "1000,1,2,3,4,5,6,7,8,9,0"];
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,0,0,0", "yawPID,26,35,0"],
            &cols,
            &rows,
        );
        let data = result.expect("parse").0;
        assert_eq!(data[0].d_term[2], None);
        assert_eq!(data[1].d_term[2], Some(9.0));
    }

    #[test]
    fn missing_required_p_column_still_rejected_with_zero_d_gain() {
        let cols = [
            "time (us)",
            "axisP[0]",
            "axisI[0]",
            "axisD[0]",
            "gyroADC[0]",
        ];
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,0,0,0", "yawPID,0,0,0"],
            &cols,
            &["0,1,2,3,0", "1000,1,2,3,0"],
        );
        let err = result.expect_err("must reject").to_string();
        assert!(err.contains("axisP[1]"), "{err}");
    }

    #[test]
    fn present_nonzero_yaw_d_column_is_read_as_data() {
        // EmuFlight-style log with a nonzero yaw D gain: axisD[2] is logged and must be read.
        let cols = columns_with(&["axisD[0]", "axisD[1]", "axisD[2]"]);
        let rows = ["0,1,2,3,4,5,6,7,8,9,0", "1000,1,2,3,4,5,6,7,8,11,0"];
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,13", "yawPID,26,35,9"],
            &cols,
            &rows,
        );
        let data = result.expect("parse").0;
        assert_eq!(data[0].d_term, [Some(7.0), Some(8.0), Some(9.0)]);
        assert_eq!(data[1].d_term[2], Some(11.0));
    }

    #[test]
    fn full_d_columns_and_yaw_fallback_unchanged() {
        let cols = columns_with(&["axisD[0]", "axisD[1]"]);
        let rows = ["0,1,2,3,4,5,6,7,8,0", "1000,1,2,3,4,5,6,7,8,0"];
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,13", "yawPID,26,35,0"],
            &cols,
            &rows,
        );
        let data = result.expect("parse").0;
        assert_eq!(data[0].d_term, [Some(7.0), Some(8.0), Some(0.0)]);
    }

    fn motor_channels_of(motor_cols: &[&str]) -> Vec<usize> {
        let mut cols = columns_with(&["axisD[0]", "axisD[1]", "axisD[2]"]);
        cols.extend_from_slice(motor_cols);
        let n = cols.len();
        let row: Vec<String> = (0..n).map(|i| i.to_string()).collect();
        let row = row.join(",");
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,13", "yawPID,26,35,9"],
            &cols,
            &[row.as_str(), row.as_str()],
        );
        let parsed = result.expect("parse");
        assert_eq!(parsed.0[0].motors.len(), motor_cols.len());
        parsed.9
    }

    #[test]
    fn motor_channels_contiguous_from_zero() {
        let ch = motor_channels_of(&["motor[0]", "motor[1]", "motor[2]", "motor[3]"]);
        assert_eq!(ch, vec![0, 1, 2, 3]);
    }

    #[test]
    fn motor_channels_with_gap_keep_header_numbers() {
        assert_eq!(motor_channels_of(&["motor[0]", "motor[2]"]), vec![0, 2]);
    }

    #[test]
    fn motor_channels_not_starting_at_zero() {
        assert_eq!(
            motor_channels_of(&["motor[1]", "motor[2]", "motor[3]"]),
            vec![1, 2, 3]
        );
    }

    #[test]
    fn motor_channels_single_motor() {
        assert_eq!(motor_channels_of(&["motor[3]"]), vec![3]);
    }

    #[test]
    fn motor_channels_out_of_order_columns_sorted_and_values_follow_channel() {
        // Columns motor[2], motor[0]: values come from the matching column, channel list ascending.
        let mut cols = columns_with(&["axisD[0]", "axisD[1]", "axisD[2]"]);
        cols.extend_from_slice(&["motor[2]", "motor[0]"]);
        let base = "0,1,2,3,4,5,6,7,8,9,0";
        let row = format!("{base},222,100");
        let (_dir, result) = parse_synthetic(
            &["rollPID,26,35,13", "pitchPID,26,35,13", "yawPID,26,35,9"],
            &cols,
            &[row.as_str(), row.as_str()],
        );
        let parsed = result.expect("parse");
        assert_eq!(parsed.9, vec![0, 2]);
        assert_eq!(parsed.0[0].motors, vec![Some(100.0), Some(222.0)]);
    }

    #[test]
    fn motor_channels_empty_without_motor_columns() {
        assert!(motor_channels_of(&[]).is_empty());
    }
}
