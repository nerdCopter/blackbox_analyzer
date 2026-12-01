// src/main.rs

mod axis_names;
mod constants;
mod data_analysis;
mod data_input;
mod debug_mode_lookup;
mod font_config;
mod motor_names;
mod pid_context;
mod plot_framework;
mod plot_functions;
mod report;
mod types;

use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::env;
use std::error::Error;
use std::ffi::OsString;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};

use tempfile::TempDir;

use ndarray::Array1;

use crate::axis_names::AXIS_COUNT;
use crate::data_analysis::torque_inertia_profiler::{
    add_axis_file_counts, extract_punch_ratios, AircraftProfile,
};
use crate::data_input::bbl_reader::print_block_separator;
use crate::types::{InputExpansionResult, LogParseResult, StepResponseResults};

/// Whether a discovery-time "Skipping ..." warning has printed since the last reset. Gates
/// `print_discovery_skip_warning` so a whole contiguous group of such warnings (which can come
/// from either `expand_input_paths`'s direct-file-argument branch or a recursive
/// `find_csv_files_in_dir_impl` directory walk) shares exactly one leading blank line, rather
/// than each warning line getting its own. `expand_one_bbl_file` resets this back to `false`
/// after every eager `.bbl`/`.bfl` export attempt (e.g. under `--estimate-optimal-p`), whether it
/// succeeds or fails, so a warning group interrupted by that attempt still gets its own leading
/// blank line instead of silently attaching to whatever the export attempt printed.
static PRINTED_DISCOVERY_WARNING: AtomicBool = AtomicBool::new(false);

/// Set when an input the user named cannot be read (nonexistent path, directory that cannot be
/// processed, failed eager `.bbl` export). `main` folds it into the final success status and exit
/// code. Entries found while scanning a directory only produce warnings.
static INPUT_DISCOVERY_FAILED: AtomicBool = AtomicBool::new(false);

/// Prints a discovery-time "Skipping ..." warning, inserting one blank line via
/// `print_block_separator()` before the very first such warning of the run and none before any
/// warning after that — keeping a contiguous group of warnings visually tight while still
/// separating the group as a whole from whatever printed before it (the startup banner, or
/// nothing).
fn print_discovery_skip_warning(message: &str) {
    if !PRINTED_DISCOVERY_WARNING.swap(true, Ordering::Relaxed) {
        print_block_separator();
    }
    eprintln!("{message}");
}

// Build version string from git info with fallbacks for builds without vergen metadata
fn get_version_string() -> String {
    let sha = option_env!("VERGEN_GIT_SHA").unwrap_or("unknown");
    let date = option_env!("VERGEN_GIT_COMMIT_DATE").unwrap_or("unknown");
    format!("{sha} ({date})")
}

// Plot configuration struct
// NOTE: When adding a field here, update none(), Default::default(), and all() accordingly.
#[derive(Debug, Clone, Copy)]
struct PlotConfig {
    pub step_response: bool,
    pub pidsum_error_setpoint: bool,
    pub setpoint_vs_gyro: bool,
    pub setpoint_derivative: bool,
    pub gyro_vs_unfilt: bool,
    pub gyro_spectrums: bool,
    pub d_term_psd: bool,
    pub d_term_spectrums: bool,
    pub psd: bool,
    pub psd_db_heatmap: bool,
    pub throttle_freq_heatmap: bool,
    pub d_term_heatmap: bool,
    pub motor_spectrums: bool,
    pub bode: bool,
    pub pid_activity: bool,
    pub rc_command_activity: bool,
    pub motor_erpm: bool,
    pub dynamic_notch_activity: bool,
}

impl Default for PlotConfig {
    /// Core plots only (enabled by default)
    fn default() -> Self {
        Self {
            step_response: true,
            pidsum_error_setpoint: false,
            setpoint_vs_gyro: true,
            setpoint_derivative: false,
            gyro_vs_unfilt: true,
            gyro_spectrums: true,
            d_term_psd: false,
            d_term_spectrums: true,
            psd: false,
            psd_db_heatmap: false,
            throttle_freq_heatmap: false,
            d_term_heatmap: false,
            motor_spectrums: true,
            bode: false,
            pid_activity: false,
            rc_command_activity: true,
            motor_erpm: false,
            dynamic_notch_activity: false,
        }
    }
}

impl PlotConfig {
    fn none() -> Self {
        Self {
            step_response: false,
            pidsum_error_setpoint: false,
            setpoint_vs_gyro: false,
            setpoint_derivative: false,
            gyro_vs_unfilt: false,
            gyro_spectrums: false,
            d_term_psd: false,
            d_term_spectrums: false,
            psd: false,
            psd_db_heatmap: false,
            throttle_freq_heatmap: false,
            d_term_heatmap: false,
            motor_spectrums: false,
            bode: false,
            pid_activity: false,
            rc_command_activity: false,
            motor_erpm: false,
            dynamic_notch_activity: false,
        }
    }

    fn all() -> Self {
        Self {
            step_response: true,
            pidsum_error_setpoint: true,
            setpoint_vs_gyro: true,
            setpoint_derivative: true,
            gyro_vs_unfilt: true,
            gyro_spectrums: true,
            d_term_psd: true,
            d_term_spectrums: true,
            psd: true,
            psd_db_heatmap: true,
            throttle_freq_heatmap: true,
            d_term_heatmap: true,
            motor_spectrums: true,
            bode: false, // Bode requires specialized logs
            pid_activity: true,
            rc_command_activity: true,
            motor_erpm: true,
            dynamic_notch_activity: true,
        }
    }
}

// Analysis options struct to group related analysis parameters
#[derive(Debug, Clone)]
struct AnalysisOptions {
    pub setpoint_threshold: f64,
    pub show_legend: bool,
    pub debug_mode: bool,
    pub show_butterworth: bool,
    pub estimate_optimal_p: bool,
    /// Trim start, in seconds relative to the start of the log. `None` = log start.
    pub trim_start: Option<f64>,
    /// Trim end, in seconds relative to the start of the log. `None` = log end.
    pub trim_end: Option<f64>,
    /// Raw `--start` argument text, as typed. Used verbatim in the output filename suffix so
    /// two distinct user-supplied values can never collide there, unlike a rounded re-format
    /// of the parsed f64 (`None` when `--start` was omitted; the filename then uses a fixed
    /// formatted default, which is deterministic and so can't collide with itself either).
    pub trim_start_str: Option<String>,
    /// Raw `--end` argument text, as typed. Same rationale as `trim_start_str`.
    pub trim_end_str: Option<String>,
}

use crate::constants::{
    BBL_EXTENSION, BFL_EXTENSION, CSV_EXTENSION, DEFAULT_SETPOINT_THRESHOLD, EXCLUDE_END_S,
    EXCLUDE_START_S, FILE_COMPARE_CHUNK_BYTES, FIRST_OUTPUT_NAME_SUFFIX, FRAME_LENGTH_S,
    HEADERS_CSV_SUFFIX, HEADER_CSV_SUFFIX, TRIM_START_DEFAULT_S,
};

// Specific plot function imports
use crate::data_analysis::dynamic_notch_activity::{
    analyze_dynamic_notch_activity, console_lines as dynamic_notch_console_lines,
    SKIP_NOTE_NOT_FFT_FREQ, SKIP_NOTE_NO_CENTRES,
};
use crate::data_analysis::stick_distribution::analyze_stick_distribution;
use crate::motor_names::motor_label;
use crate::plot_functions::motor_desync::{detect_motor_desync, fallback_oscillation_overlaps};
use crate::plot_functions::plot_bode::plot_bode_analysis;
use crate::plot_functions::plot_d_term_heatmap::plot_d_term_heatmap;
use crate::plot_functions::plot_d_term_psd::plot_d_term_psd;
use crate::plot_functions::plot_d_term_spectrums::plot_d_term_spectrums;
use crate::plot_functions::plot_dynamic_notch_activity::plot_dynamic_notch_activity;
use crate::plot_functions::plot_gyro_spectrums::plot_gyro_spectrums;
use crate::plot_functions::plot_gyro_vs_unfilt::plot_gyro_vs_unfilt;
use crate::plot_functions::plot_motor_erpm::plot_motor_erpm;
use crate::plot_functions::plot_motor_spectrums::{
    detect_motor_oscillations, plot_motor_spectrums,
};
use crate::plot_functions::plot_pid_activity::plot_pid_activity;
use crate::plot_functions::plot_pidsum_error_setpoint::plot_pidsum_error_setpoint;
use crate::plot_functions::plot_psd::plot_psd;
use crate::plot_functions::plot_psd_db_heatmap::plot_psd_db_heatmap;
use crate::plot_functions::plot_rc_command_activity::plot_rc_command_activity;
use crate::plot_functions::plot_setpoint_derivative::plot_setpoint_derivative;
use crate::plot_functions::plot_setpoint_vs_gyro::plot_setpoint_vs_gyro;
use crate::plot_functions::plot_step_response::plot_step_response;
use crate::plot_functions::plot_throttle_freq_heatmap::plot_throttle_freq_heatmap;

/// RAII guard to ensure current working directory is restored
struct CwdGuard {
    original_dir: PathBuf,
}

impl CwdGuard {
    /// Create a new CWD guard, saving the current directory
    fn new() -> Result<Self, std::io::Error> {
        let original_dir = env::current_dir()?;
        Ok(CwdGuard { original_dir })
    }
}

impl Drop for CwdGuard {
    /// Automatically restore the original directory when the guard goes out of scope
    fn drop(&mut self) {
        if let Err(e) = env::set_current_dir(&self.original_dir) {
            eprintln!(
                "⚠️  Failed to restore original directory to {}: {}",
                self.original_dir.display(),
                e
            );
        }
    }
}

// Data input import
use crate::data_input::bbl_reader::{
    expand_bbl_to_scratch_csvs, FLIGHT_EXPORT_FAILED, FLIGHT_FILTERED,
};
use crate::data_input::log_data::LogRowData;
use crate::data_input::log_parser::{self, parse_log_file};
use crate::data_input::pid_metadata::{format_d_target, parse_pid_metadata};

// PID context import
use crate::pid_context::PidContext;

// Data analysis imports
use crate::data_analysis::calc_step_response;
use crate::data_analysis::calc_step_response::{compute_setpoint_authority, SetpointAuthority};
use crate::data_analysis::filter_response;

/// Options controlling how a `.bbl` input is expanded into per-flight CSVs. Bundled into one
/// struct (rather than threaded as separate bools/paths) to keep `expand_input_paths` and its
/// directory-scanning/single-file helpers under clippy's argument-count limit.
#[derive(Clone, Copy)]
struct BblExpansionOptions<'a> {
    /// `-F`/`--force-export`: bypass bbl_parser's own low-value-flight skip heuristic.
    force_export: bool,
    /// `--keep`: write flight CSVs to `keep_base_dir` (or the source `.bbl`'s own folder) and
    /// leave them there, instead of a temp-directory scratch copy removed after processing.
    keep: bool,
    keep_base_dir: Option<&'a Path>,
    /// When true, decode+export a `.bbl` immediately during input discovery (required by
    /// `--estimate-optimal-p`'s aircraft-grouping/profiling phase, which needs every flight's
    /// real file materialized before any of them can be processed). When false, discovery only
    /// records the raw `.bbl` path — decode+export is deferred to immediately before that file's
    /// own processing, so a multi-file run reads-and-processes one file at a time instead of
    /// exporting every `.bbl` up front. See the main per-file loop's placeholder-detection branch.
    eager: bool,
    /// Case-insensitive `.bbl` basenames (file stems) that appear more than once across this
    /// run's full input set. Only populated when `keep` is true (collision is only possible when
    /// writing to a shared permanent directory — scratch/tempdir mode is always exclusive per
    /// file). Consulted by `expand_bbl_to_scratch_csvs` to decide whether a retained export needs
    /// a disambiguating suffix; see `find_colliding_bbl_stems`.
    colliding_stems: &'a HashSet<String>,
    /// Canonical paths of the `.bbl` files already expanded this run. A BBL named twice (for
    /// example the file and its folder) would otherwise export into two scratch directories and
    /// count as two flights. Only consulted when `eager` is true.
    expanded_bbls: &'a RefCell<HashSet<PathBuf>>,
}

/// True the first time `bbl_path` (canonicalized) is claimed in `seen`, false for a repeat.
fn claim_bbl_expansion(seen: &RefCell<HashSet<PathBuf>>, bbl_path: &Path) -> bool {
    let canonical = bbl_path
        .canonicalize()
        .unwrap_or_else(|_| bbl_path.to_path_buf());
    seen.borrow_mut().insert(canonical)
}

/// True for a `.bbl`/`.BBL` or `.bfl`/`.BFL` extension (case-insensitive). Both extensions name
/// the same binary blackbox log container — `.bfl` is the raw filename some flight controllers
/// (e.g. BrainFPV) write to the SD card, while `.bbl` is the name Betaflight Configurator and
/// `blackbox_decode` conventionally use — so both are routed through the same BBL expansion path.
fn is_bbl_extension(extension: &str) -> bool {
    extension.eq_ignore_ascii_case(BBL_EXTENSION) || extension.eq_ignore_ascii_case(BFL_EXTENSION)
}

/// True for a lowercased path ending in `.header.csv` or `.headers.csv` — a `blackbox_decode`-style
/// metadata sidecar, not a flight-log CSV. Caller must lowercase `lowercase_path` first (both
/// callers already do, for their own case-insensitive matching needs).
fn is_header_csv_path(lowercase_path: &str) -> bool {
    lowercase_path.ends_with(HEADER_CSV_SUFFIX) || lowercase_path.ends_with(HEADERS_CSV_SUFFIX)
}

/// Pre-scans every `.bbl`/`.BBL` file reachable from `input_paths` (recursing into directories
/// when `recursive`, matching `find_csv_files_in_dir`'s own inclusion rules) and returns the
/// case-insensitive basenames that appear more than once. Must run to completion *before* any
/// `.bbl` file is exported: `bbl_parser`'s `export_to_csv` truncates an existing file at its
/// target path, so a collision discovered only after the fact is already unrecoverable — the
/// first file's content is gone by the time a second file's export call returns. This is a
/// separate, simpler walk from `find_csv_files_in_dir_impl` (no CSV handling, no origin-dir
/// bookkeeping, silent on read errors) specifically so it never risks regressing that
/// already-tested walk — only called when `--keep` is set, since scratch/tempdir mode is always
/// collision-free.
fn find_colliding_bbl_stems(input_paths: &[String], recursive: bool) -> HashSet<String> {
    let mut stem_counts: HashMap<String, usize> = HashMap::new();
    let mut visited = HashSet::new();
    for input_path_str in input_paths {
        collect_bbl_stems(
            Path::new(input_path_str),
            recursive,
            &mut visited,
            &mut stem_counts,
        );
    }
    stem_counts
        .into_iter()
        .filter(|&(_, count)| count > 1)
        .map(|(stem, _)| stem)
        .collect()
}

/// Recursive helper for `find_colliding_bbl_stems`. Silent on unreadable paths — any file missed
/// here still gets the real walk's own error reporting during actual expansion, and a file that
/// can't be read can't collide with anything either.
fn collect_bbl_stems(
    path: &Path,
    recursive: bool,
    visited: &mut HashSet<PathBuf>,
    stem_counts: &mut HashMap<String, usize>,
) {
    if path.is_file() {
        if path
            .extension()
            .is_some_and(|ext| is_bbl_extension(&ext.to_string_lossy()))
        {
            // The same file reached twice (named directly and through its folder) is one BBL.
            let canonical = path.canonicalize().unwrap_or_else(|_| path.to_path_buf());
            if let Some(stem) = path.file_stem().filter(|_| visited.insert(canonical)) {
                *stem_counts
                    .entry(stem.to_string_lossy().to_ascii_lowercase())
                    .or_insert(0) += 1;
            }
        }
        return;
    }
    if !path.is_dir() {
        return;
    }
    let Ok(canonical) = path.canonicalize() else {
        return;
    };
    if !visited.insert(canonical) {
        return; // symlink loop
    }
    let Ok(entries) = fs::read_dir(path) else {
        return;
    };
    for entry in entries.flatten() {
        let child = entry.path();
        if child.is_dir() {
            if recursive {
                collect_bbl_stems(&child, recursive, visited, stem_counts);
            }
        } else {
            collect_bbl_stems(&child, recursive, visited, stem_counts);
        }
    }
}

/// Expand input paths to a list of CSV files.
/// If a path is a file, validate CSV/BBL extension before adding. A `.bbl`/`.BBL` file is
/// decoded and expanded into one scratch CSV per embedded flight (see `bbl_origin_dirs` below).
/// If a path is a directory, find CSV/BBL files (optionally recursing into subdirectories).
/// Returns (csv_files, total_skipped_subdirectories, bbl_origin_dirs, scratch_dirs).
/// `bbl_origin_dirs` maps each BBL-derived scratch CSV path to its source `.bbl`'s own parent
/// directory, so the default (no `--output-dir`) output location stays next to the file the
/// user actually gave, not the scratch directory. `scratch_dirs` lists every temp directory that
/// must be removed at end of program (empty when `--keep` is set).
fn expand_input_paths(
    input_paths: &[String],
    recursive: bool,
    bbl_opts: BblExpansionOptions,
    debug_mode: bool,
) -> InputExpansionResult {
    let mut csv_files = Vec::new();
    let mut total_skipped = 0;
    let mut bbl_origin_dirs = HashMap::new();
    let mut scratch_dirs = Vec::new();

    for input_path_str in input_paths {
        let input_path = Path::new(input_path_str);

        if input_path.is_file() {
            // It's a file, validate CSV/BBL extension before adding
            if let Some(extension) = input_path.extension() {
                let extension = extension.to_string_lossy();
                if extension.eq_ignore_ascii_case(CSV_EXTENSION) {
                    // Skip header files (these are metadata files, not flight logs)
                    let lowercase_path = input_path_str.to_ascii_lowercase();
                    if is_header_csv_path(&lowercase_path) {
                        print_discovery_skip_warning(&format!(
                            "⚠️  Skipping header file: {input_path_str}"
                        ));
                    } else {
                        csv_files.push(input_path_str.clone());
                    }
                } else if is_bbl_extension(&extension) {
                    expand_one_bbl_file(
                        input_path,
                        bbl_opts,
                        debug_mode,
                        &mut csv_files,
                        &mut bbl_origin_dirs,
                        &mut scratch_dirs,
                    );
                } else {
                    print_discovery_skip_warning(&format!(
                        "⚠️  Skipping unsupported file: {input_path_str}"
                    ));
                }
            } else {
                print_discovery_skip_warning(&format!(
                    "⚠️  Skipping file without extension: {input_path_str}"
                ));
            }
        } else if input_path.is_dir() {
            // It's a directory, find CSV/BBL files (recursive only if flag is set)
            match find_csv_files_in_dir(input_path, recursive, bbl_opts, debug_mode) {
                Ok((
                    mut dir_csv_files,
                    skipped_count,
                    dir_bbl_origin_dirs,
                    mut dir_scratch_dirs,
                )) => {
                    csv_files.append(&mut dir_csv_files);
                    total_skipped += skipped_count;
                    bbl_origin_dirs.extend(dir_bbl_origin_dirs);
                    scratch_dirs.append(&mut dir_scratch_dirs);
                }
                Err(err) => {
                    eprintln!("⚠️  Error processing directory {}: {}", input_path_str, err);
                    INPUT_DISCOVERY_FAILED.store(true, Ordering::Relaxed);
                }
            }
        } else {
            // Path doesn't exist or isn't accessible
            eprintln!("⚠️  Path not found or not accessible: {}", input_path_str);
            INPUT_DISCOVERY_FAILED.store(true, Ordering::Relaxed);
        }
    }

    (csv_files, total_skipped, bbl_origin_dirs, scratch_dirs)
}

/// File stem of an input path, as used for output root names.
fn input_stem(file: &str) -> String {
    Path::new(file)
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

/// The `.headers.csv` sidecar the parser reads beside a log CSV.
fn headers_sidecar(csv: &Path) -> PathBuf {
    let stem = csv.file_stem().unwrap_or_default().to_string_lossy();
    csv.with_file_name(format!("{stem}{HEADERS_CSV_SUFFIX}"))
}

/// True when both logs are the same: equal CSV bytes and equal sidecars (both missing counts as
/// equal). A copy whose sidecar differs carries different metadata (PIDs, craft) and is kept.
fn files_identical(a: &Path, b: &Path) -> bool {
    same_bytes(a, b) && {
        let (ha, hb) = (headers_sidecar(a), headers_sidecar(b));
        match (ha.is_file(), hb.is_file()) {
            (false, false) => true,
            (true, true) => same_bytes(&ha, &hb),
            _ => false,
        }
    }
}

/// True when both files hold exactly the same bytes (false on any read error).
fn same_bytes(a: &Path, b: &Path) -> bool {
    use std::io::Read;
    let (Ok(mut fa), Ok(mut fb)) = (fs::File::open(a), fs::File::open(b)) else {
        return false;
    };
    let (Ok(ma), Ok(mb)) = (fa.metadata(), fb.metadata()) else {
        return false;
    };
    if ma.len() != mb.len() {
        return false;
    }
    let mut remaining = ma.len();
    let mut buf_a = vec![0u8; FILE_COMPARE_CHUNK_BYTES];
    let mut buf_b = vec![0u8; FILE_COMPARE_CHUNK_BYTES];
    while remaining > 0 {
        let n = remaining.min(FILE_COMPARE_CHUNK_BYTES as u64) as usize;
        if fa.read_exact(&mut buf_a[..n]).is_err()
            || fb.read_exact(&mut buf_b[..n]).is_err()
            || buf_a[..n] != buf_b[..n]
        {
            return false;
        }
        remaining -= n as u64;
    }
    true
}

/// What an input's output name turned out to be.
#[derive(Debug, PartialEq)]
enum NameClaim {
    /// No other input uses this name in this output folder.
    Free,
    /// An earlier input holds the same bytes: the same log, skip it.
    Duplicate(PathBuf),
    /// An earlier input with the same name is a different log: use `{stem}_{n}`.
    Suffixed(u32),
}

/// Output names taken so far, per output folder. A folder prefix is never used. An input holding
/// the same bytes as an earlier one in the same output folder is the same log, whatever its
/// name, and is skipped. Different logs that share a file name get a numeric suffix.
#[derive(Default)]
struct OutputClaims {
    /// Result already given to a claimed file, so claiming the same file again is idempotent.
    by_path: HashMap<PathBuf, Option<u32>>,
    taken: HashMap<(PathBuf, String), PathBuf>,
    /// Claimed inputs by output folder and byte length: only equal-length files are compared.
    by_len: HashMap<(PathBuf, u64), Vec<PathBuf>>,
}

impl OutputClaims {
    fn claim(&mut self, out_dir: &Path, stem: &str, csv: &Path) -> NameClaim {
        let out_dir = &out_dir
            .canonicalize()
            .unwrap_or_else(|_| out_dir.to_path_buf());
        let csv_key = csv.canonicalize().unwrap_or_else(|_| csv.to_path_buf());
        match self.by_path.get(&csv_key) {
            Some(None) => return NameClaim::Free,
            Some(Some(n)) => return NameClaim::Suffixed(*n),
            None => {}
        }
        let claimed = self.claim_new(out_dir, stem, csv);
        match &claimed {
            NameClaim::Free => {
                self.by_path.insert(csv_key, None);
            }
            NameClaim::Suffixed(n) => {
                self.by_path.insert(csv_key, Some(*n));
            }
            NameClaim::Duplicate(_) => {}
        }
        claimed
    }

    fn claim_new(&mut self, out_dir: &Path, stem: &str, csv: &Path) -> NameClaim {
        let len = fs::metadata(csv).map(|m| m.len()).ok();
        if let Some(len) = len {
            let same_log = self
                .by_len
                .get(&(out_dir.to_path_buf(), len))
                .and_then(|earlier| earlier.iter().find(|p| files_identical(p, csv)));
            if let Some(first) = same_log {
                return NameClaim::Duplicate(first.clone());
            }
        }
        let claimed = self.claim_name(out_dir, stem, csv);
        if let (Some(len), true) = (len, !matches!(claimed, NameClaim::Duplicate(_))) {
            self.by_len
                .entry((out_dir.to_path_buf(), len))
                .or_default()
                .push(csv.to_path_buf());
        }
        claimed
    }

    fn claim_name(&mut self, out_dir: &Path, stem: &str, csv: &Path) -> NameClaim {
        let key = |name: &str| (out_dir.to_path_buf(), name.to_ascii_lowercase());
        match self.taken.get(&key(stem)) {
            None => {
                self.taken.insert(key(stem), csv.to_path_buf());
                NameClaim::Free
            }
            Some(first) if files_identical(first, csv) => NameClaim::Duplicate(first.clone()),
            Some(_) => {
                for n in FIRST_OUTPUT_NAME_SUFFIX.. {
                    let name = format!("{stem}_{n}");
                    match self.taken.get(&key(&name)) {
                        None => {
                            self.taken.insert(key(&name), csv.to_path_buf());
                            return NameClaim::Suffixed(n);
                        }
                        Some(prev) if files_identical(prev, csv) => {
                            return NameClaim::Duplicate(prev.clone());
                        }
                        Some(_) => {}
                    }
                }
                unreachable!("the suffix range is unbounded")
            }
        }
    }
}

/// Returns the real source directory to associate with an already-expanded input path, for both
/// `--output-dir` defaulting and output-filename directory-prefix disambiguation: the original
/// `.bbl`'s own parent directory when `input_file_str` is a BBL-derived scratch CSV path, or
/// that path's own parent otherwise. A scratch temp directory must never leak into either —
/// every caller that once used `Path::new(input_file_str).parent()` directly for one of those
/// two purposes must go through this instead.
fn effective_source_dir<'a>(
    input_file_str: &'a str,
    bbl_origin_dirs: &'a HashMap<String, PathBuf>,
) -> Option<&'a Path> {
    let resolved = bbl_origin_dirs
        .get(input_file_str)
        .map(|p| p.as_path())
        .or_else(|| Path::new(input_file_str).parent())?;
    // A bare relative filename with no directory component (e.g. "flight.BBL") yields an empty
    // Path from .parent(), not None — normalize to "." so downstream directory use (creating
    // it, joining a filename onto it) behaves like the current directory, not an invalid path.
    Some(if resolved.as_os_str().is_empty() {
        Path::new(".")
    } else {
        resolved
    })
}

/// Decodes one `.bbl`/`.BBL` file into its per-flight scratch CSVs and appends them to
/// `csv_files`, recording each scratch path's source directory in `bbl_origin_dirs`. Errors
/// (unparseable/corrupt BBL) are reported and the file is skipped, matching the CSV path's
/// per-file error handling — one bad input must not abort the whole batch.
///
/// When `bbl_opts.eager` is false, decode+export is skipped entirely here: `bbl_path` is pushed
/// into `csv_files` unchanged, as a placeholder for the main per-file loop to lazily expand
/// immediately before processing it (see that loop's placeholder-detection branch). This is what
/// makes a multi-file `.bbl` run read-and-process one file at a time instead of exporting every
/// file up front — `--estimate-optimal-p` needs the opposite (every flight materialized before
/// its aircraft group's profiling phase can run), so it always passes `eager: true`.
fn expand_one_bbl_file(
    bbl_path: &Path,
    bbl_opts: BblExpansionOptions,
    debug_mode: bool,
    csv_files: &mut Vec<String>,
    bbl_origin_dirs: &mut HashMap<String, PathBuf>,
    scratch_dirs: &mut Vec<TempDir>,
) {
    if !bbl_opts.eager {
        csv_files.push(bbl_path.to_string_lossy().to_string());
        return;
    }

    if !claim_bbl_expansion(bbl_opts.expanded_bbls, bbl_path) {
        print_discovery_skip_warning(&format!(
            "Note: Skipping {}: input already listed",
            bbl_path.display()
        ));
        return;
    }

    let result = expand_bbl_to_scratch_csvs(
        bbl_path,
        bbl_opts.force_export,
        bbl_opts.keep,
        bbl_opts.keep_base_dir,
        bbl_opts.colliding_stems,
        debug_mode,
    );
    // Whether this eager export succeeds or fails, something else (an export's own separated
    // block, or — on failure — the "Skipping BBL file" message below) is now the last thing on
    // screen, not the preceding discovery-warning group. Reset unconditionally so the next
    // discovery warning (if any) gets its own leading blank line instead of silently attaching
    // to whatever this export attempt printed.
    PRINTED_DISCOVERY_WARNING.store(false, Ordering::Relaxed);
    match result {
        Ok((flights, scratch_dir)) => {
            for (scratch_csv_path, origin_dir) in flights {
                bbl_origin_dirs.insert(scratch_csv_path.clone(), origin_dir);
                csv_files.push(scratch_csv_path);
            }
            if let Some(dir) = scratch_dir {
                scratch_dirs.push(dir);
            }
        }
        Err(err) => {
            eprintln!("⚠️  Skipping BBL file {}: {}", bbl_path.display(), err);
            INPUT_DISCOVERY_FAILED.store(true, Ordering::Relaxed);
        }
    }
}

/// Find CSV/BBL files in a directory, optionally recursing into subdirectories
/// Returns (csv_files, skipped_subdirectories_count, bbl_origin_dirs, scratch_dirs)
fn find_csv_files_in_dir(
    dir_path: &Path,
    recursive: bool,
    bbl_opts: BblExpansionOptions,
    debug_mode: bool,
) -> Result<InputExpansionResult, Box<dyn Error>> {
    let mut visited = HashSet::new();
    find_csv_files_in_dir_impl(dir_path, &mut visited, recursive, bbl_opts, debug_mode)
}

/// Internal implementation with symlink loop protection
/// Returns (csv_files, skipped_subdirectories_count, bbl_origin_dirs, scratch_dirs)
fn find_csv_files_in_dir_impl(
    dir_path: &Path,
    visited: &mut HashSet<PathBuf>,
    recursive: bool,
    bbl_opts: BblExpansionOptions,
    debug_mode: bool,
) -> Result<InputExpansionResult, Box<dyn Error>> {
    let mut csv_files = Vec::new();
    let mut skipped_count = 0;
    let mut bbl_origin_dirs = HashMap::new();
    let mut scratch_dirs = Vec::new();

    // Failures to open this directory are returned as errors: the top-level caller flags them
    // as a failed named input, and the recursive caller downgrades them to a warning.
    if !dir_path.is_dir() {
        return Err(format!("no longer a readable directory: {}", dir_path.display()).into());
    }

    // Canonicalize path to detect symlink loops
    let canonical_path = dir_path.canonicalize().map_err(|err| {
        format!(
            "cannot canonicalize directory {}: {err}",
            dir_path.display()
        )
    })?;

    // Check if we've already visited this directory (symlink loop detection)
    if visited.contains(&canonical_path) {
        eprintln!(
            "⚠️  Skipping directory due to symlink loop: {}",
            dir_path.display()
        );
        return Ok((csv_files, skipped_count, bbl_origin_dirs, scratch_dirs));
    }
    visited.insert(canonical_path);

    let entries = fs::read_dir(dir_path)
        .map_err(|err| format!("cannot read directory {}: {err}", dir_path.display()))?;

    for entry in entries {
        let entry = match entry {
            Ok(entry) => entry,
            Err(err) => {
                eprintln!(
                    "⚠️  Error reading directory entry in '{}': {}",
                    dir_path.display(),
                    err
                );
                continue;
            }
        };
        let path = entry.path();

        // is_dir()/is_file() report false on a metadata error (e.g. a dangling symlink); use
        // fallible metadata so the entry is reported instead of vanishing. Unreadable entries
        // found while scanning a directory are warnings: the other inputs are still processed
        // and the exit status is unchanged.
        let metadata = match fs::metadata(&path) {
            Ok(metadata) => metadata,
            Err(err) => {
                print_discovery_skip_warning(&format!(
                    "⚠️  Cannot read '{}': {}",
                    path.display(),
                    err
                ));
                continue;
            }
        };

        if metadata.is_dir() {
            // Recurse into subdirectories only if recursive flag is set
            if recursive {
                match find_csv_files_in_dir_impl(&path, visited, recursive, bbl_opts, debug_mode) {
                    Ok((
                        mut sub_csv_files,
                        sub_skipped,
                        sub_bbl_origin_dirs,
                        mut sub_scratch_dirs,
                    )) => {
                        csv_files.append(&mut sub_csv_files);
                        skipped_count += sub_skipped;
                        bbl_origin_dirs.extend(sub_bbl_origin_dirs);
                        scratch_dirs.append(&mut sub_scratch_dirs);
                    }
                    Err(err) => {
                        eprintln!(
                            "⚠️  Error processing subdirectory '{}': {}",
                            path.display(),
                            err
                        );
                    }
                }
            } else {
                // Skip this subdirectory
                skipped_count += 1;
                if debug_mode {
                    // Show skip message in debug mode
                    eprintln!(
                        "Note: Skipping subdirectory '{}' (use --recursive to include subdirectories)",
                        path.display()
                    );
                }
            }
        } else if metadata.is_file() {
            // Check if it's a CSV or BBL file
            if let Some(extension) = path.extension() {
                let extension = extension.to_string_lossy();
                if extension.eq_ignore_ascii_case(CSV_EXTENSION) {
                    // Skip header files (these are metadata files, not flight logs)
                    if let Some(path_str) = path.to_str() {
                        let lowercase = path_str.to_ascii_lowercase();
                        if is_header_csv_path(&lowercase) {
                            print_discovery_skip_warning(&format!(
                                "⚠️  Skipping header file: {path_str}"
                            ));
                        } else {
                            csv_files.push(path_str.to_string());
                        }
                    } else {
                        print_discovery_skip_warning(&format!(
                            "⚠️  Skipping file with non-UTF-8 path: {}",
                            path.display()
                        ));
                    }
                } else if is_bbl_extension(&extension) {
                    // A non-UTF-8 path would be converted lossily and later fail to decode as
                    // a nonexistent file; skip it with a warning, as for CSV paths above.
                    if path.to_str().is_none() {
                        print_discovery_skip_warning(&format!(
                            "⚠️  Skipping file with non-UTF-8 path: {}",
                            path.display()
                        ));
                    } else {
                        expand_one_bbl_file(
                            &path,
                            bbl_opts,
                            debug_mode,
                            &mut csv_files,
                            &mut bbl_origin_dirs,
                            &mut scratch_dirs,
                        );
                    }
                }
            }
        }
    }

    // Sort the files for consistent ordering
    csv_files.sort();
    Ok((csv_files, skipped_count, bbl_origin_dirs, scratch_dirs))
}

/// Removes a repeated input path (compared canonically) so one file is analyzed once. A CSV is
/// never dropped for resembling a BBL's export: a name match is not proof of the same log.
fn drop_repeated_inputs(files: Vec<String>) -> Vec<String> {
    let mut seen: HashSet<PathBuf> = HashSet::new();
    let mut kept = Vec::with_capacity(files.len());
    for f in files {
        let canonical = Path::new(&f)
            .canonicalize()
            .unwrap_or_else(|_| PathBuf::from(&f));
        if seen.insert(canonical) {
            kept.push(f);
        } else {
            print_discovery_skip_warning(&format!("Note: Skipping {f}: input already listed"));
        }
    }
    kept
}

/// The full `--help` text. The README usage block is the same text (checked by a test).
fn usage_text(program_name: &str) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();
    let _ =
        writeln!(out,
        "Analyze Betaflight/EmuFlight Blackbox logs (BBL, BFL, or CSV); render plots and a report."
    );
    let _ = writeln!(
        out,
        "\nUsage: {program_name} <input1> [<input2> ...] [OPTIONS]"
    );
    let _ = writeln!(out);
    let _ = writeln!(out, "--- INPUT/OUTPUT OPTIONS ---");
    let _ = writeln!(out);
    let _ = writeln!(out,
        "  <inputX>: CSV, BBL, or BFL files, directories, or wildcards (*.csv, *.bbl, *.bfl). Header"
    );
    let _ = writeln!(out, "            files auto-excluded. A multi-flight .bbl/.bfl can produce one report per eligible flight.");
    let _ = writeln!(out, "            An input with the same bytes as an earlier one is skipped; a different log with the");
    let _ =
        writeln!(out,
        "            same file name gets a `_2` suffix. Output names never get a folder prefix."
    );
    let _ = writeln!(
        out,
        "  -O, --output-dir <directory>: Output directory (default: source folder)."
    );
    let _ = writeln!(
        out,
        "  -R, --recursive: Recursively find CSV/BBL/BFL files in subdirectories."
    );
    let _ = writeln!(
        out,
        "  -F, --force-export: Export .bbl/.bfl flights bbl_parser would otherwise skip as"
    );
    let _ = writeln!(
        out,
        "            low-value (very short / low data density / minimal gyro activity)."
    );
    let _ = writeln!(
        out,
        "  -K, --keep: Keep the exported .csv/.headers.csv files (source folder, or"
    );
    let _ = writeln!(
        out,
        "              -O/--output-dir). A later --keep run uses an existing export (CSV and"
    );
    let _ = writeln!(
        out,
        "              .headers.csv) instead of decoding; -F/--force-export re-extracts."
    );
    let _ = writeln!(out);
    let _ = writeln!(out, "--- PLOT TYPE SELECTION ---");
    let _ = writeln!(out);
    let _ = writeln!(
        out,
        "  --core           [default] Step Response, Gyro Spectrums, D-term Spectrums,"
    );
    let _ = writeln!(
        out,
        "                   Setpoint vs Gyro, Gyro vs Unfiltered, Motor Spectrums,"
    );
    let _ = writeln!(out, "                   RC Command Activity.");
    let _ = writeln!(
        out,
        "  --extended       All plots except Bode — adds PIDsum/Error, PID Activity,"
    );
    let _ = writeln!(
        out,
        "                   Setpoint Derivative, Gyro PSD, D-term PSD, heatmaps, and"
    );
    let _ = writeln!(
        out,
        "                   Motor vs eRPM (requires bidirectional DShot telemetry)."
    );
    let _ = writeln!(
        out,
        "                   Dynamic Notch Activity (needs debug_mode FFT_FREQ) is also added."
    );
    let _ = writeln!(out, "  --step           Step response only.");
    let _ = writeln!(
        out,
        "  --bode           Bode only (requires chirp/sweep system-id test flight)."
    );
    let _ = writeln!(
        out,
        "  --desync         Motor vs eRPM plot only (needs eRPM telemetry). Desync"
    );
    let _ = writeln!(
        out,
        "                   detection itself (Fallback tier) still runs without it."
    );
    let _ = writeln!(out);
    let _ = writeln!(out, "--- ANALYSIS OPTIONS ---");
    let _ = writeln!(out);
    let _ = writeln!(
        out,
        "  --butterworth    Show Butterworth PT1 cutoffs on gyro/D-term spectrum plots."
    );
    let _ =
        writeln!(out,
        "  --dps <value>    Deg/s threshold for detailed step response plots (positive number)."
    );
    let _ = writeln!(
        out,
        "  --estimate-optimal-p  [EXPERIMENTAL] Optimal P estimation from throttle-punch"
    );
    let _ = writeln!(
        out,
        "                        dynamics; needs 5+ punches (one log or pooled group)."
    );
    let _ = writeln!(
        out,
        "                        Requires header metadata (.headers.csv or embedded); skips if absent."
    );
    let _ = writeln!(
        out,
        "                        Its Td target always profiles the full file, ignoring"
    );
    let _ = writeln!(
        out,
        "                        --start/--end; only its Td measurement is trimmed."
    );
    let _ = writeln!(out);
    let _ = writeln!(out, "--- TIME WINDOW ---");
    let _ = writeln!(out);
    let _ = writeln!(
        out,
        "  --start <seconds>  Trim analysis to this offset onward, relative to the"
    );
    let _ = writeln!(
        out,
        "                     start of the log. Omit to start at the log start."
    );
    let _ = writeln!(
        out,
        "  --end <seconds>    Trim analysis up to this offset, relative to the"
    );
    let _ = writeln!(
        out,
        "                     start of the log. Omit to end at the log end."
    );
    let _ = writeln!(
        out,
        "                     Independent — use either or both. Applies before every"
    );
    let _ = writeln!(
        out,
        "                     analysis and plot (step response may skip if the"
    );
    let _ = writeln!(out, "                     trimmed window is too short).");
    let _ = writeln!(out);
    let _ = writeln!(out, "--- GENERAL ---");
    let _ = writeln!(out);
    let _ = writeln!(
        out,
        "  --debug          Show detailed metadata during processing."
    );
    let _ = writeln!(out, "  -h, --help       Show this help message and exit.");
    let _ = writeln!(out, "  -V, --version    Show version information.");
    out
}

fn print_usage_and_exit(program_name: &str) {
    eprint!("{}", usage_text(program_name));
    std::process::exit(1);
}

/// Parses a `--start`/`--end` style flag: consumes its numeric value, rejects a negative or a
/// repeated flag, and advances `i` past the value. Exits via `print_usage_and_exit` on error.
/// Also captures the argument's raw text into `raw_slot` for use in the output filename suffix
/// (see `AnalysisOptions::trim_start_str` for why).
fn parse_trim_flag(
    flag: &str,
    slot: &mut Option<f64>,
    raw_slot: &mut Option<String>,
    args: &[String],
    i: &mut usize,
    program_name: &str,
) {
    if slot.is_some() {
        eprintln!("Error: {flag} argument specified more than once.");
        print_usage_and_exit(program_name);
    }
    if *i + 1 >= args.len() {
        eprintln!("Error: {flag} requires a numeric value (seconds).");
        print_usage_and_exit(program_name);
    }
    match args[*i + 1].parse::<f64>() {
        Ok(val) if val >= TRIM_START_DEFAULT_S => {
            *slot = Some(val);
            *raw_slot = Some(args[*i + 1].clone());
            *i += 1;
        }
        Ok(val) => {
            eprintln!("Error: {flag} must be >= {TRIM_START_DEFAULT_S}: {val}");
            print_usage_and_exit(program_name);
        }
        Err(_) => {
            eprintln!("Error: Invalid numeric value for {flag}: {}", args[*i + 1]);
            print_usage_and_exit(program_name);
        }
    }
}

/// Extract an aircraft grouping key from a file path alone.
///
/// Fallback key used when the log header has no usable `Craft name` (see
/// `aircraft_group_key`) — e.g. no `.headers.csv` sidecar and no embedded header block.
/// Strips the date-time portion (`_YYYYMMDD_HHMMSS`) so files from the same aircraft
/// across multiple sessions share one key.  When the craft name follows the timestamp
/// (e.g. the standard Betaflight naming scheme), it is appended to the prefix so that
/// different craft logged under the same generic prefix remain distinct. This filename
/// heuristic cannot help when the name was manually changed or is a generic MSC-mode
/// export with nothing after the timestamp — such files still collapse into one group.
///
/// Examples:
///   `EMUF_BLACKBOX_LOG_FOXEERF722V4_426_20240406_132335_notes.19.csv`
///     → `EMUF_BLACKBOX_LOG_FOXEERF722V4_426`  (craft name precedes date)
///   `BTFL_BLACKBOX_LOG_20250517_130413_STELLARH7DEV.02.csv`
///     → `BTFL_BLACKBOX_LOG_STELLARH7DEV`  (generic prefix; craft name appended from suffix)
///
/// Files without a date pattern are treated as unique aircraft (full stem as key).
fn extract_aircraft_key(path: &Path) -> String {
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");

    // Scan for the pattern _YYYYMMDD_HHMMSS (8-digit date, underscore, 6-digit time).
    let bytes = stem.as_bytes();
    let min_len = 16; // '_' + 8 digits + '_' + 6 digits
    if bytes.len() >= min_len {
        for i in 0..=(bytes.len() - min_len) {
            if bytes[i] == b'_'
                && bytes[i + 1..i + 9].iter().all(|&b| b.is_ascii_digit())
                && bytes[i + 9] == b'_'
                && bytes[i + 10..i + 16].iter().all(|&b| b.is_ascii_digit())
            {
                // i == 0 would give an empty key; fall through to full stem.
                if i > 0 {
                    let prefix = &stem[..i];
                    let after_datetime = &stem[(i + 16)..];
                    // When the prefix is a generic firmware placeholder (ends with
                    // "BLACKBOX_LOG"), the craft name sits in the suffix; include it
                    // so files from different craft don't collapse into one group.
                    if !after_datetime.is_empty() && prefix.ends_with("BLACKBOX_LOG") {
                        let craft = after_datetime.strip_prefix('_').unwrap_or(after_datetime);
                        // Strip trailing log-number suffix (e.g. ".02", ".19").
                        let craft = if let Some(dot) = craft.rfind('.') {
                            let tail = &craft[dot + 1..];
                            if tail.chars().all(|c| c.is_ascii_digit()) {
                                &craft[..dot]
                            } else {
                                craft
                            }
                        } else {
                            craft
                        };
                        if !craft.is_empty() {
                            return format!("{}_{}", prefix, craft);
                        }
                    }
                    return prefix.to_string();
                }
            }
        }
    }

    // No date pattern found — use full stem.
    stem.to_string()
}

/// Resolve the aircraft grouping key for one file.
///
/// The log header's `Craft name` is authoritative when present and non-empty — it survives
/// a pilot renaming the file and is the only signal available for generic/MSC-mode exports,
/// where the filename carries no craft-distinguishing suffix at all (see
/// `extract_aircraft_key`). Falls back to the filename-derived key only when no header
/// metadata is available (no `.headers.csv` sidecar and none embedded in the CSV) or the
/// header has no `Craft name` entry.
///
/// A header-sourced key is namespaced with a `craft:` prefix so it can never collide with a
/// filename-derived key by coincidence — the two are drawn from different identity sources
/// and must never be treated as equal. Mixing craft names across two genuinely different
/// aircraft that share the same pilot-set name is an accepted limitation: it requires pilots
/// to keep craft names unique, same as any other tool keyed on it.
///
/// `use_header_craft_name` skips the header pre-scan entirely when false — grouping only
/// affects the optimal-P profiler's aircraft grouping, so a run without `--estimate-optimal-p`
/// has no reason to pay for reading each file's header a second time.
fn aircraft_group_key(path: &Path, debug_mode: bool, use_header_craft_name: bool) -> String {
    if use_header_craft_name {
        if let Some(craft_name) = log_parser::peek_craft_name(path, debug_mode) {
            return format!("craft:{craft_name}");
        }
    }
    extract_aircraft_key(path)
}

/// Group a list of file paths by aircraft key.
///
/// Returns a `BTreeMap` (sorted by key) mapping each aircraft key to its files.
fn group_files_by_aircraft(
    input_files: &[String],
    debug_mode: bool,
    use_header_craft_name: bool,
) -> BTreeMap<String, Vec<String>> {
    let mut groups: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for file in input_files {
        let key = aircraft_group_key(Path::new(file), debug_mode, use_header_craft_name);
        groups.entry(key).or_default().push(file.clone());
    }
    groups
}

/// Parse all files in a group and collect torque-inertia ratio estimates.
///
/// This is the Phase 1 profiling pass. Each file is parsed once and the result
/// is cached and returned alongside the profile. Phase 2 (`process_file`) reuses
/// the cache entry instead of re-parsing the same file.
fn profile_aircraft_group(
    files: &[String],
    debug_mode: bool,
) -> (AircraftProfile, Vec<LogParseResult>) {
    let mut all_axis_ratios: [Vec<f64>; crate::axis_names::AXIS_COUNT] =
        std::array::from_fn(|_| Vec::new());
    let mut files_profiled: usize = 0;
    let mut axis_files = [0usize; crate::axis_names::AXIS_COUNT];
    let mut parsed_cache: Vec<LogParseResult> = Vec::with_capacity(files.len());

    for file_str in files {
        let path = Path::new(file_str);
        let parse_result = parse_log_file(path, debug_mode);
        match &parse_result {
            Ok((log_data, Some(sr), ..)) => {
                let ratios = extract_punch_ratios(log_data, *sr);
                let total_events: usize = ratios.iter().map(|v| v.len()).sum();
                add_axis_file_counts(&ratios, &mut axis_files);
                for (axis, axis_ratio_vec) in all_axis_ratios.iter_mut().enumerate() {
                    axis_ratio_vec.extend_from_slice(&ratios[axis]);
                }
                if debug_mode {
                    println!(
                        "  [torque-profile] {}: {} throttle-punch events across all axes",
                        path.file_name()
                            .and_then(|s| s.to_str())
                            .unwrap_or(file_str),
                        total_events
                    );
                }
                if total_events > 0 {
                    files_profiled += 1;
                }
            }
            Ok((_, None, ..)) => {
                if debug_mode {
                    eprintln!("  [torque-profile] Skipping {} (no sample rate)", file_str);
                }
            }
            Err(e) => {
                if debug_mode {
                    eprintln!("  [torque-profile] Failed to parse {}: {}", file_str, e);
                }
            }
        }
        parsed_cache.push(parse_result);
    }

    if debug_mode {
        println!(
            "  [torque-profile] Profiled {} file(s). Events: Roll={}, Pitch={}, Yaw={}",
            files_profiled,
            all_axis_ratios[0].len(),
            all_axis_ratios[1].len(),
            all_axis_ratios[2].len()
        );
    }

    let mut profile = AircraftProfile::from_axis_ratios(all_axis_ratios);
    profile.file_count = files_profiled;
    for (axis, count) in axis_files.iter().enumerate() {
        profile.axes[axis].file_count = *count;
    }
    (profile, parsed_cache)
}

fn process_file(
    input_file_str: &str,
    // `Some(n)` names the outputs `{stem}_{n}`: a different log that shares this file name.
    name_suffix: Option<u32>,
    output_dir: Option<&Path>,
    plot_config: PlotConfig,
    analysis_opts: AnalysisOptions,
    aircraft_profile: &AircraftProfile,
    pre_parsed: Option<LogParseResult>,
) -> Result<(), Box<dyn Error>> {
    // --- Setup paths and names ---
    let input_path = Path::new(input_file_str);
    if !input_path.exists() {
        return Err(format!("Input file not found: {input_file_str}").into());
    }
    // No leading blank line here — callers own the file-to-file separator, since a scratch CSV
    // freshly exported from a .bbl needs to stay visually attached to its own "--- Exporting
    // ... ---" line rather than getting a second blank line of its own.
    println!("--- Processing file: {input_file_str} ---");

    let file_stem_cow = input_path
        .file_stem()
        .unwrap_or_else(|| std::ffi::OsStr::new("unknown_filestem"))
        .to_string_lossy();
    let mut root_name_string: String = match name_suffix {
        Some(n) => format!("{file_stem_cow}_{n}"),
        None => file_stem_cow.to_string(),
    };

    // --- Data Reading and Header Status ---
    let (
        mut all_log_data,
        sample_rate,
        f_term_header_found,
        setpoint_header_found,
        gyro_header_found,
        _gyro_unfilt_header_found,
        _debug_header_found,
        using_debug_fallback,
        header_metadata,
        motor_channels,
    ) = match pre_parsed
        // A cached parse failure may be transient (file locked/still being flushed at
        // profiling time); retry with a fresh parse rather than reusing a stale error.
        .filter(|r| r.is_ok())
        .unwrap_or_else(|| parse_log_file(input_path, analysis_opts.debug_mode))
    {
        Ok(data) => data,
        Err(e) => {
            // The caller records the failure and continues with the next file.
            return Err(format!("Parsing log: {e}").into());
        }
    };

    if all_log_data.is_empty() {
        return Err(format!(
            "No valid data rows read from {input_file_str}, cannot generate plots."
        )
        .into());
    }

    // Captured before zeroing below — this note is the only place absolute FC uptime is shown,
    // for cross-referencing against OSD/video overlays that also display FC uptime.
    let log_first = all_log_data.first().and_then(|row| row.time_sec);
    let log_last = all_log_data.last().and_then(|row| row.time_sec);
    if let (Some(f), Some(l)) = (log_first, log_last) {
        if l > f {
            println!(
                "Note: Log spans absolute time {f:.3}s-{l:.3}s (duration {:.3}s) of {input_file_str}",
                l - f
            );
        }
    }

    // --- Apply --start/--end time-window trim ---
    // Runs before every analysis/plot module below, so all of them see only the trimmed rows —
    // except Motor Desync Detection, which needs the full untrimmed log for its baseline
    // statistics (see `desync_full_log_data`/`desync_report_window` below and IT #182).
    let mut trim_window: Option<(f64, f64, usize)> = None;
    // Motor Desync Detection baselines must not shrink with the trim window (IT #182) — captured
    // only when a trim actually runs; `None` for both means "use all_log_data itself, unfiltered",
    // identical to today's untrimmed behavior.
    let mut desync_full_log_data: Option<Vec<LogRowData>> = None;
    let mut desync_report_window: Option<(f64, f64)> = None;
    if analysis_opts.trim_start.is_some() || analysis_opts.trim_end.is_some() {
        let (log_first, log_last) = match (log_first, log_last) {
            (Some(f), Some(l)) if l > f => (f, l),
            _ => {
                return Err(format!(
                    "Cannot apply --start/--end trim to {input_file_str}: time data unavailable."
                )
                .into());
            }
        };
        let duration = log_last - log_first;
        let rel_start = analysis_opts.trim_start.unwrap_or(TRIM_START_DEFAULT_S);
        let rel_end = analysis_opts.trim_end.unwrap_or(duration);
        if rel_start >= duration {
            return Err(format!(
                "--start {rel_start:.3}s is at or beyond log duration ({duration:.3}s) for {input_file_str}"
            ).into());
        }
        if rel_end > duration {
            return Err(format!(
                "--end {rel_end:.3}s exceeds log duration ({duration:.3}s) for {input_file_str}"
            )
            .into());
        }
        if rel_start >= rel_end {
            return Err(format!(
                "--start ({rel_start:.3}s) must be less than --end ({rel_end:.3}s) for {input_file_str}"
            ).into());
        }
        let window_start = log_first + rel_start;
        let window_end = log_first + rel_end;
        desync_full_log_data = Some(all_log_data.clone());
        desync_report_window = Some((window_start, window_end));
        all_log_data.retain(|row| {
            row.time_sec
                .is_some_and(|t| t >= window_start && t <= window_end)
        });
        if all_log_data.is_empty() {
            return Err(format!(
                "--start/--end window leaves no data rows for {input_file_str} (log spans 0.000s-{duration:.3}s)"
            ).into());
        }
        println!(
            "Note: Trimmed to {rel_start:.3}s-{rel_end:.3}s ({} rows, log duration {duration:.3}s) of {input_file_str}",
            all_log_data.len()
        );
        if rel_end - rel_start < EXCLUDE_START_S + EXCLUDE_END_S {
            println!(
                "Note: Trimmed window ({:.3}s) is shorter than the {:.1}s step-response margin — step response will likely be skipped.",
                rel_end - rel_start,
                EXCLUDE_START_S + EXCLUDE_END_S
            );
        }
        trim_window = Some((rel_start, rel_end, all_log_data.len()));
        // Use the raw --start/--end text the user typed, not a rounded re-format of the parsed
        // f64: two distinct inputs then can never collide on the same filename (a rounded
        // format could, e.g. --start 1.0001 and --start 1.0004 both rounding to "1.000"). The
        // omitted side (no raw text) falls back to a fixed formatted default, which is the same
        // for every run of the same file and so can't newly collide with itself either.
        let start_label = analysis_opts
            .trim_start_str
            .clone()
            .unwrap_or_else(|| format!("{rel_start:.3}"));
        let end_label = analysis_opts
            .trim_end_str
            .clone()
            .unwrap_or_else(|| format!("{rel_end:.3}"));
        root_name_string = format!("{root_name_string}_trim{start_label}s-{end_label}s");
    }

    // Zero the timeline to the log's own start (regardless of --start/--end trimming) so every
    // plot and console/report timestamp reads flight-relative time, not raw FC uptime, while a
    // trimmed window still shows its true offset into the flight instead of resetting to 0.
    // Applied to all_log_data and, when present, to the untrimmed clone/window Motor Desync
    // Detection uses for its full-log baseline — both must share the same zero point as the
    // plots, or its reported event timestamps would disagree with everything else.
    if let Some(origin) = log_first {
        for row in &mut all_log_data {
            if let Some(t) = row.time_sec.as_mut() {
                *t -= origin;
            }
        }
        if let Some(full_data) = desync_full_log_data.as_mut() {
            for row in full_data.iter_mut() {
                if let Some(t) = row.time_sec.as_mut() {
                    *t -= origin;
                }
            }
        }
        if let Some((window_start, window_end)) = desync_report_window.as_mut() {
            *window_start -= origin;
            *window_end -= origin;
        }
    }

    // Parse PID metadata from headers
    let pid_metadata = parse_pid_metadata(&header_metadata);

    // Display P:D ratios for tuning analysis (Roll and Pitch only)
    // Note: Each aircraft may have different optimal P:D ratios depending on frame,
    // motors, props, etc. Goal ratio should be determined from step response analysis.
    println!("\n--- PID Tuning Analysis ---");

    // Roll axis
    if let Some(roll_ratio) = pid_metadata.roll.calculate_pd_ratio() {
        println!("Roll P:D Ratio: {:.2}", roll_ratio);
    } else {
        println!("Roll P:D Ratio: N/A (insufficient PID data)");
    }

    // Pitch axis
    if let Some(pitch_ratio) = pid_metadata.pitch.calculate_pd_ratio() {
        println!("Pitch P:D Ratio: {:.2}", pitch_ratio);
    } else {
        println!("Pitch P:D Ratio: N/A (insufficient PID data)");
    }

    // Yaw axis (informational only - different tuning philosophy)
    if let Some(yaw_ratio) = pid_metadata.yaw.calculate_pd_ratio() {
        println!(
            "Yaw P:D Ratio: {:.2} (informational - yaw tuning differs from roll/pitch)",
            yaw_ratio
        );
    } else {
        println!("Yaw P:D Ratio: N/A (yaw often uses minimal or no D-term)");
    }
    println!("Note: Optimal P:D ratio varies per aircraft. Check step response for overshoot/undershoot.");

    let pd_ratios_for_report: [Option<f64>; AXIS_COUNT] = [
        pid_metadata.roll.calculate_pd_ratio(),
        pid_metadata.pitch.calculate_pd_ratio(),
        pid_metadata.yaw.calculate_pd_ratio(),
    ];

    let d_ranges_for_report: [Option<(u32, u32)>; AXIS_COUNT] = {
        let dmax = pid_metadata.is_dmax_enabled();
        [&pid_metadata.roll, &pid_metadata.pitch, &pid_metadata.yaw]
            .map(|axis| axis.d_range_for_display(dmax))
    };

    let pid_labels_for_report: [String; AXIS_COUNT] = {
        let fw = pid_metadata.get_firmware_type();
        let dmax = pid_metadata.is_dmax_enabled();
        [&pid_metadata.roll, &pid_metadata.pitch, &pid_metadata.yaw]
            .map(|a| a.format_for_report(fw, dmax))
    };

    let mut has_nonzero_f_term_data = [false; 3];
    for axis in 0..crate::axis_names::AXIS_NAMES.len() {
        if f_term_header_found[axis]
            && all_log_data
                .iter()
                .any(|row| row.f_term[axis].is_some_and(|val| val.abs() > 1e-9))
        {
            has_nonzero_f_term_data[axis] = true;
        }
    }

    // --- Calculate Step Response Data ---
    let mut contiguous_sr_input_data: [(Vec<f64>, Vec<f32>, Vec<f32>); 3] = [
        (Vec::new(), Vec::new(), Vec::new()),
        (Vec::new(), Vec::new(), Vec::new()),
        (Vec::new(), Vec::new(), Vec::new()),
    ];

    let first_time = all_log_data.first().and_then(|row| row.time_sec);
    let last_time = all_log_data.last().and_then(|row| row.time_sec);

    let mut required_headers_for_sr_input = true;
    for axis in 0..crate::axis_names::AXIS_NAMES.len() {
        if !setpoint_header_found[axis] || !gyro_header_found[axis] {
            required_headers_for_sr_input = false;
            break;
        }
    }

    if let (Some(first_time_val), Some(last_time_val), Some(_sr_val_check)) =
        (first_time, last_time, sample_rate)
    {
        // Renamed _sr to _sr_val_check to avoid conflict
        if required_headers_for_sr_input {
            for row in &all_log_data {
                if let (
                    Some(time),
                    Some(setpoint_roll),
                    Some(gyro_roll),
                    Some(setpoint_pitch),
                    Some(gyro_pitch),
                    Some(setpoint_yaw),
                    Some(gyro_yaw),
                ) = (
                    row.time_sec,
                    row.setpoint[0],
                    row.gyro[0],
                    row.setpoint[1],
                    row.gyro[1],
                    row.setpoint[2],
                    row.gyro[2],
                ) {
                    if time >= first_time_val + EXCLUDE_START_S
                        && time <= last_time_val - EXCLUDE_END_S
                    {
                        contiguous_sr_input_data[0].0.push(time);
                        contiguous_sr_input_data[0].1.push(setpoint_roll as f32);
                        contiguous_sr_input_data[0].2.push(gyro_roll as f32);
                        contiguous_sr_input_data[1].0.push(time);
                        contiguous_sr_input_data[1].1.push(setpoint_pitch as f32);
                        contiguous_sr_input_data[1].2.push(gyro_pitch as f32);
                        contiguous_sr_input_data[2].0.push(time);
                        contiguous_sr_input_data[2].1.push(setpoint_yaw as f32);
                        contiguous_sr_input_data[2].2.push(gyro_yaw as f32);
                    }
                }
            }
        } else {
            println!(
                "
INFO: Skipping Step Response data collection for {input_file_str}: Setpoint or Gyro headers missing."
            );
        }
    } else {
        let reason = if first_time.is_none() || last_time.is_none() {
            "Time range unknown"
        } else {
            "Sample Rate unknown"
        };
        println!(
            "
INFO: Skipping Step Response input data filtering for {input_file_str}: {reason}."
        );
    }

    println!(
        "
--- Calculating Step Response for {input_file_str} ---"
    );
    let mut step_response_calculation_results: StepResponseResults = [None, None, None];

    // Store peak values and current state for display
    let mut peak_values: [Option<f64>; 3] = [None, None, None];
    let mut current_pd_ratios: [Option<f64>; 3] = [None, None, None];
    let mut assessments: [Option<&str>; 3] = [None, None, None];

    // Conservative recommendations (based on peak response analysis)
    let mut recommended_pd_conservative: [Option<f64>; 3] = [None, None, None];
    let mut recommended_d_conservative: [Option<u32>; 3] = [None, None, None];
    let mut recommended_d_min_conservative: [Option<u32>; 3] = [None, None, None];
    let mut recommended_d_max_conservative: [Option<u32>; 3] = [None, None, None];

    // Aggressive recommendations (more D for better damping)
    let mut recommended_pd_aggressive: [Option<f64>; 3] = [None, None, None];
    let mut recommended_d_aggressive: [Option<u32>; 3] = [None, None, None];
    let mut recommended_d_min_aggressive: [Option<u32>; 3] = [None, None, None];
    let mut recommended_d_max_aggressive: [Option<u32>; 3] = [None, None, None];

    // Setpoint authority per axis (captured for report)
    let mut setpoint_authority_names: [Option<&'static str>; AXIS_COUNT] =
        std::array::from_fn(|_| None);
    let mut setpoint_authority_means: [Option<f32>; AXIS_COUNT] = std::array::from_fn(|_| None);

    // Step response warnings per axis (captured for report)
    let mut step_warnings: [Vec<String>; AXIS_COUNT] = std::array::from_fn(|_| Vec::new());

    if let Some(sr) = sample_rate {
        for axis_index in 0..crate::axis_names::AXIS_NAMES.len() {
            let axis_name = crate::axis_names::AXIS_NAMES[axis_index];
            let required_headers_found =
                setpoint_header_found[axis_index] && gyro_header_found[axis_index];
            if required_headers_found && !contiguous_sr_input_data[axis_index].0.is_empty() {
                println!("  Attempting step response calculation for {axis_name}...");
                let time_arr = Array1::from(contiguous_sr_input_data[axis_index].0.clone());
                let setpoints_arr = Array1::from(contiguous_sr_input_data[axis_index].1.clone());
                let gyros_filtered_arr =
                    Array1::from(contiguous_sr_input_data[axis_index].2.clone());

                let min_required_samples = (FRAME_LENGTH_S * sr).ceil() as usize;
                if time_arr.len() >= min_required_samples {
                    match calc_step_response::calculate_step_response(
                        &time_arr,
                        &setpoints_arr,
                        &gyros_filtered_arr,
                        sr,
                    ) {
                        Ok(result) => {
                            let num_qc_windows = result.1.shape()[0];
                            if num_qc_windows > 0 {
                                step_response_calculation_results[axis_index] = Some(result);
                                println!("    ... Calculation successful for {axis_name}. {num_qc_windows} windows passed QC.");
                            } else {
                                println!("    ... Calculation returned no valid windows for {axis_name}. Skipping.");
                            }
                        }
                        Err(e) => {
                            eprintln!("    ... Calculation failed for {axis_name}: {e}");
                        }
                    }
                } else {
                    println!("    ... Insufficient data for {axis_name}. Skipping.");
                }
            } else {
                println!("    ... Required headers not found for {axis_name}. Skipping.");
            }
        }
    } else {
        println!("    ... No sample rate available. Skipping step response calculations.");
    }

    // Analyze step response and provide P:D ratio recommendations based on overshoot/undershoot
    if sample_rate.is_some() {
        println!("\n--- Step Response Analysis & P:D Ratio Recommendations ---");
        println!("Note: These are STARTING POINTS based on step response analysis.");
        println!("      These recommendations focus on D-term tuning (P:D ratio).");
        if analysis_opts.estimate_optimal_p {
            println!(
                "      See 'Optimal P Estimation' below for P gain magnitude recommendations."
            );
        }
        println!("      Always test in a safe environment. Conservative = safer first step.");
        println!("      Moderate = for experienced pilots (test carefully to avoid hot motors).");
        for axis_index in 0..crate::axis_names::ROLL_PITCH_AXIS_COUNT {
            // Only Roll (0) and Pitch (1)
            let axis_name = crate::axis_names::AXIS_NAMES[axis_index];

            if let Some((response_time, valid_stacked_responses, valid_window_max_setpoints)) =
                &step_response_calculation_results[axis_index]
            {
                if valid_stacked_responses.shape()[0] > 0 && !response_time.is_empty() {
                    // Calculate average response to analyze
                    let num_windows = valid_stacked_responses.shape()[0];
                    let response_length = response_time.len();
                    let mask: Array1<f32> = Array1::ones(num_windows);

                    if let Some(avg_response) = calc_step_response::displayed_response(
                        valid_stacked_responses,
                        &mask,
                        response_length,
                        sample_rate.unwrap_or_default(),
                    ) {
                        // Find peak value
                        if let Some(peak_value) = calc_step_response::find_axis_peak_value(
                            &avg_response,
                            sample_rate.unwrap_or_default(),
                            axis_index,
                        ) {
                            let current_ratio = if axis_index == 0 {
                                pid_metadata.roll.calculate_pd_ratio()
                            } else {
                                pid_metadata.pitch.calculate_pd_ratio()
                            };

                            if let Some(current_pd_ratio) = current_ratio {
                                // Analyze overshoot/undershoot based on peak response and calculate recommended ratio
                                // Peak zones (see constants.rs for threshold values):
                                //   < PEAK_UNDERSHOOT_MAX        = undershoot:   Recommendation (conservative) proportional D decrease
                                //   PEAK_UNDERSHOOT_MAX..PEAK_OPTIMAL_MIN = near optimal: Recommendation (none)
                                //   PEAK_OPTIMAL_MIN..PEAK_ACCEPTABLE_MIN = optimal:      Recommendation (none)
                                //   PEAK_ACCEPTABLE_MIN..PEAK_ACCEPTABLE_MAX = acceptable: Recommendation (conservative)
                                //   PEAK_ACCEPTABLE_MAX..PEAK_SIGNIFICANT_MIN = overshoot:  Recommendation (conservative)
                                //   > PEAK_SIGNIFICANT_MIN       = significant:  conservative + moderate + aggressive
                                let (assessment, recommended_ratio) = if peak_value
                                    > crate::constants::PEAK_SIGNIFICANT_MIN
                                {
                                    (
                                        "Significant overshoot",
                                        current_pd_ratio
                                            * crate::constants::PD_RATIO_CONSERVATIVE_MULTIPLIER,
                                    )
                                } else if peak_value > crate::constants::PEAK_ACCEPTABLE_MAX {
                                    (
                                        "Overshoot",
                                        current_pd_ratio
                                            * crate::constants::PEAK_OVERSHOOT_MULTIPLIER,
                                    )
                                } else if peak_value >= crate::constants::PEAK_ACCEPTABLE_MIN {
                                    (
                                        "Acceptable",
                                        current_pd_ratio
                                            * crate::constants::PEAK_ACCEPTABLE_MULTIPLIER,
                                    )
                                } else if peak_value >= crate::constants::PEAK_OPTIMAL_MIN {
                                    ("Optimal", current_pd_ratio)
                                } else if peak_value >= crate::constants::PEAK_UNDERSHOOT_MAX {
                                    ("Near optimal", current_pd_ratio)
                                } else {
                                    // Proportional D decrease: scale P:D toward the optimal sweet-spot centre
                                    let multiplier = crate::constants::PEAK_OPTIMAL_TARGET
                                        / peak_value.max(crate::constants::PEAK_VALUE_MIN_CLAMP);
                                    ("Undershoot", current_pd_ratio * multiplier)
                                };

                                // Store peak value, current P:D ratio, and assessment for plot legends
                                peak_values[axis_index] = Some(peak_value);
                                current_pd_ratios[axis_index] = Some(current_pd_ratio);
                                assessments[axis_index] = Some(assessment);

                                // Always store recommendations for zones where the delta is small by
                                // design (Acceptable ≈2%, Undershoot near-boundary ≈5% at low P:D)
                                // to avoid the 5% gate suppressing valid recommendations.
                                if crate::data_input::pid_metadata::pd_advice_passes_change_gate(
                                    assessment,
                                    current_pd_ratio,
                                    recommended_ratio,
                                ) {
                                    // store conservative recommendation for later use in plots
                                    recommended_pd_conservative[axis_index] =
                                        Some(recommended_ratio);

                                    // Calculate moderate recommendation for any overshoot (>PEAK_ACCEPTABLE_MAX)
                                    // Base directly on current_pd_ratio so the result is always
                                    // current * PD_RATIO_MODERATE_MULTIPLIER regardless of which
                                    // conservative-tier multiplier was applied to recommended_ratio.
                                    let moderate_ratio =
                                        if peak_value > crate::constants::PEAK_ACCEPTABLE_MAX {
                                            let ratio = current_pd_ratio
                                                * crate::constants::PD_RATIO_MODERATE_MULTIPLIER;
                                            recommended_pd_aggressive[axis_index] = Some(ratio);
                                            Some(ratio)
                                        } else {
                                            None
                                        };

                                    if let Some(_axis_pid_p) = if axis_index == 0 {
                                        pid_metadata.roll.p
                                    } else {
                                        pid_metadata.pitch.p
                                    } {
                                        // Check if D-Min/D-Max system is enabled
                                        let dmax_enabled = pid_metadata.is_dmax_enabled();

                                        // calculate recommended D (and D-Min/D-Max if applicable) for conservative ratio
                                        let (rec_d, rec_d_min, rec_d_max) = if axis_index == 0 {
                                            pid_metadata.roll.calculate_goal_d_with_range(
                                                recommended_ratio,
                                                dmax_enabled,
                                            )
                                        } else {
                                            pid_metadata.pitch.calculate_goal_d_with_range(
                                                recommended_ratio,
                                                dmax_enabled,
                                            )
                                        };
                                        recommended_d_conservative[axis_index] = rec_d;
                                        recommended_d_min_conservative[axis_index] = rec_d_min;
                                        recommended_d_max_conservative[axis_index] = rec_d_max;

                                        // calculate recommended D (and D-Min/D-Max if applicable) for moderate ratio
                                        // ONLY if moderate ratio was calculated (peak > 1.15)
                                        if let Some(mod_ratio) = moderate_ratio {
                                            let (rec_d_agg, rec_d_min_agg, rec_d_max_agg) =
                                                if axis_index == 0 {
                                                    pid_metadata.roll.calculate_goal_d_with_range(
                                                        mod_ratio,
                                                        dmax_enabled,
                                                    )
                                                } else {
                                                    pid_metadata.pitch.calculate_goal_d_with_range(
                                                        mod_ratio,
                                                        dmax_enabled,
                                                    )
                                                };
                                            recommended_d_aggressive[axis_index] = rec_d_agg;
                                            recommended_d_min_aggressive[axis_index] =
                                                rec_d_min_agg;
                                            recommended_d_max_aggressive[axis_index] =
                                                rec_d_max_agg;
                                        }
                                    }
                                }

                                println!("{axis_name}: Actual Peak={peak_value:.3} → {assessment}");

                                // Always show current P:D ratio with quality assessment
                                let axis_pid = if axis_index == 0 {
                                    &pid_metadata.roll
                                } else {
                                    &pid_metadata.pitch
                                };

                                if axis_pid.p.is_some() {
                                    println!("  Current P:D={current_pd_ratio:.2}");
                                    // Needed in both branches below
                                    let dmax_enabled = pid_metadata.is_dmax_enabled();

                                    // Setpoint Authority from mean of per-window max setpoints
                                    let (authority, authority_mean) = compute_setpoint_authority(
                                        valid_window_max_setpoints.as_slice().unwrap_or(&[]),
                                    )
                                    .unwrap_or((SetpointAuthority::Low, 0.0));
                                    setpoint_authority_names[axis_index] = Some(authority.name());
                                    setpoint_authority_means[axis_index] = Some(authority_mean);
                                    println!(
                                        "  Setpoint Authority: {} (mean={:.0}dps \u{22a2}\u{2265}{}dps)",
                                        authority.name(),
                                        authority_mean,
                                        crate::constants::LOW_AUTHORITY_SETPOINT_THRESHOLD_DEG_S as u32
                                    );

                                    // Show recommendations if they were computed (threshold exceeded)
                                    if recommended_pd_conservative[axis_index].is_some() {
                                        // Check for extreme overshoot (may indicate deeper issues)
                                        if peak_value > crate::constants::SEVERE_OVERSHOOT_THRESHOLD
                                        {
                                            println!("  ⚠️  Severe overshoot (Peak={peak_value:.2}) may indicate:");
                                            println!(
                                                "      - P value too high, or mechanical issues"
                                            );
                                            println!(
                                                "      - Check for bent props, loose hardware, or damaged motors"
                                            );
                                            step_warnings[axis_index].push(format!(
                                                "Severe overshoot (Peak={peak_value:.2}): P may be too high, or check for bent props/loose hardware/damaged motors"
                                            ));
                                        }

                                        // Check for unreasonable P:D ratios
                                        let rec_ratio =
                                            recommended_pd_conservative[axis_index].unwrap();
                                        if rec_ratio < crate::constants::MIN_REASONABLE_PD_RATIO {
                                            println!("  ⚠️  Recommended P:D ratio ({rec_ratio:.2}) is very low");
                                            println!(
                                                "      Consider increasing P instead of only adding D"
                                            );
                                            step_warnings[axis_index].push(format!(
                                                "Recommended P:D ratio ({rec_ratio:.2}) is very low — consider increasing P instead of only adding D"
                                            ));
                                        } else if rec_ratio
                                            > crate::constants::MAX_REASONABLE_PD_RATIO
                                        {
                                            println!("  ⚠️  Recommended P:D ratio ({rec_ratio:.2}) is very high");
                                            println!("      Consider decreasing P or checking for overdamped response");
                                            step_warnings[axis_index].push(format!(
                                                "Recommended P:D ratio ({rec_ratio:.2}) is very high — consider decreasing P or checking for overdamped response"
                                            ));
                                        }

                                        let agg =
                                            (assessment == "Significant overshoot").then(|| {
                                                axis_pid.aggressive_recommendation(
                                                    current_pd_ratio,
                                                    dmax_enabled,
                                                )
                                            });
                                        let tiers = axis_pid.d_tier_visibility(
                                            Some((
                                                recommended_d_conservative[axis_index],
                                                recommended_d_min_conservative[axis_index],
                                                recommended_d_max_conservative[axis_index],
                                            )),
                                            recommended_pd_aggressive[axis_index].map(|_| {
                                                (
                                                    recommended_d_aggressive[axis_index],
                                                    recommended_d_min_aggressive[axis_index],
                                                    recommended_d_max_aggressive[axis_index],
                                                )
                                            }),
                                            agg.map(|a| (a.d, a.d_min, a.d_max)),
                                            dmax_enabled,
                                        );

                                        // Show conservative recommendation
                                        if let Some(d_text) = format_d_target(
                                            recommended_d_conservative[axis_index],
                                            recommended_d_min_conservative[axis_index],
                                            recommended_d_max_conservative[axis_index],
                                            dmax_enabled,
                                        )
                                        .filter(|_| tiers.conservative)
                                        {
                                            println!(
                                                "  Recommendation (conservative): P:D={:.2} ({})",
                                                recommended_pd_conservative[axis_index].unwrap(),
                                                d_text
                                            );
                                        }

                                        // Show secondary (moderate) recommendation
                                        if let Some(d_text) = format_d_target(
                                            recommended_d_aggressive[axis_index],
                                            recommended_d_min_aggressive[axis_index],
                                            recommended_d_max_aggressive[axis_index],
                                            dmax_enabled,
                                        )
                                        .filter(|_| tiers.moderate)
                                        {
                                            println!(
                                                "  Recommendation (moderate): P:D={:.2} ({})",
                                                recommended_pd_aggressive[axis_index].unwrap(),
                                                d_text
                                            );
                                        }

                                        // Show tertiary (aggressive) recommendation for significant overshoot only
                                        if let Some(agg) = agg.filter(|_| tiers.aggressive) {
                                            if let Some(d_text) = format_d_target(
                                                agg.d,
                                                agg.d_min,
                                                agg.d_max,
                                                dmax_enabled,
                                            ) {
                                                println!(
                                                    "  Recommendation (aggressive): P:D={:.2} ({})",
                                                    agg.pd_ratio, d_text
                                                );
                                            }
                                        }

                                        if tiers.within_rounding_note {
                                            println!(
                                                "  Recommendation (none): {}",
                                                crate::constants::D_TARGET_WITHIN_ROUNDING_NOTE
                                            );
                                        }
                                    } else if assessment == "Near optimal" {
                                        // Near optimal (1.00–1.02): D−1 hint only — no "none" line,
                                        // since "none" and a concrete suggestion are contradictory.
                                        println!(
                                            "  {}",
                                            axis_pid.near_optimal_recommendation_line(dmax_enabled)
                                        );
                                    } else {
                                        // Optimal zone (1.02–1.08): no adjustment needed
                                        println!(
                                            "  Recommendation (none): No obvious tuning adjustments needed"
                                        );
                                    }
                                } else {
                                    println!(
                                        "  (P value missing - cannot calculate recommendations)"
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        println!();
    }

    // Collect step response analysis into typed report structs
    let mut step_reports: Vec<report::StepAxisReport> = Vec::new();
    {
        let dmax_enabled = pid_metadata.is_dmax_enabled();
        for axis_index in 0..crate::axis_names::ROLL_PITCH_AXIS_COUNT {
            if let (Some(peak_value), Some(current_pd_ratio), Some(assessment)) = (
                peak_values[axis_index],
                current_pd_ratios[axis_index],
                assessments[axis_index],
            ) {
                let conservative =
                    recommended_pd_conservative[axis_index].map(|pd| report::DTermRec {
                        pd_ratio: pd,
                        d: recommended_d_conservative[axis_index],
                        d_min: recommended_d_min_conservative[axis_index],
                        d_max: recommended_d_max_conservative[axis_index],
                    });
                let moderate = recommended_pd_aggressive[axis_index].map(|pd| report::DTermRec {
                    pd_ratio: pd,
                    d: recommended_d_aggressive[axis_index],
                    d_min: recommended_d_min_aggressive[axis_index],
                    d_max: recommended_d_max_aggressive[axis_index],
                });
                // Same gate as console and legend: no stored conservative tier, no aggressive tier.
                let aggressive = if assessment == "Significant overshoot"
                    && recommended_pd_conservative[axis_index].is_some()
                {
                    pid_metadata.get_axis(axis_index).map(|axis| {
                        let agg = axis.aggressive_recommendation(current_pd_ratio, dmax_enabled);
                        report::DTermRec {
                            pd_ratio: agg.pd_ratio,
                            d: agg.d,
                            d_min: agg.d_min,
                            d_max: agg.d_max,
                        }
                    })
                } else {
                    None
                };
                // One shared decision (console and plot legend use the same call): tiers that
                // name the current D are not recommendations.
                let target_of = |r: &report::DTermRec| (r.d, r.d_min, r.d_max);
                let tiers = pid_metadata.get_axis(axis_index).map(|axis| {
                    axis.d_tier_visibility(
                        conservative.as_ref().map(target_of),
                        moderate.as_ref().map(target_of),
                        aggressive.as_ref().map(target_of),
                        dmax_enabled,
                    )
                });
                let (conservative, moderate, aggressive, d_note) = match tiers {
                    Some(t) => (
                        conservative.filter(|_| t.conservative),
                        moderate.filter(|_| t.moderate),
                        aggressive.filter(|_| t.aggressive),
                        t.within_rounding_note
                            .then_some(crate::constants::D_TARGET_WITHIN_ROUNDING_NOTE),
                    ),
                    None => (conservative, moderate, aggressive, None),
                };
                step_reports.push(report::StepAxisReport {
                    axis_name: crate::axis_names::AXIS_NAMES[axis_index],
                    peak_value,
                    assessment,
                    current_pd_ratio,
                    conservative,
                    moderate,
                    aggressive,
                    d_note,
                    near_optimal_hint: if assessment == "Near optimal" {
                        pid_metadata
                            .get_axis(axis_index)
                            .and_then(|axis| axis.near_optimal_d_hint(dmax_enabled))
                    } else {
                        None
                    },
                    setpoint_authority_name: setpoint_authority_names[axis_index],
                    setpoint_authority_mean: setpoint_authority_means[axis_index],
                    warnings: std::mem::take(&mut step_warnings[axis_index]),
                });
            }
        }
    }

    // Optimal P Estimation Analysis (if enabled)
    // Store results for both console output and PNG overlay
    let mut optimal_p_analyses: [Option<
        crate::data_analysis::optimal_p_estimation::OptimalPAnalysis,
    >; crate::axis_names::AXIS_COUNT] = std::array::from_fn(|_| None);
    let mut optimal_p_skip_reasons: [Option<String>; crate::axis_names::AXIS_COUNT] =
        std::array::from_fn(|_| None);

    if analysis_opts.estimate_optimal_p {
        if let Some(sr) = sample_rate {
            let group_or_file = if aircraft_profile.file_count > 1 {
                "group"
            } else {
                "file"
            };
            println!("\n--- Optimal P (Experimental, log-derived) ---");
            println!(
                "Td target: physics-derived from throttle-punch events in log {group_or_file}."
            );
            println!();

            for axis_index in 0..crate::axis_names::ROLL_PITCH_AXIS_COUNT {
                // Only Roll (0) and Pitch (1) - Yaw excluded by ROLL_PITCH_AXIS_COUNT
                let axis_name = crate::axis_names::AXIS_NAMES[axis_index];

                if let Some((response_time, valid_stacked_responses, _valid_window_max_setpoints)) =
                    &step_response_calculation_results[axis_index]
                {
                    if valid_stacked_responses.shape()[0] > 0 && !response_time.is_empty() {
                        // Collect individual Td samples from each valid response window
                        let mut td_samples_ms: Vec<f64> = Vec::new();

                        for window_idx in 0..valid_stacked_responses.shape()[0] {
                            let response = valid_stacked_responses.row(window_idx);
                            let response_f64: Vec<f64> =
                                response.iter().map(|&x| x as f64).collect();
                            let response_arr = Array1::from_vec(response_f64);

                            if let Some(td_seconds) =
                                calc_step_response::calculate_delay_time(&response_arr, sr)
                            {
                                td_samples_ms.push(
                                    td_seconds
                                        * crate::constants::OPTIMAL_P_SECONDS_TO_MS_MULTIPLIER,
                                );
                            }
                        }

                        if td_samples_ms.is_empty() {
                            println!("  No valid Td measurements for {axis_name}. Skipping optimal P analysis.");
                            optimal_p_skip_reasons[axis_index] =
                                Some("No valid Td measurements".to_string());
                            continue;
                        }

                        // Get current P gain
                        let current_p = if axis_index == 0 {
                            pid_metadata.roll.p
                        } else {
                            pid_metadata.pitch.p
                        };

                        // Get current D gain
                        let current_d = if axis_index == 0 {
                            pid_metadata.roll.d
                        } else {
                            pid_metadata.pitch.d
                        };

                        if let Some(p_gain) = current_p {
                            // Calculate HF noise energy from D-term data if available
                            let hf_energy_ratio: Option<f64> = {
                                // Collect D-term data for this axis from the log
                                let d_term_data: Vec<f32> = all_log_data
                                    .iter()
                                    .filter_map(|row| row.d_term[axis_index].map(|v| v as f32))
                                    .collect();

                                // Only analyze if we have sufficient D-term data and sample rate
                                if !d_term_data.is_empty()
                                    && d_term_data.len()
                                        >= crate::constants::OPTIMAL_P_MIN_DTERM_SAMPLES
                                {
                                    crate::data_analysis::spectral_analysis::calculate_hf_energy_ratio(
                                        &d_term_data,
                                        sr,
                                        crate::constants::DTERM_HF_CUTOFF_HZ,
                                    )
                                } else {
                                    None
                                }
                            };

                            // Compute physics-derived Td target for this axis
                            // using the group's torque-inertia profile and current P gain.
                            let physics_td = aircraft_profile.axes[axis_index].td_target_ms(p_gain);

                            if physics_td.is_none() {
                                let events = aircraft_profile.axes[axis_index].event_count;
                                if events < crate::constants::TORQUE_PROFILER_MIN_EVENTS {
                                    let msg = format!(
                                        "SKIPPED: insufficient throttle dynamics ({} events, need >={})",
                                        events, crate::constants::TORQUE_PROFILER_MIN_EVENTS
                                    );
                                    println!("  {}: {}.", axis_name, msg);
                                    println!("    Provide logs with more throttle variation or fly deliberate punch sequences.");
                                    optimal_p_skip_reasons[axis_index] = Some(msg);
                                } else {
                                    let msg =
                                        "SKIPPED: could not compute Td target from profiling data"
                                            .to_string();
                                    println!("  {}: {}.", axis_name, msg);
                                    optimal_p_skip_reasons[axis_index] = Some(msg);
                                }
                                continue;
                            }

                            // Perform optimal P analysis
                            match crate::data_analysis::optimal_p_estimation::OptimalPAnalysis::analyze(
                            &td_samples_ms,
                            p_gain,
                            current_d,
                            hf_energy_ratio,
                            recommended_pd_conservative[axis_index],
                            physics_td,
                        ) {
                                Ok(mut analysis) => {
                                    analysis.source_events =
                                        aircraft_profile.axes[axis_index].event_count;
                                    analysis.source_files = aircraft_profile.axes[axis_index].file_count;
                                    analysis.source_spread =
                                        aircraft_profile.axes[axis_index].ratio_spread_fraction;
                                    analysis.analysed_seconds = match (first_time, last_time) {
                                        (Some(first), Some(last)) => {
                                            Some((last - first - EXCLUDE_START_S - EXCLUDE_END_S).max(0.0))
                                        }
                                        _ => None,
                                    };
                                    // Print console output
                                    let d_range = pid_metadata
                                        .get_axis(axis_index)
                                        .and_then(|ax| {
                                            ax.d_range_for_display(pid_metadata.is_dmax_enabled())
                                        });
                                    println!("{}", analysis.format_console_output(axis_name, d_range));
                                    // Store for PNG overlay (move instead of clone)
                                    optimal_p_analyses[axis_index] = Some(analysis);
                                }
                                Err(e) => {
                                    // Log the error for user visibility
                                    eprintln!("⚠️  {}", e);
                                    optimal_p_skip_reasons[axis_index] = Some(e.to_string());
                                }
                            }
                        } else {
                            let msg = "SKIPPED: P gain not available".to_string();
                            println!("  {axis_name}: {msg}");
                            optimal_p_skip_reasons[axis_index] = Some(msg);
                        }
                    }
                }
            }
            println!();
        }
    }

    let optimal_p_for_report = optimal_p_analyses.clone();
    let optimal_p_skip_for_report = optimal_p_skip_reasons.clone();

    // Create RAII guard BEFORE changing directory if needed
    let _cwd_guard = if let Some(output_dir) = output_dir {
        // Create guard to save current directory BEFORE changing it
        let guard = CwdGuard::new()?;
        // Ensure output directory exists
        std::fs::create_dir_all(output_dir)?;
        // Change to output directory for plot generation
        env::set_current_dir(output_dir)?;
        Some(guard)
    } else {
        None
    };
    // CWD will be automatically restored when _cwd_guard goes out of scope

    // A colliding root name across two input logs in the same --output-dir must not let this
    // log's report link a PNG a previous log's run left on disk (see push_if_written below).
    plot_framework::reset_written_this_run();

    // Create PID context for centralized PID metadata and related parameters
    let pid_context = PidContext::new(sample_rate, pid_metadata, root_name_string.clone());

    if plot_config.step_response {
        // Group related parameters into structs for cleaner API
        use crate::plot_functions::plot_step_response::{
            ConservativeRecommendations, CurrentPeakAndRatios, ModerateRecommendations,
            OptimalPConfig, PdRecommendations, PlotDisplayConfig,
        };

        let current = CurrentPeakAndRatios {
            peak_values,
            pd_ratios: current_pd_ratios,
            assessments,
        };

        let conservative = ConservativeRecommendations(PdRecommendations {
            pd_ratios: recommended_pd_conservative,
            d_values: recommended_d_conservative,
            d_min_values: recommended_d_min_conservative,
            d_max_values: recommended_d_max_conservative,
        });

        let moderate = ModerateRecommendations(PdRecommendations {
            pd_ratios: recommended_pd_aggressive,
            d_values: recommended_d_aggressive,
            d_min_values: recommended_d_min_aggressive,
            d_max_values: recommended_d_max_aggressive,
        });

        let display = PlotDisplayConfig {
            has_nonzero_f_term: has_nonzero_f_term_data,
            setpoint_threshold: analysis_opts.setpoint_threshold,
            show_legend: analysis_opts.show_legend,
        };

        let optimal_p = OptimalPConfig {
            analyses: optimal_p_analyses,
            skip_reasons: optimal_p_skip_reasons,
        };

        plot_step_response(
            &step_response_calculation_results,
            &root_name_string,
            sample_rate,
            &pid_context.pid_metadata,
            &current,
            &conservative,
            &moderate,
            &display,
            &optimal_p,
        )?;
    }

    if plot_config.pidsum_error_setpoint {
        plot_pidsum_error_setpoint(&all_log_data, &root_name_string)?;
    }

    if plot_config.setpoint_vs_gyro {
        plot_setpoint_vs_gyro(&all_log_data, &root_name_string, sample_rate)?;
    }

    if plot_config.setpoint_derivative {
        plot_setpoint_derivative(&all_log_data, &root_name_string, sample_rate)?;
    }

    // Get debug mode name if available
    let debug_mode_label = if using_debug_fallback {
        header_metadata
            .iter()
            .find(|(key, _)| key.eq_ignore_ascii_case("debug_mode"))
            .and_then(|(_, value)| value.parse::<u32>().ok())
            .and_then(|debug_value| {
                header_metadata
                    .iter()
                    .find(|(key, _)| key.eq_ignore_ascii_case("Firmware revision"))
                    .and_then(|(_, fw_revision)| {
                        crate::debug_mode_lookup::lookup_debug_mode(fw_revision, debug_value)
                    })
            })
    } else {
        None
    };

    if plot_config.gyro_vs_unfilt {
        plot_gyro_vs_unfilt(
            &all_log_data,
            &root_name_string,
            sample_rate,
            using_debug_fallback,
            debug_mode_label,
        )?;
    }

    let gyro_analysis = if plot_config.gyro_spectrums {
        Some(plot_gyro_spectrums(
            &all_log_data,
            &root_name_string,
            sample_rate,
            Some(&header_metadata),
            analysis_opts.show_butterworth,
            using_debug_fallback,
            debug_mode_label,
        )?)
    } else {
        None
    };

    if plot_config.d_term_psd {
        plot_d_term_psd(
            &all_log_data,
            &root_name_string,
            sample_rate,
            Some(&header_metadata),
            analysis_opts.debug_mode,
            using_debug_fallback,
            debug_mode_label,
        )?;
    }

    let dterm_results = if plot_config.d_term_spectrums {
        plot_d_term_spectrums(
            &all_log_data,
            &root_name_string,
            sample_rate,
            Some(&header_metadata),
            analysis_opts.show_butterworth,
            using_debug_fallback,
            debug_mode_label,
        )?
    } else {
        vec![]
    };

    let motor_results = if plot_config.motor_spectrums {
        plot_motor_spectrums(
            &all_log_data,
            &root_name_string,
            sample_rate,
            Some(&header_metadata),
            &motor_channels,
        )?
    } else if plot_config.motor_erpm {
        // Oscillation detection alone (no plot) — keeps the Fallback-tier overlap caveat and
        // the Motor Oscillation report section available under --desync without also writing
        // the Motor Spectrums PNG, which --desync's "only the eRPM plot" contract excludes.
        detect_motor_oscillations(&all_log_data, sample_rate, &motor_channels)
    } else {
        vec![]
    };

    let motor_desync_results = if plot_config.motor_spectrums || plot_config.motor_erpm {
        // Baseline always comes from the full untrimmed log; report_window (when a trim is
        // active) only restricts which flagged events get reported (IT #182).
        let desync_source = desync_full_log_data.as_deref().unwrap_or(&all_log_data);
        detect_motor_desync(desync_source, desync_report_window, &motor_channels)
    } else {
        vec![]
    };

    for (motor_ch, count) in fallback_oscillation_overlaps(&motor_desync_results, &motor_results) {
        println!(
            "  ⚠️  {} Fallback desync event(s) ({count} overlapping) coincides with a Motor Oscillation detection — see Fallback table for exact times",
            motor_label(motor_ch)
        );
    }

    if plot_config.motor_erpm {
        plot_motor_erpm(
            &all_log_data,
            &root_name_string,
            &motor_desync_results,
            &motor_channels,
        )?;
    }

    if plot_config.psd {
        plot_psd(
            &all_log_data,
            &root_name_string,
            sample_rate,
            using_debug_fallback,
            debug_mode_label,
        )?;
    }

    let bode_results = if plot_config.bode {
        eprintln!();
        eprintln!("⚠️  Bode plots are designed for controlled test flights with system-identification inputs.");
        eprintln!(
            "    For normal flight log analysis, use spectrum plots (default behavior) instead."
        );
        eprintln!();
        plot_bode_analysis(
            &all_log_data,
            &root_name_string,
            sample_rate,
            analysis_opts.debug_mode,
        )?
    } else {
        vec![]
    };

    if plot_config.psd_db_heatmap {
        plot_psd_db_heatmap(
            &all_log_data,
            &root_name_string,
            sample_rate,
            using_debug_fallback,
            debug_mode_label,
        )?;
    }

    let rpm_filter = filter_response::extract_rpm_filter_config(Some(&header_metadata));

    if plot_config.throttle_freq_heatmap {
        plot_throttle_freq_heatmap(
            &all_log_data,
            &root_name_string,
            sample_rate,
            rpm_filter.as_ref(),
        )?;
    }

    if plot_config.d_term_heatmap {
        plot_d_term_heatmap(
            &all_log_data,
            &root_name_string,
            sample_rate,
            using_debug_fallback,
            debug_mode_label,
            rpm_filter.as_ref(),
        )?;
    }

    if plot_config.pid_activity {
        plot_pid_activity(&all_log_data, &root_name_string, Some(&header_metadata))?;
    }

    let rc_command_steps = if plot_config.rc_command_activity {
        plot_rc_command_activity(&all_log_data, &root_name_string)?
    } else {
        vec![]
    };

    // Report-only statistics, not a plot — always computed regardless of --core/--extended/
    // --step/--bode/--desync, same as Metadata and PID Tuning.
    let stick_distribution_results =
        analyze_stick_distribution(&all_log_data, Some(&header_metadata));

    // --- Dynamic notch activity (debug_mode FFT_FREQ only) ---
    let dynamic_notch_activity = if plot_config.dynamic_notch_activity {
        let header_value = |key: &str| {
            header_metadata
                .iter()
                .find(|(k, _)| k.eq_ignore_ascii_case(key))
                .map(|(_, v)| v.as_str())
        };
        let layout = header_value("debug_mode")
            .and_then(|v| v.trim().parse::<u32>().ok())
            .and_then(|mode| {
                crate::debug_mode_lookup::fft_freq_layout(
                    header_value("Firmware revision").unwrap_or(""),
                    mode,
                )
            });
        match layout {
            None => {
                println!("  {SKIP_NOTE_NOT_FFT_FREQ}");
                None
            }
            Some(layout) => {
                let range_hz = filter_response::extract_dynamic_notch_range(Some(&header_metadata))
                    .map(|c| (c.min_hz, c.max_hz));
                match analyze_dynamic_notch_activity(
                    &all_log_data,
                    &header_metadata,
                    layout,
                    range_hz,
                ) {
                    None => {
                        println!("  {SKIP_NOTE_NO_CENTRES}");
                        None
                    }
                    Some(activity) => {
                        println!("\n--- Dynamic Notch Activity ---");
                        for line in dynamic_notch_console_lines(&activity) {
                            println!("{line}");
                        }
                        plot_dynamic_notch_activity(&activity, &root_name_string)?;
                        Some(activity)
                    }
                }
            }
        }
    } else {
        None
    };

    // --- Filter configuration (from header metadata, independent of CSV data) ---
    let filter_config = Some(filter_response::parse_filter_config(&header_metadata));
    let dynamic_notch = filter_response::extract_dynamic_notch_range(Some(&header_metadata));
    let rpm_motor_frequencies = rpm_filter
        .as_ref()
        .and_then(|c| filter_response::rpm_motor_frequencies(&all_log_data, c, &motor_channels));
    if let Some(ref rpm) = rpm_filter {
        for (label, text) in
            filter_response::rpm_motor_frequency_lines(rpm, rpm_motor_frequencies.as_ref())
        {
            println!("RPM Filter {label}: {text}");
        }
    }

    // --- Collect generated PNG filenames ---
    // Only link files this run actually wrote: a plot type being enabled doesn't mean its PNG
    // was written — plot_framework.rs skips writing when every axis is data-unavailable — and
    // Path::exists() can't tell such a skip from a stale PNG an earlier run with a colliding
    // root name left on disk. skipped_plots records the human-readable label for each enabled
    // plot type whose file wasn't produced, so the report can note it (see push_if_written below).
    let mut png_links: Vec<String> = Vec::new();
    let mut skipped_plots: Vec<String> = Vec::new();
    let push_if_written =
        |links: &mut Vec<String>, skipped: &mut Vec<String>, label: &str, filename: String| {
            if plot_framework::was_written_this_run(&filename) {
                links.push(filename);
            } else {
                skipped.push(label.to_string());
            }
        };

    if plot_config.step_response {
        // Step response filename includes duration and optional dps suffix, so look it up by
        // prefix among this run's writes rather than a fixed name.
        let prefix = format!("{root_name_string}_Step_Response_stacked_plot_");
        let matches = plot_framework::written_this_run_with_prefix(&prefix);
        if matches.is_empty() {
            skipped_plots.push("Step Response".to_string());
        } else {
            png_links.extend(matches);
        }
    }
    if plot_config.pidsum_error_setpoint {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "PIDsum/PIDerror/Setpoint",
            format!("{root_name_string}_PIDsum_PIDerror_Setpoint_stacked.png"),
        );
    }
    if plot_config.setpoint_vs_gyro {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Setpoint/Gyro",
            format!("{root_name_string}_SetpointVsGyro_stacked.png"),
        );
    }
    if plot_config.setpoint_derivative {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Setpoint Derivative",
            format!("{root_name_string}_SetpointDerivative_stacked.png"),
        );
    }
    if plot_config.gyro_vs_unfilt {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Gyro/UnfiltGyro",
            format!("{root_name_string}_GyroVsUnfilt_stacked.png"),
        );
    }
    if plot_config.gyro_spectrums {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Gyro Spectrums",
            format!("{root_name_string}_Gyro_Spectrums_comparative.png"),
        );
    }
    if plot_config.d_term_psd {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "D-term PSD",
            format!("{root_name_string}_D_Term_PSD_comparative.png"),
        );
    }
    if plot_config.d_term_spectrums {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "D-term Spectrums",
            format!("{root_name_string}_D_Term_Spectrums_comparative.png"),
        );
    }
    if plot_config.motor_spectrums {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Motor Spectrums",
            format!("{root_name_string}_Motor_Spectrums_stacked.png"),
        );
    }
    if plot_config.motor_erpm {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Motor vs eRPM",
            format!("{root_name_string}_Motor_vs_eRPM_stacked.png"),
        );
    }
    if plot_config.psd {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Gyro PSD",
            format!("{root_name_string}_Gyro_PSD_comparative.png"),
        );
    }
    if plot_config.psd_db_heatmap {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Gyro PSD Spectrogram",
            format!("{root_name_string}_Gyro_PSD_Spectrogram_comparative.png"),
        );
    }
    if plot_config.throttle_freq_heatmap {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Throttle-Frequency Heatmap",
            format!("{root_name_string}_Throttle_Freq_Heatmap_comparative.png"),
        );
    }
    if plot_config.d_term_heatmap {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "D-Term Throttle-Frequency Heatmap",
            format!("{root_name_string}_D_Term_Heatmap_comparative.png"),
        );
    }
    if plot_config.bode {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Bode Analysis",
            format!("{root_name_string}_Bode_Analysis.png"),
        );
    }
    if plot_config.pid_activity {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "P, I, D Activity",
            format!("{root_name_string}_PID_Activity_stacked.png"),
        );
    }
    if plot_config.dynamic_notch_activity {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "Dynamic Notch Activity",
            format!("{root_name_string}_Dynamic_Notch_Activity.png"),
        );
    }
    if plot_config.rc_command_activity {
        push_if_written(
            &mut png_links,
            &mut skipped_plots,
            "RC Command Activity",
            format!("{root_name_string}_RC_Command_Activity_stacked.png"),
        );
    }
    // --- Markdown Report ---
    // Must run after all plots so png_links is complete.
    let report_filename = format!("{root_name_string}_report.md");
    let report_path = std::path::Path::new(&report_filename);
    println!("\n--- Generating Report: {report_filename} ---");
    let flight_report = report::FlightReport {
        root_name: root_name_string.clone(),
        sample_rate,
        trim_window,
        header_metadata,
        pd_ratios: pd_ratios_for_report,
        pid_labels: pid_labels_for_report,
        d_ranges: d_ranges_for_report,
        step_reports,
        optimal_p: optimal_p_for_report,
        optimal_p_skip: optimal_p_skip_for_report,
        gyro_analysis,
        dterm_results,
        bode_results,
        motor_results,
        motor_desync_results,
        rc_command_steps,
        stick_distribution_results,
        dynamic_notch_activity,
        png_links,
        skipped_plots,
        filter_config,
        dynamic_notch,
        rpm_filter,
        rpm_motor_frequencies,
        debug_fallback: using_debug_fallback,
        debug_mode_name: debug_mode_label,
    };
    report::generate_markdown_report(&flight_report, report_path)
        .map_err(|e| format!("Report generation failed: {e}"))?;
    println!("  [OK] Report written.");
    println!();

    // CWD restoration happens automatically when _cwd_guard goes out of scope

    println!("--- Finished processing file: {input_file_str} ---");
    Ok(())
}

/// Result of converting the raw command line to UTF-8 strings.
struct ConvertedArgs {
    /// Arguments that are valid Unicode, in order. Index 0 is the program name.
    args: Vec<String>,
    /// Lossy display form of every argument that is not valid Unicode.
    invalid: Vec<String>,
    /// True when an invalid argument is the value of an option, so the option cannot be honored.
    invalid_option_value: bool,
}

/// Splits the raw command line into valid-Unicode arguments and a list of invalid ones.
/// Invalid arguments are dropped so the remaining inputs can still be processed.
fn convert_os_args<I: IntoIterator<Item = OsString>>(os_args: I) -> ConvertedArgs {
    let mut converted = ConvertedArgs {
        args: Vec::new(),
        invalid: Vec::new(),
        invalid_option_value: false,
    };
    let mut prev_takes_value = false;
    for (idx, os_arg) in os_args.into_iter().enumerate() {
        match os_arg.into_string() {
            Ok(arg) => {
                // A token the parser consumes as an option value never starts another option.
                prev_takes_value = idx > 0
                    && !prev_takes_value
                    && crate::constants::VALUE_TAKING_OPTIONS.contains(&arg.as_str());
                converted.args.push(arg);
            }
            Err(bad) if idx == 0 => converted.args.push(bad.to_string_lossy().into_owned()),
            Err(bad) => {
                converted.invalid_option_value |= prev_takes_value;
                prev_takes_value = false;
                converted.invalid.push(bad.to_string_lossy().into_owned());
            }
        }
    }
    converted
}

fn main() -> Result<(), Box<dyn Error>> {
    // Print version at start of every execution. No trailing blank line here — every
    // first-file transition (plain CSV or .bbl export) already prints its own leading blank,
    // so this would otherwise stack into two blank lines before the very first file only.
    println!("{} {}", env!("CARGO_PKG_NAME"), get_version_string());

    // --- Argument Parsing ---
    let converted = convert_os_args(env::args_os());
    for bad in &converted.invalid {
        eprintln!("Error: argument is not valid Unicode and was skipped: {bad}");
    }
    if converted.invalid_option_value {
        eprintln!("Error: an option value is not valid Unicode.");
        std::process::exit(1);
    }
    if !converted.invalid.is_empty() {
        INPUT_DISCOVERY_FAILED.store(true, Ordering::Relaxed);
    }
    let args = converted.args;
    let program_name = args
        .first()
        .map(String::as_str)
        .unwrap_or(env!("CARGO_PKG_NAME"));

    if args.len() < 2 {
        print_usage_and_exit(program_name);
    }

    let mut input_paths: Vec<String> = Vec::new();
    let mut setpoint_threshold_override: Option<f64> = None;
    let mut dps_flag_present = false;
    let mut output_dir: Option<String> = None; // None = not specified (use source folder), Some(dir) = --output-dir with value
    let mut debug_mode = false;
    let mut show_butterworth = false;
    let mut core_requested = false;
    let mut extended_requested = false;
    let mut step_requested = false;
    let mut bode_requested = false;
    let mut desync_requested = false;
    let mut recursive = false;
    let mut bbl_force_export = false;
    let mut keep_bbl_csv = false;
    let mut estimate_optimal_p = false;
    let mut trim_start: Option<f64> = None;
    let mut trim_end: Option<f64> = None;
    let mut trim_start_str: Option<String> = None;
    let mut trim_end_str: Option<String> = None;

    let mut version_flag_set = false;

    let mut i = 1;
    while i < args.len() {
        let arg = &args[i];
        if arg == "--help" || arg == "-h" {
            print_usage_and_exit(program_name);
        } else if arg == "--version" || arg == "-V" {
            version_flag_set = true;
        } else if arg == "--recursive" || arg == "-R" {
            recursive = true;
        } else if arg == "--force-export" || arg == "-F" || arg == "--force" {
            // --force is an undocumented alias, kept for convenience.
            bbl_force_export = true;
        } else if arg == "--keep" || arg == "-K" {
            keep_bbl_csv = true;
        } else if arg == "--dps" {
            if dps_flag_present {
                eprintln!("Error: --dps argument specified more than once.");
                print_usage_and_exit(program_name);
            }
            if i + 1 >= args.len() {
                eprintln!("Error: --dps requires a numeric value (deg/s threshold).");
                print_usage_and_exit(program_name);
            }
            dps_flag_present = true;
            match args[i + 1].parse::<f64>() {
                Ok(val) => {
                    if val <= 0.0 {
                        eprintln!("Error: --dps threshold must be > 0: {val}");
                        print_usage_and_exit(program_name);
                    }
                    setpoint_threshold_override = Some(val);
                    i += 1;
                }
                Err(_) => {
                    eprintln!("Error: Invalid numeric value for --dps: {}", args[i + 1]);
                    print_usage_and_exit(program_name);
                }
            }
        } else if arg == "--output-dir" || arg == "-O" {
            if output_dir.is_some() {
                eprintln!("Error: --output-dir/-O argument specified more than once.");
                print_usage_and_exit(program_name);
            }
            if i + 1 >= args.len() {
                eprintln!("Error: --output-dir/-O requires a directory path.");
                print_usage_and_exit(program_name);
            } else {
                output_dir = Some(args[i + 1].clone());
                i += 1;
            }
        } else if arg == "--debug" {
            debug_mode = true;
        } else if arg == "--butterworth" {
            show_butterworth = true;
        } else if arg == "--core" {
            core_requested = true;
        } else if arg == "--extended" {
            extended_requested = true;
        } else if arg == "--step" {
            step_requested = true;
        } else if arg == "--bode" {
            bode_requested = true;
        } else if arg == "--desync" {
            desync_requested = true;
        } else if arg == "--estimate-optimal-p" {
            estimate_optimal_p = true;
        } else if arg == "--start" {
            parse_trim_flag(
                "--start",
                &mut trim_start,
                &mut trim_start_str,
                &args,
                &mut i,
                program_name,
            );
        } else if arg == "--end" {
            parse_trim_flag(
                "--end",
                &mut trim_end,
                &mut trim_end_str,
                &args,
                &mut i,
                program_name,
            );
        } else if arg.starts_with("--") {
            eprintln!("Error: Unknown option '{arg}'");
            print_usage_and_exit(program_name);
        } else {
            input_paths.push(arg.clone());
        }
        i += 1;
    }

    if core_requested && extended_requested {
        eprintln!("Error: --core and --extended are mutually exclusive.");
        print_usage_and_exit(program_name);
    }

    if let (Some(start), Some(end)) = (trim_start, trim_end) {
        if start >= end {
            eprintln!("Error: --start ({start:.3}s) must be less than --end ({end:.3}s).");
            print_usage_and_exit(program_name);
        }
    }

    // Derive plot configuration from flags
    let plot_config = if extended_requested {
        let mut cfg = PlotConfig::all();
        if bode_requested {
            cfg.bode = true;
        }
        cfg
    } else if step_requested || bode_requested || desync_requested {
        let mut cfg = PlotConfig::none();
        if step_requested {
            cfg.step_response = true;
        }
        if bode_requested {
            cfg.bode = true;
        }
        if desync_requested {
            cfg.motor_erpm = true;
        }
        cfg
    } else {
        PlotConfig::default()
    };

    // Show debug information when the runtime --debug flag is present
    if debug_mode {
        println!(
            "DEBUG: extended={}, step={}, bode={}, desync={}, plot_config={:?}",
            extended_requested, step_requested, bode_requested, desync_requested, plot_config
        );
    }

    // Exit if only --version flag was set
    if version_flag_set {
        if INPUT_DISCOVERY_FAILED.load(Ordering::Relaxed) {
            std::process::exit(1);
        }
        return Ok(());
    }

    if input_paths.is_empty() {
        eprintln!("Error: At least one input file or directory is required.");
        print_usage_and_exit(program_name);
    }

    // The same source named twice would export and process one log twice.
    let mut seen_inputs: HashSet<PathBuf> = HashSet::new();
    input_paths.retain(|p| {
        let path = Path::new(p);
        let first = seen_inputs.insert(path.canonicalize().unwrap_or_else(|_| path.to_path_buf()));
        if !first {
            eprintln!("Note: Skipping {p}: input already listed");
        }
        first
    });

    // Expand input paths (files and directories) to a list of CSV files
    // Only scanned under --keep: scratch/tempdir mode (the default) is always collision-free
    // per file, so this walk would be pure overhead for the common case.
    let colliding_bbl_stems = if keep_bbl_csv {
        find_colliding_bbl_stems(&input_paths, recursive)
    } else {
        HashSet::new()
    };
    let expanded_bbls = RefCell::new(HashSet::new());
    let bbl_opts = BblExpansionOptions {
        force_export: bbl_force_export,
        keep: keep_bbl_csv,
        keep_base_dir: output_dir.as_deref().map(Path::new),
        // --estimate-optimal-p's aircraft-grouping/profiling phase needs every flight's real
        // file materialized before any of them can be processed (see the main loop below) — the
        // default path defers .bbl expansion instead, so files are read-and-processed one at a
        // time.
        eager: estimate_optimal_p,
        colliding_stems: &colliding_bbl_stems,
        expanded_bbls: &expanded_bbls,
    };
    let (input_files, skipped_subdirs, bbl_origin_dirs, bbl_scratch_dirs) =
        expand_input_paths(&input_paths, recursive, bbl_opts, debug_mode);
    let input_files = drop_repeated_inputs(input_files);

    // Print summary of skipped subdirectories when not using recursive mode
    if !recursive && skipped_subdirs > 0 {
        let plural = if skipped_subdirs == 1 {
            "subdirectory"
        } else {
            "subdirectories"
        };
        print_discovery_skip_warning(&format!(
            "Note: Skipped {skipped_subdirs} {plural} (use --recursive to include subdirectories)"
        ));
    }

    if input_files.is_empty() {
        let failed = INPUT_DISCOVERY_FAILED.load(Ordering::Relaxed)
            || FLIGHT_EXPORT_FAILED.load(Ordering::Relaxed);
        if FLIGHT_FILTERED.load(Ordering::Relaxed) && !failed {
            println!("No flights left to process: all were skipped by the low-value filter.");
            return Ok(());
        }
        eprintln!("Error: No CSV files found in the specified input paths.");
        std::process::exit(1);
    }

    let setpoint_threshold: f64;
    let show_legend: bool;

    if dps_flag_present {
        setpoint_threshold = setpoint_threshold_override.unwrap_or(DEFAULT_SETPOINT_THRESHOLD);
        show_legend = true;
    } else {
        setpoint_threshold = DEFAULT_SETPOINT_THRESHOLD;
        show_legend = false;
    }

    // Output names are claimed per output folder: an input holding the same bytes as an earlier
    // one is the same log and is dropped (before profiling, so it counts once); a different log
    // with the same file name gets a numeric suffix. BBL placeholders claim when expanded.
    // Create `-O` before claiming names so its canonical path is the same for every claim
    // (process_file creates it anyway).
    if let Some(dir) = output_dir.as_deref() {
        if let Err(e) = fs::create_dir_all(dir) {
            eprintln!("⚠️  Cannot create output directory {dir}: {e}");
        }
    }
    let out_dir_of = |f: &str| -> PathBuf {
        match output_dir.as_deref() {
            Some(dir) => PathBuf::from(dir),
            None => effective_source_dir(f, &bbl_origin_dirs)
                .map(Path::to_path_buf)
                .unwrap_or_else(|| PathBuf::from(".")),
        }
    };
    let mut claims = OutputClaims::default();
    let mut name_suffix: HashMap<String, u32> = HashMap::new();
    let input_files: Vec<String> = input_files
        .into_iter()
        .filter(|f| {
            let is_bbl = Path::new(f)
                .extension()
                .is_some_and(|e| is_bbl_extension(&e.to_string_lossy()));
            if is_bbl {
                return true;
            }
            match claims.claim(&out_dir_of(f), &input_stem(f), Path::new(f)) {
                NameClaim::Free => true,
                NameClaim::Duplicate(first) => {
                    print_discovery_skip_warning(&format!(
                        "Note: Skipping {f}: same content as {}",
                        first.display()
                    ));
                    false
                }
                NameClaim::Suffixed(n) => {
                    name_suffix.insert(f.clone(), n);
                    true
                }
            }
        })
        .collect();

    // Construct AnalysisOptions once before the loop; cloned per file at the process_file call
    // site below (not Copy — carries the raw --start/--end argument text as owned Strings).
    let analysis_opts = AnalysisOptions {
        setpoint_threshold,
        show_legend,
        debug_mode,
        show_butterworth,
        estimate_optimal_p,
        trim_start,
        trim_end,
        trim_start_str,
        trim_end_str,
    };

    // Group input files by aircraft key for two-phase processing.
    // Phase 1 (profiling) aggregates throttle-punch events across all logs for each group.
    // Phase 2 (processing) runs the standard per-file analysis with the group's Td target.
    let grouped_files =
        group_files_by_aircraft(&input_files, debug_mode, analysis_opts.estimate_optimal_p);

    let mut overall_success = true;
    // Canonical paths already analyzed this run: a deferred BBL's export can be the same file as a
    // plain CSV input (for example both name the kept export in the -O folder).
    let mut processed_paths: HashSet<PathBuf> = HashSet::new();
    let mut first_visit = |file: &str| {
        let path = Path::new(file);
        processed_paths.insert(path.canonicalize().unwrap_or_else(|_| path.to_path_buf()))
    };
    for (craft_key, group_files) in &grouped_files {
        // Phase 1: torque-inertia profiling across all files in the group.
        // Reuses each file's parse result in Phase 2 below instead of re-parsing.
        let (aircraft_profile, parsed_cache) = if analysis_opts.estimate_optimal_p {
            println!(
                "\n--- Torque-Inertia Profiling: '{}' ({} file(s)) ---",
                craft_key,
                group_files.len()
            );
            let (profile, cache) = profile_aircraft_group(group_files, debug_mode);
            print!("{}", profile.summary());
            (profile, cache)
        } else {
            (AircraftProfile::default(), Vec::new())
        };

        // Phase 2: process each file in the group. parsed_cache (when non-empty) is
        // ordered identically to group_files, so a plain iterator pairs them up.
        let mut parsed_cache_iter = parsed_cache.into_iter();
        for input_file_str in group_files {
            // A deferred (non-eager) .bbl entry is still its own raw, unexpanded path at this
            // point — decode+export it now, immediately before processing, instead of during
            // input discovery. This is what keeps a multi-.bbl run reading-and-processing one
            // file at a time: the previous file is fully done (report written) before this one's
            // decode even starts. Never reached when bbl_opts.eager is true (--estimate-optimal-p)
            // — expand_one_bbl_file already replaced every .bbl entry with real scratch CSV paths
            // during discovery in that mode.
            let is_deferred_bbl = !bbl_opts.eager
                && Path::new(input_file_str)
                    .extension()
                    .is_some_and(|ext| is_bbl_extension(&ext.to_string_lossy()));
            if is_deferred_bbl {
                let bbl_path = Path::new(input_file_str);
                match expand_bbl_to_scratch_csvs(
                    bbl_path,
                    bbl_opts.force_export,
                    bbl_opts.keep,
                    bbl_opts.keep_base_dir,
                    bbl_opts.colliding_stems,
                    debug_mode,
                ) {
                    Ok((flights, scratch_guard)) => {
                        // Same normalized lookup the eager path uses (falls through to
                        // bbl_path.parent() since this placeholder was never inserted into
                        // bbl_origin_dirs) — a bare relative input like "flight.bbl" must get
                        // "." here, not an empty path, or downstream directory use breaks.
                        let origin_dir = effective_source_dir(input_file_str, &bbl_origin_dirs);
                        for (flight_csv_path, _origin_dir) in &flights {
                            if !first_visit(flight_csv_path) {
                                eprintln!(
                                    "Note: Skipping {flight_csv_path}: already analyzed this run"
                                );
                                continue;
                            }
                            let actual_output_dir = match &output_dir {
                                None => origin_dir,
                                Some(dir) => Some(Path::new(dir)),
                            };
                            let name_suffix = match claims.claim(
                                actual_output_dir.unwrap_or(Path::new(".")),
                                &input_stem(flight_csv_path),
                                Path::new(flight_csv_path),
                            ) {
                                NameClaim::Free => None,
                                NameClaim::Duplicate(first) => {
                                    eprintln!(
                                        "Note: Skipping {flight_csv_path}: same content as {}",
                                        first.display()
                                    );
                                    continue;
                                }
                                NameClaim::Suffixed(n) => Some(n),
                            };
                            if let Err(e) = process_file(
                                flight_csv_path,
                                name_suffix,
                                actual_output_dir,
                                plot_config,
                                analysis_opts.clone(),
                                &aircraft_profile,
                                None,
                            ) {
                                eprintln!("Error: Processing {flight_csv_path}: {e}");
                                overall_success = false;
                            }
                        }
                        // Drops the exclusively-owned temp directory now (None under --keep).
                        drop(scratch_guard);
                    }
                    Err(err) => {
                        eprintln!("⚠️  Skipping BBL file {input_file_str}: {err}");
                        overall_success = false;
                    }
                }
                continue;
            }

            let naming_source_dir = effective_source_dir(input_file_str, &bbl_origin_dirs);
            let actual_output_dir = match &output_dir {
                None => naming_source_dir,
                Some(dir) => Some(Path::new(dir)),
            };
            let name_suffix = name_suffix.get(input_file_str.as_str()).copied();
            let pre_parsed = parsed_cache_iter.next();
            if !first_visit(input_file_str) {
                eprintln!("Note: Skipping {input_file_str}: already analyzed this run");
                continue;
            }

            // Restores the file-to-file blank line process_file itself no longer prints — this
            // branch (plain .csv input, or an already-expanded eager .bbl file) has no preceding
            // "--- Exporting ... ---" line of its own to lean on.
            print_block_separator();
            if let Err(e) = process_file(
                input_file_str,
                name_suffix,
                actual_output_dir,
                plot_config,
                analysis_opts.clone(),
                &aircraft_profile,
                pre_parsed,
            ) {
                eprintln!("Error: Processing {input_file_str}: {e}");
                overall_success = false;
            }
        }
    }

    // Scratch CSVs are only used to feed the parser above; drop their exclusively-owned temp
    // directories now, regardless of outcome. bbl_scratch_dirs is already empty under --keep
    // (expand_bbl_to_scratch_csvs never records a guard to hold in that mode), so this never
    // touches --keep output either way.
    drop(bbl_scratch_dirs);

    let overall_success = overall_success
        && !INPUT_DISCOVERY_FAILED.load(Ordering::Relaxed)
        && !FLIGHT_EXPORT_FAILED.load(Ordering::Relaxed);
    if overall_success {
        println!(
            "
All files processed successfully."
        );
        Ok(())
    } else {
        eprintln!(
            "
Some files could not be processed successfully."
        );
        Err("one or more files could not be processed".into())
    }
}

#[cfg(test)]
mod aircraft_grouping_tests {
    use super::*;

    /// Writes a synthetic log CSV with an embedded header block, followed by one data row,
    /// inside a unique temp subdirectory. `cargo test` runs tests concurrently by default, so
    /// two tests writing/removing the same OS temp-dir path race non-deterministically; a
    /// unique subdirectory (rather than a filename suffix) keeps the exact filename callers
    /// ask for, since `extract_aircraft_key`'s date-pattern parsing is sensitive to it.
    /// `header_lines` are raw `key,value` lines emitted before the CSV data-header row.
    fn write_synthetic_log(file_name: &str, header_lines: &[&str]) -> PathBuf {
        static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let unique_id = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir =
            std::env::temp_dir().join(format!("bbcsvr_test_{}_{unique_id}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("failed to create synthetic test log dir");
        let path = dir.join(file_name);
        let mut contents = String::new();
        for line in header_lines {
            contents.push_str(line);
            contents.push('\n');
        }
        contents.push_str("time (us),axisP[0],gyroADC[0]\n0,0,0\n");
        std::fs::write(&path, contents).expect("failed to write synthetic test log");
        path
    }

    /// Removes a synthetic log and the unique temp subdirectory `write_synthetic_log` created
    /// for it.
    fn cleanup_synthetic_log(path: &Path) {
        if let Some(dir) = path.parent() {
            std::fs::remove_dir_all(dir).ok();
        }
    }

    #[test]
    fn header_craft_name_overrides_generic_filename_key() {
        let path = write_synthetic_log("bbcsvr_test_craft_override.csv", &["Craft name,MyQuad"]);
        let key = aircraft_group_key(&path, false, true);
        cleanup_synthetic_log(&path);
        assert_eq!(key, "craft:MyQuad");
    }

    #[test]
    fn header_lookup_is_skipped_when_disabled() {
        let path = write_synthetic_log("bbcsvr_test_craft_disabled.csv", &["Craft name,MyQuad"]);
        let key = aircraft_group_key(&path, false, false);
        let expected = extract_aircraft_key(&path);
        cleanup_synthetic_log(&path);
        assert_eq!(key, expected);
        assert!(!key.starts_with("craft:"));
    }

    #[test]
    fn missing_craft_name_header_falls_back_to_filename_key() {
        let path = write_synthetic_log(
            "bbcsvr_test_no_craft_header.csv",
            &["Firmware revision,4.5.0"],
        );
        let key = aircraft_group_key(&path, false, true);
        let expected = extract_aircraft_key(&path);
        cleanup_synthetic_log(&path);
        assert_eq!(key, expected);
        assert!(!key.starts_with("craft:"));
    }

    #[test]
    fn no_header_metadata_at_all_falls_back_to_filename_key() {
        let path = write_synthetic_log("bbcsvr_test_no_header_at_all.csv", &[]);
        let key = aircraft_group_key(&path, false, true);
        let expected = extract_aircraft_key(&path);
        cleanup_synthetic_log(&path);
        assert_eq!(key, expected);
    }

    #[test]
    fn whitespace_only_craft_name_is_treated_as_absent() {
        let path = write_synthetic_log("bbcsvr_test_blank_craft_name.csv", &["Craft name,   "]);
        let key = aircraft_group_key(&path, false, true);
        let expected = extract_aircraft_key(&path);
        cleanup_synthetic_log(&path);
        assert_eq!(key, expected);
        assert!(!key.starts_with("craft:"));
    }

    /// A blank `Craft name` line ahead of a real one (e.g. a stray or malformed duplicate
    /// header) must not shadow the later, valid entry — the first match by key alone would
    /// return `None` and lose real craft-identity data that was present in the file.
    #[test]
    fn blank_craft_name_entry_does_not_shadow_a_later_valid_one() {
        let path = write_synthetic_log(
            "bbcsvr_test_duplicate_craft_name.csv",
            &["Craft name,", "Craft name,MyQuad"],
        );
        let key = aircraft_group_key(&path, false, true);
        cleanup_synthetic_log(&path);
        assert_eq!(key, "craft:MyQuad");
    }

    /// Two different aircraft exported with an identical generic filename pattern (no craft
    /// suffix after the timestamp, e.g. an MSC-mode export) used to collapse into one
    /// `extract_aircraft_key` group. A distinct header `Craft name` on each file must now keep
    /// them in separate groups.
    #[test]
    fn distinct_craft_names_split_groups_despite_identical_generic_filename_key() {
        let path_a = write_synthetic_log(
            "BTFL_BLACKBOX_LOG_20250101_120000.csv",
            &["Craft name,QuadA"],
        );
        let path_b = write_synthetic_log(
            "BTFL_BLACKBOX_LOG_20250101_120001.csv",
            &["Craft name,QuadB"],
        );

        // Both files collapse to the same bare filename-derived key (no craft suffix present).
        assert_eq!(extract_aircraft_key(&path_a), extract_aircraft_key(&path_b));

        let key_a = aircraft_group_key(&path_a, false, true);
        let key_b = aircraft_group_key(&path_b, false, true);
        cleanup_synthetic_log(&path_a);
        cleanup_synthetic_log(&path_b);

        assert_ne!(key_a, key_b);
        assert_eq!(key_a, "craft:QuadA");
        assert_eq!(key_b, "craft:QuadB");
    }

    /// Documents a known, accepted limitation (not a bug to fix): when neither file carries a
    /// usable header `Craft name` AND both filenames collapse to the identical generic key,
    /// there is no remaining signal to distinguish two different physical aircraft — they
    /// still merge into one group. `craft:`-namespacing only prevents a header-sourced key
    /// from coincidentally colliding with a filename-derived one; it cannot invent an identity
    /// signal where none of the inputs provide one.
    #[test]
    fn two_generic_filenames_with_no_craft_name_still_merge() {
        let path_a = write_synthetic_log("BTFL_BLACKBOX_LOG_20250101_120000.csv", &[]);
        let path_b = write_synthetic_log("BTFL_BLACKBOX_LOG_20250101_120001.csv", &[]);

        let key_a = aircraft_group_key(&path_a, false, true);
        let key_b = aircraft_group_key(&path_b, false, true);
        cleanup_synthetic_log(&path_a);
        cleanup_synthetic_log(&path_b);

        assert_eq!(key_a, key_b);
        assert!(!key_a.starts_with("craft:"));
    }
}

#[cfg(test)]
mod bbl_input_expansion_tests {
    use super::*;

    /// Writes an empty/garbage file with the given extension into a unique temp subdirectory,
    /// returning its path. Mirrors `aircraft_grouping_tests::write_synthetic_log`'s pattern for
    /// avoiding cross-test filename collisions under concurrent `cargo test` execution.
    fn write_garbage_file(file_name: &str) -> PathBuf {
        static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let unique_id = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "bbcsvr_bbl_expand_test_{}_{unique_id}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).expect("failed to create test dir");
        let path = dir.join(file_name);
        std::fs::write(&path, b"not a real blackbox log").expect("failed to write test file");
        path
    }

    fn cleanup(path: &Path) {
        if let Some(dir) = path.parent() {
            std::fs::remove_dir_all(dir).ok();
        }
    }

    /// A `.bbl`/`.BBL` extension (either case) must be dispatched to BBL expansion, not treated
    /// as an unsupported file — verified indirectly via `expand_one_bbl_file`'s error path, since
    /// hand-crafting valid binary BBL frame data is impractical in a unit test (real decoding is
    /// covered by the live smoke test against actual flight logs, not by synthetic fixtures).
    #[test]
    fn bbl_extension_is_case_insensitively_dispatched() {
        for file_name in ["flight.bbl", "flight.BBL", "flight.Bbl"] {
            let path = write_garbage_file(file_name);
            let mut csv_files = Vec::new();
            let mut bbl_origin_dirs = HashMap::new();
            let mut scratch_dirs = Vec::new();
            let empty_collisions = HashSet::new();
            let bbl_opts = BblExpansionOptions {
                force_export: false,
                keep: false,
                keep_base_dir: None,
                eager: true,
                colliding_stems: &empty_collisions,
                expanded_bbls: &RefCell::new(HashSet::new()),
            };

            expand_one_bbl_file(
                &path,
                bbl_opts,
                false,
                &mut csv_files,
                &mut bbl_origin_dirs,
                &mut scratch_dirs,
            );

            // Garbage content fails to parse, so no scratch CSV is produced — the assertion here
            // is that dispatch happened at all (extension matched), not that parsing succeeded.
            assert!(
                csv_files.is_empty(),
                "garbage BBL content must not produce a scratch CSV for {file_name}"
            );
            cleanup(&path);
        }
    }

    /// `eager: false` (the default, non-`--estimate-optimal-p` path) must not decode/export at
    /// all during discovery — the raw `.bbl` path is pushed unchanged as a placeholder, and
    /// `bbl_origin_dirs`/`scratch_dirs` stay untouched (nothing to clean up yet; the main
    /// per-file loop expands it lazily, immediately before processing).
    #[test]
    fn deferred_bbl_expansion_pushes_raw_path_unchanged() {
        let path = write_garbage_file("flight.bbl");
        let mut csv_files = Vec::new();
        let mut bbl_origin_dirs = HashMap::new();
        let mut scratch_dirs = Vec::new();
        let empty_collisions = HashSet::new();
        let bbl_opts = BblExpansionOptions {
            force_export: false,
            keep: false,
            keep_base_dir: None,
            eager: false,
            colliding_stems: &empty_collisions,
            expanded_bbls: &RefCell::new(HashSet::new()),
        };

        expand_one_bbl_file(
            &path,
            bbl_opts,
            false,
            &mut csv_files,
            &mut bbl_origin_dirs,
            &mut scratch_dirs,
        );

        assert_eq!(csv_files, vec![path.to_string_lossy().to_string()]);
        assert!(bbl_origin_dirs.is_empty());
        assert!(scratch_dirs.is_empty());
        cleanup(&path);
    }

    /// `.bfl`/`.BFL` (either case) is a synonym for `.bbl`/`.BBL` and must be dispatched to BBL
    /// expansion by `expand_input_paths` the same way, not skipped as an unsupported file. Uses
    /// the deferred (`eager: false`) path so dispatch is verified by the raw path being pushed
    /// unchanged, without needing valid binary BBL frame data.
    #[test]
    fn bfl_extension_is_accepted_alongside_bbl() {
        for file_name in ["flight.bfl", "flight.BFL", "flight.Bfl"] {
            let path = write_garbage_file(file_name);
            let empty_collisions = HashSet::new();
            let bbl_opts = BblExpansionOptions {
                force_export: false,
                keep: false,
                keep_base_dir: None,
                eager: false,
                colliding_stems: &empty_collisions,
                expanded_bbls: &RefCell::new(HashSet::new()),
            };
            let (csv_files, _skipped_subdirs, bbl_origin_dirs, scratch_dirs) = expand_input_paths(
                &[path.to_string_lossy().to_string()],
                false,
                bbl_opts,
                false,
            );

            assert_eq!(
                csv_files,
                vec![path.to_string_lossy().to_string()],
                "{file_name} must be dispatched as a deferred BBL placeholder, not skipped"
            );
            assert!(bbl_origin_dirs.is_empty());
            assert!(scratch_dirs.is_empty());
            cleanup(&path);
        }
    }

    /// An input file with neither a `.csv` nor `.bbl` extension is skipped without affecting
    /// other inputs in the same batch.
    #[test]
    fn unsupported_extension_is_skipped_not_fatal() {
        let path = write_garbage_file("flight.txt");
        let empty_collisions = HashSet::new();
        let bbl_opts = BblExpansionOptions {
            force_export: false,
            keep: false,
            keep_base_dir: None,
            eager: true,
            colliding_stems: &empty_collisions,
            expanded_bbls: &RefCell::new(HashSet::new()),
        };
        let (csv_files, _skipped_subdirs, bbl_origin_dirs, _scratch_dirs) = expand_input_paths(
            &[path.to_string_lossy().to_string()],
            false,
            bbl_opts,
            false,
        );

        assert!(csv_files.is_empty());
        assert!(bbl_origin_dirs.is_empty());
        cleanup(&path);
    }
}

#[cfg(test)]
mod arg_conversion_tests {
    use super::*;

    #[cfg(unix)]
    fn invalid_os(bytes: &[u8]) -> OsString {
        use std::os::unix::ffi::OsStringExt;
        OsString::from_vec(bytes.to_vec())
    }

    #[test]
    fn convert_os_args_all_valid() {
        let c = convert_os_args(["prog", "a.csv", "--dps", "500"].map(OsString::from));
        assert_eq!(c.args, ["prog", "a.csv", "--dps", "500"]);
        assert!(c.invalid.is_empty());
        assert!(!c.invalid_option_value);
    }

    #[cfg(unix)]
    #[test]
    fn convert_os_args_drops_invalid_input_and_keeps_others() {
        let c = convert_os_args(vec![
            OsString::from("prog"),
            invalid_os(b"bad\xff.csv"),
            OsString::from("good.csv"),
        ]);
        assert_eq!(c.args, ["prog", "good.csv"]);
        assert_eq!(c.invalid.len(), 1);
        assert!(c.invalid[0].starts_with("bad"));
        assert!(!c.invalid_option_value);
    }

    #[cfg(unix)]
    #[test]
    fn convert_os_args_flags_invalid_option_value() {
        for opt in ["--dps", "--output-dir", "-O", "--start", "--end"] {
            let c = convert_os_args(vec![
                OsString::from("prog"),
                OsString::from(opt),
                invalid_os(b"\xff"),
            ]);
            assert!(c.invalid_option_value, "{opt}");
        }
        // A value flag that is not directly before the bad argument does not count.
        let c = convert_os_args(vec![
            OsString::from("prog"),
            OsString::from("--dps"),
            OsString::from("500"),
            invalid_os(b"\xff"),
        ]);
        assert!(!c.invalid_option_value);
    }

    #[cfg(unix)]
    #[test]
    fn convert_os_args_option_value_is_not_an_option() {
        // `--start` is consumed as the --output-dir value, so the bad argument is an input.
        let c = convert_os_args(vec![
            OsString::from("prog"),
            OsString::from("--output-dir"),
            OsString::from("--start"),
            invalid_os(b"\xff"),
            OsString::from("good.csv"),
        ]);
        assert!(!c.invalid_option_value);
        assert_eq!(c.args, ["prog", "--output-dir", "--start", "good.csv"]);
        assert_eq!(c.invalid.len(), 1);
    }

    #[cfg(unix)]
    #[test]
    fn convert_os_args_invalid_program_name_is_lossy() {
        let c = convert_os_args(vec![invalid_os(b"pr\xffog"), OsString::from("a.csv")]);
        assert_eq!(c.args.len(), 2);
        assert!(c.invalid.is_empty());
    }
}

#[cfg(test)]
mod output_name_tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        static COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let id = COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("bbcsvr-{tag}-{}-{id}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("failed to create test dir");
        dir
    }

    fn write(dir: &Path, name: &str, bytes: &[u8]) -> PathBuf {
        let p = dir.join(name);
        std::fs::write(&p, bytes).unwrap();
        p
    }

    #[test]
    fn identical_files_with_the_same_name_are_one_log() {
        let (a, b) = (temp_dir("claim-a"), temp_dir("claim-b"));
        let (fa, fb) = (write(&a, "x.csv", b"same"), write(&b, "x.csv", b"same"));
        let mut claims = OutputClaims::default();
        let out = Path::new("out");
        assert_eq!(claims.claim(out, "x", &fa), NameClaim::Free);
        assert_eq!(claims.claim(out, "x", &fb), NameClaim::Duplicate(fa));
        std::fs::remove_dir_all(&a).ok();
        std::fs::remove_dir_all(&b).ok();
    }

    #[test]
    fn different_logs_with_the_same_name_get_numeric_suffixes_never_a_folder_prefix() {
        let d = temp_dir("claim-diff");
        let (f1, f2, f3) = (
            write(&d, "1.csv", b"one"),
            write(&d, "2.csv", b"two"),
            write(&d, "3.csv", b"three"),
        );
        let mut claims = OutputClaims::default();
        let out = Path::new("out");
        assert_eq!(claims.claim(out, "LOG", &f1), NameClaim::Free);
        assert_eq!(claims.claim(out, "log", &f2), NameClaim::Suffixed(2));
        assert_eq!(claims.claim(out, "LOG", &f3), NameClaim::Suffixed(3));
        // Claiming the same file again returns its earlier result.
        assert_eq!(claims.claim(out, "LOG", &f2), NameClaim::Suffixed(2));
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn claiming_the_same_file_twice_gives_the_same_result() {
        // A BBL's reused export is the same path as an already-claimed kept CSV input.
        let d = temp_dir("claim-same");
        let (f1, f2) = (write(&d, "a.csv", b"one"), write(&d, "b.csv", b"two"));
        let mut claims = OutputClaims::default();
        let out = Path::new("out");
        assert_eq!(claims.claim(out, "x", &f1), NameClaim::Free);
        assert_eq!(claims.claim(out, "x", &f2), NameClaim::Suffixed(2));
        assert_eq!(claims.claim(out, "x", &f1), NameClaim::Free);
        assert_eq!(claims.claim(out, "x", &f2), NameClaim::Suffixed(2));
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn identical_bytes_under_different_names_are_one_log() {
        let d = temp_dir("claim-names");
        let (f1, f2, f3) = (
            write(&d, "a.csv", b"same flight"),
            write(&d, "b.csv", b"same flight"),
            write(&d, "c.csv", b"other flight"),
        );
        let mut claims = OutputClaims::default();
        let out = Path::new("out");
        assert_eq!(claims.claim(out, "a", &f1), NameClaim::Free);
        assert_eq!(claims.claim(out, "b", &f2), NameClaim::Duplicate(f1));
        assert_eq!(claims.claim(out, "c", &f3), NameClaim::Free);
        // The same bytes in another output folder are not a clash there.
        assert_eq!(claims.claim(Path::new("o2"), "b", &f2), NameClaim::Free);
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn the_same_name_in_different_output_folders_does_not_clash() {
        let d = temp_dir("claim-dirs");
        let (f1, f2) = (write(&d, "1.csv", b"one"), write(&d, "2.csv", b"two"));
        let mut claims = OutputClaims::default();
        assert_eq!(claims.claim(Path::new("a"), "x", &f1), NameClaim::Free);
        assert_eq!(claims.claim(Path::new("b"), "x", &f2), NameClaim::Free);
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn identical_csvs_with_different_sidecars_are_different_logs() {
        let (a, b) = (temp_dir("side-a"), temp_dir("side-b"));
        let (fa, fb) = (write(&a, "x.csv", b"data"), write(&b, "x.csv", b"data"));
        assert!(files_identical(&fa, &fb), "no sidecars: equal");
        write(&a, "x.headers.csv", b"pid=1");
        assert!(!files_identical(&fa, &fb), "one sidecar: different");
        assert!(!files_identical(&fb, &fa), "either order");
        write(&b, "x.headers.csv", b"pid=2");
        assert!(
            !files_identical(&fa, &fb),
            "conflicting sidecars: different"
        );
        write(&b, "x.headers.csv", b"pid=1");
        assert!(files_identical(&fa, &fb), "same sidecars: equal");
        std::fs::remove_dir_all(&a).ok();
        std::fs::remove_dir_all(&b).ok();
    }

    #[test]
    fn files_identical_checks_length_and_every_byte() {
        let d = temp_dir("ident");
        let big = vec![7u8; FILE_COMPARE_CHUNK_BYTES * 2 + 5];
        let mut other = big.clone();
        *other.last_mut().unwrap() = 8;
        let (a, b, c) = (
            write(&d, "a", &big),
            write(&d, "b", &big),
            write(&d, "c", &other),
        );
        assert!(files_identical(&a, &b));
        assert!(!files_identical(&a, &c));
        assert!(!files_identical(&a, &d.join("missing")));
        std::fs::remove_dir_all(&d).ok();
    }

    #[test]
    fn a_repeated_bbl_is_claimed_once() {
        let seen = RefCell::new(HashSet::new());
        let p = Path::new("d/LOG.BBL");
        assert!(claim_bbl_expansion(&seen, p));
        assert!(!claim_bbl_expansion(&seen, p));
        assert!(claim_bbl_expansion(&seen, Path::new("d/OTHER.BBL")));
    }

    #[test]
    fn repeated_paths_are_dropped_but_name_alike_csvs_are_kept() {
        let files = vec![
            "d/LOG.BBL".to_string(),
            "d/LOG.01.csv".to_string(),
            "d/LOG.csv".to_string(),
            "d/LOG.01.csv".to_string(),
        ];
        let kept = drop_repeated_inputs(files);
        assert_eq!(kept, vec!["d/LOG.BBL", "d/LOG.01.csv", "d/LOG.csv"]);
    }

    #[test]
    fn a_bbl_reached_twice_is_not_a_stem_collision() {
        let dir = temp_dir("prescan");
        let sub = dir.join("sub");
        std::fs::create_dir_all(&sub).expect("failed to create test dir");
        std::fs::write(dir.join("LOG.BBL"), b"a").unwrap();
        let file = dir.join("LOG.BBL").to_string_lossy().into_owned();
        let folder = dir.to_string_lossy().into_owned();

        let once = find_colliding_bbl_stems(&[file.clone(), folder.clone()], false);
        assert!(once.is_empty(), "same file named twice is one BBL");

        std::fs::write(sub.join("LOG.bbl"), b"b").unwrap();
        let two = find_colliding_bbl_stems(&[file, folder], true);
        assert_eq!(two, HashSet::from(["log".to_string()]));
        std::fs::remove_dir_all(&dir).ok();
    }
}

#[cfg(test)]
mod usage_tests {
    use super::usage_text;

    // Spec: the README usage block holds the `--help` text verbatim. Only the binary name
    // differs (README shows ./blackbox_analyzer).
    #[test]
    fn readme_usage_block_matches_help_text() {
        let readme = include_str!("../README.md");
        let usage = readme
            .find("### Usage")
            .expect("README has a Usage section");
        let start = readme[usage..]
            .find("```shell\n")
            .expect("usage code block")
            + usage
            + 9;
        let end = readme[start..].find("\n```").expect("usage block end") + start;
        let block = readme[start..end].trim_end_matches('\n');
        let help = usage_text("./blackbox_analyzer");
        assert_eq!(
            block,
            help.trim_end_matches('\n'),
            "README usage block differs from --help; update README.md to match"
        );
    }
}
