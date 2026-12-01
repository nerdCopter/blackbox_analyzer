// src/version_info.rs - Version banner shared by every output that shows the version.

use crate::constants::{VERGEN_PLACEHOLDER, VERSION_UNKNOWN_FIELD};

/// A git field is unknown when it is absent or holds the vergen placeholder.
fn git_field(value: Option<&str>) -> &str {
    match value {
        Some(v) if v != VERGEN_PLACEHOLDER => v,
        _ => VERSION_UNKNOWN_FIELD,
    }
}

/// Formats `<name> <crate version> (<git sha> <commit date>)`.
/// A missing git field, or one holding the vergen placeholder (build without git metadata),
/// becomes `VERSION_UNKNOWN_FIELD`.
pub fn format_version(
    name: &str,
    crate_version: &str,
    git_sha: Option<&str>,
    commit_date: Option<&str>,
) -> String {
    let sha = git_field(git_sha);
    let date = git_field(commit_date);
    format!("{name} {crate_version} ({sha} {date})")
}

/// Version banner of this build.
pub fn version_banner() -> String {
    format_version(
        env!("CARGO_PKG_NAME"),
        env!("CARGO_PKG_VERSION"),
        option_env!("VERGEN_GIT_SHA"),
        option_env!("VERGEN_GIT_COMMIT_DATE"),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn full_metadata_shows_name_version_sha_and_date() {
        assert_eq!(
            format_version(
                "blackbox_analyzer",
                "0.2.1",
                Some("abc1234"),
                Some("2026-12-01")
            ),
            "blackbox_analyzer 0.2.1 (abc1234 2026-12-01)"
        );
    }

    #[test]
    fn missing_git_metadata_keeps_the_crate_version() {
        assert_eq!(
            format_version("blackbox_analyzer", "0.2.1", None, None),
            "blackbox_analyzer 0.2.1 (unknown unknown)"
        );
    }

    #[test]
    fn one_missing_field_is_replaced_alone() {
        assert_eq!(
            format_version("blackbox_analyzer", "0.2.1", Some("abc1234"), None),
            "blackbox_analyzer 0.2.1 (abc1234 unknown)"
        );
    }

    #[test]
    fn vergen_placeholder_is_shown_as_unknown() {
        assert_eq!(
            format_version(
                "blackbox_analyzer",
                "0.2.1",
                Some("VERGEN_IDEMPOTENT_OUTPUT"),
                Some("VERGEN_IDEMPOTENT_OUTPUT")
            ),
            "blackbox_analyzer 0.2.1 (unknown unknown)"
        );
    }

    #[test]
    fn placeholder_in_one_field_leaves_the_other() {
        assert_eq!(
            format_version(
                "blackbox_analyzer",
                "0.2.1",
                Some("abc1234"),
                Some("VERGEN_IDEMPOTENT_OUTPUT")
            ),
            "blackbox_analyzer 0.2.1 (abc1234 unknown)"
        );
    }

    #[test]
    fn banner_starts_with_package_name_and_crate_version() {
        let expected = format!("{} {} (", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        assert!(
            version_banner().starts_with(&expected),
            "{}",
            version_banner()
        );
    }
}
