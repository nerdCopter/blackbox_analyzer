// src/version_info.rs - Version banner shared by every output that shows the version.

use crate::constants::VERSION_UNKNOWN_FIELD;

/// Formats `<name> <crate version> (<git sha> <commit date>)`.
/// A missing git field (build without git metadata) becomes `VERSION_UNKNOWN_FIELD`.
pub fn format_version(
    name: &str,
    crate_version: &str,
    git_sha: Option<&str>,
    commit_date: Option<&str>,
) -> String {
    let sha = git_sha.unwrap_or(VERSION_UNKNOWN_FIELD);
    let date = commit_date.unwrap_or(VERSION_UNKNOWN_FIELD);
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
    fn banner_starts_with_package_name_and_crate_version() {
        let expected = format!("{} {} (", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
        assert!(
            version_banner().starts_with(&expected),
            "{}",
            version_banner()
        );
    }
}
