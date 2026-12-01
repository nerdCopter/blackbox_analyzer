//! `--version` prints the package name, the crate version and the git metadata.

use std::process::Command;

fn version_stdout() -> String {
    let out = Command::new(env!("CARGO_BIN_EXE_blackbox_analyzer"))
        .arg("--version")
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    String::from_utf8(out.stdout).unwrap()
}

#[test]
fn version_line_carries_crate_version_and_git_metadata() {
    let stdout = version_stdout();
    let line = stdout.lines().next().unwrap();
    let prefix = format!("{} {} (", env!("CARGO_PKG_NAME"), env!("CARGO_PKG_VERSION"));
    assert!(line.starts_with(&prefix), "{line}");
    assert!(line.ends_with(')'), "{line}");
    let inner = &line[prefix.len()..line.len() - 1];
    assert_eq!(
        inner.split(' ').count(),
        2,
        "expected '<sha> <date>': {line}"
    );
}
