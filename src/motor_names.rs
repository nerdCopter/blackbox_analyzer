// src/motor_names.rs
/// Centralized motor naming utilities.
///
/// Motor columns are identified by the channel number in the CSV header (`motor[N]`), not by
/// their position among the motor columns present. The two differ whenever the header set has
/// a gap or does not start at 0 (e.g. `motor[0]`, `motor[2]`). Position is only for indexing
/// per-motor arrays; every label shown to the user comes from the functions here.
///
/// Channel number for the motor at `position` (the index into `LogRowData::motors`).
/// `motor_channels` is the parser's header-derived list, sorted ascending and aligned with
/// `LogRowData::motors`. An empty or short list (data not built from a CSV header) yields the
/// position itself, which is the identity mapping for contiguous-from-0 channels.
pub fn motor_channel(motor_channels: &[usize], position: usize) -> usize {
    motor_channels.get(position).copied().unwrap_or(position)
}

/// Label for a motor channel number, used in every plot title, legend, console line and
/// report line that names a motor.
pub fn motor_label(channel: usize) -> String {
    format!("Motor {channel}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn label_uses_channel_number() {
        assert_eq!(motor_label(0), "Motor 0");
        assert_eq!(motor_label(7), "Motor 7");
    }

    #[test]
    fn contiguous_from_zero_matches_position() {
        let ch = [0, 1, 2, 3];
        for p in 0..4 {
            assert_eq!(motor_channel(&ch, p), p);
        }
    }

    #[test]
    fn gapped_set_labels_by_channel_number() {
        // Header set motor[0], motor[2]: second column is channel 2, not 1.
        let ch = [0, 2];
        assert_eq!(motor_label(motor_channel(&ch, 0)), "Motor 0");
        assert_eq!(motor_label(motor_channel(&ch, 1)), "Motor 2");
    }

    #[test]
    fn set_not_starting_at_zero() {
        let ch = [1, 2, 3];
        assert_eq!(motor_label(motor_channel(&ch, 0)), "Motor 1");
    }

    #[test]
    fn out_of_range_position_does_not_panic() {
        assert_eq!(motor_channel(&[], 5), 5);
        assert_eq!(motor_channel(&[0, 2], 9), 9);
    }
}
