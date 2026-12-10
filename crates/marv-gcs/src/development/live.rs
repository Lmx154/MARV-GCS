use std::time::Duration;

use gcs_mavlink::services::messages::{MessageEntry, MessageStore};

pub const STALE_AFTER: Duration = Duration::from_secs(1);
pub const QUATERNION_MESSAGE: &str = "ATTITUDE_QUATERNION";
pub const POSITION_MESSAGE: &str = "LOCAL_POSITION_NED";
pub const STATUS_MESSAGE: &str = "ESTIMATOR_STATUS";

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Seen<T> {
    pub value: T,
    pub age: Duration,
    pub rate_hz: f32,
}

impl<T> Seen<T> {
    pub fn fresh(&self) -> bool {
        self.age <= STALE_AFTER
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attitude {
    pub attitude_quat: Option<[f64; 4]>,
    pub rates_rads: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Position {
    pub north_m: Option<f64>,
    pub east_m: Option<f64>,
    pub down_m: Option<f64>,
    pub north_mps: Option<f64>,
    pub east_mps: Option<f64>,
    pub down_mps: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Status {
    pub attitude: bool,
    pub velocity_horizontal: bool,
    pub velocity_vertical: bool,
    pub position_horizontal: bool,
    pub position_vertical: bool,
    pub horizontal_accuracy_m: Option<f64>,
    pub vertical_accuracy_m: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Validity {
    pub tilt: Option<bool>,
    pub rates: Option<bool>,
    pub heading: Option<bool>,
    pub velocity_ne: Option<bool>,
    pub velocity_d: Option<bool>,
    pub position_ne: Option<bool>,
    pub position_d: Option<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Estimate {
    pub attitude: Option<Seen<Attitude>>,
    pub position: Option<Seen<Position>>,
    pub status: Option<Seen<Status>>,
}

fn finite(value: Option<f64>) -> Option<f64> {
    value.filter(|v| v.is_finite())
}

fn all_finite<const N: usize>(entry: &MessageEntry, names: [&str; N]) -> Option<[f64; N]> {
    let mut values = [0.0; N];
    for (slot, name) in values.iter_mut().zip(names) {
        *slot = finite(entry.number_meas(name))?;
    }
    Some(values)
}

fn seen<T>(entry: &MessageEntry, now: Duration, value: T) -> Seen<T> {
    Seen {
        value,
        age: now.saturating_sub(entry.last_seen),
        rate_hz: entry.rate_hz,
    }
}

fn flag_set(entry: &MessageEntry, name: &str) -> bool {
    entry
        .text("flags")
        .is_some_and(|text| text.split('|').any(|word| word.trim() == name))
}

pub fn read(store: &MessageStore, now: Duration) -> Estimate {
    Estimate {
        attitude: store.entry(QUATERNION_MESSAGE, 0).map(|entry| {
            let value = Attitude {
                attitude_quat: all_finite(entry, ["q1", "q2", "q3", "q4"]),
                rates_rads: all_finite(entry, ["rollspeed", "pitchspeed", "yawspeed"]),
            };
            seen(entry, now, value)
        }),
        position: store.entry(POSITION_MESSAGE, 0).map(|entry| {
            let number = |name: &str| finite(entry.number_meas(name));
            let value = Position {
                north_m: number("x"),
                east_m: number("y"),
                down_m: number("z"),
                north_mps: number("vx"),
                east_mps: number("vy"),
                down_mps: number("vz"),
            };
            seen(entry, now, value)
        }),
        status: store.entry(STATUS_MESSAGE, 0).map(|entry| {
            let value = Status {
                attitude: flag_set(entry, "ESTIMATOR_ATTITUDE"),
                velocity_horizontal: flag_set(entry, "ESTIMATOR_VELOCITY_HORIZ"),
                velocity_vertical: flag_set(entry, "ESTIMATOR_VELOCITY_VERT"),
                position_horizontal: flag_set(entry, "ESTIMATOR_POS_HORIZ_REL"),
                position_vertical: flag_set(entry, "ESTIMATOR_POS_VERT_ABS"),
                horizontal_accuracy_m: finite(entry.number_meas("pos_horiz_accuracy")),
                vertical_accuracy_m: finite(entry.number_meas("pos_vert_accuracy")),
            };
            seen(entry, now, value)
        }),
    }
}

impl Estimate {
    pub fn any_received(&self) -> bool {
        self.attitude.is_some() || self.position.is_some() || self.status.is_some()
    }

    pub fn any_fresh(&self) -> bool {
        self.attitude.is_some_and(|s| s.fresh())
            || self.position.is_some_and(|s| s.fresh())
            || self.status.is_some_and(|s| s.fresh())
    }

    pub fn validity(&self) -> Validity {
        let attitude = self.attitude.filter(Seen::fresh).map(|s| s.value);
        let position = self.position.filter(Seen::fresh).map(|s| s.value);
        let status = self.status.filter(Seen::fresh).map(|s| s.value);
        Validity {
            tilt: attitude.map(|a| a.attitude_quat.is_some()),
            rates: attitude.map(|a| a.rates_rads.is_some()),
            heading: status.map(|s| s.attitude),
            velocity_ne: position.map(|p| p.north_mps.is_some() && p.east_mps.is_some()),
            velocity_d: position.map(|p| p.down_mps.is_some()),
            position_ne: position.map(|p| p.north_m.is_some() && p.east_m.is_some()),
            position_d: position.map(|p| p.down_m.is_some()),
        }
    }

    pub fn heading_valid(&self) -> bool {
        self.validity().heading == Some(true)
    }

    pub fn tilt_quat(&self) -> Option<[f64; 4]> {
        self.attitude
            .filter(Seen::fresh)
            .and_then(|s| s.value.attitude_quat)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Euler {
    pub roll_rad: f64,
    pub pitch_rad: f64,
    pub yaw_rad: f64,
}

pub fn euler(attitude_quat: [f64; 4]) -> Option<Euler> {
    let norm = attitude_quat.iter().map(|q| q * q).sum::<f64>().sqrt();
    if !norm.is_finite() || norm < 1e-9 {
        return None;
    }
    let [w, x, y, z] = attitude_quat.map(|q| q / norm);
    Some(Euler {
        roll_rad: (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y)),
        pitch_rad: (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin(),
        yaw_rad: (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)),
    })
}

pub fn modes(validity: &Validity) -> Vec<&'static str> {
    let tilt = validity.tilt == Some(true);
    let height = tilt && validity.position_d == Some(true) && validity.velocity_d == Some(true);
    let position = height
        && validity.heading == Some(true)
        && validity.velocity_ne == Some(true)
        && validity.position_ne == Some(true);
    let mut modes = Vec::new();
    if tilt {
        modes.push("Angle");
    }
    if height {
        modes.push("Altitude");
    }
    if position {
        modes.push("Position");
        modes.push("missions");
        modes.push("return to launch");
    }
    modes
}

#[cfg(test)]
mod tests {
    use super::*;
    use gcs_mavlink::services::messages::{Field, FieldValue, MessageKey};

    fn num(name: &str, value: f64) -> Field {
        Field {
            name: name.into(),
            value: FieldValue::Number { value_meas: value },
        }
    }

    fn put(store: &mut MessageStore, id: u32, name: &str, fields: Vec<Field>, seen_s: f64) {
        store.entries.insert(
            MessageKey {
                system_id: 1,
                component_id: 1,
                message_id: id,
                instance: 0,
            },
            MessageEntry {
                name: name.into(),
                label: name.into(),
                count: 1,
                rate_hz: 10.0,
                last_seen: Duration::from_secs_f64(seen_s),
                fields,
            },
        );
    }

    fn quaternion(store: &mut MessageStore, q: [f64; 4], rates: [f64; 3], seen_s: f64) {
        put(
            store,
            31,
            QUATERNION_MESSAGE,
            vec![
                num("q1", q[0]),
                num("q2", q[1]),
                num("q3", q[2]),
                num("q4", q[3]),
                num("rollspeed", rates[0]),
                num("pitchspeed", rates[1]),
                num("yawspeed", rates[2]),
            ],
            seen_s,
        );
    }

    fn status(store: &mut MessageStore, flags: &str, seen_s: f64) {
        put(
            store,
            230,
            STATUS_MESSAGE,
            vec![
                num("pos_horiz_accuracy", f64::NAN),
                num("pos_vert_accuracy", 0.4),
                Field {
                    name: "flags".into(),
                    value: FieldValue::Text(flags.into()),
                },
            ],
            seen_s,
        );
    }

    fn position(store: &mut MessageStore, down: f64, vdown: f64, seen_s: f64) {
        put(
            store,
            32,
            POSITION_MESSAGE,
            vec![
                num("x", f64::NAN),
                num("y", f64::NAN),
                num("z", down),
                num("vx", f64::NAN),
                num("vy", f64::NAN),
                num("vz", vdown),
            ],
            seen_s,
        );
    }

    const NOW: Duration = Duration::from_secs(10);

    #[test]
    fn the_quaternion_gives_roll_pitch_and_yaw_in_aerospace_order() {
        let half = (0.5_f64).sqrt();
        let roll = euler([half, half, 0.0, 0.0]).unwrap();
        assert!((roll.roll_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!(roll.pitch_rad.abs() < 1e-9 && roll.yaw_rad.abs() < 1e-9);
        let pitch = euler([half, 0.0, half, 0.0]).unwrap();
        assert!((pitch.pitch_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        let yaw = euler([half, 0.0, 0.0, half]).unwrap();
        assert!((yaw.yaw_rad - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        let level = euler([1.0, 0.0, 0.0, 0.0]).unwrap();
        assert_eq!(
            (level.roll_rad, level.pitch_rad, level.yaw_rad),
            (0.0, 0.0, 0.0)
        );
        let scaled = euler([2.0, 0.0, 0.0, 0.0]).unwrap();
        assert_eq!(scaled.yaw_rad, 0.0);
        assert!(euler([0.0; 4]).is_none());
        assert!(euler([f64::NAN, 0.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn a_nan_quaternion_or_rate_is_not_valid_and_a_finite_one_is() {
        let mut store = MessageStore::default();
        quaternion(&mut store, [f64::NAN; 4], [0.1, 0.2, 0.3], 9.9);
        let validity = read(&store, NOW).validity();
        assert_eq!(validity.tilt, Some(false));
        assert_eq!(validity.rates, Some(true));
        assert!(read(&store, NOW).tilt_quat().is_none());
        quaternion(&mut store, [1.0, 0.0, 0.0, 0.0], [f64::NAN; 3], 9.9);
        let validity = read(&store, NOW).validity();
        assert_eq!(validity.tilt, Some(true));
        assert_eq!(validity.rates, Some(false));
        assert_eq!(read(&store, NOW).tilt_quat(), Some([1.0, 0.0, 0.0, 0.0]));
    }

    #[test]
    fn the_flags_and_the_nan_fields_give_the_validity_bits() {
        let mut store = MessageStore::default();
        quaternion(&mut store, [1.0, 0.0, 0.0, 0.0], [0.0; 3], 9.9);
        position(&mut store, -2.5, 0.1, 9.9);
        status(
            &mut store,
            "ESTIMATOR_VELOCITY_VERT | ESTIMATOR_POS_VERT_ABS",
            9.9,
        );
        let estimate = read(&store, NOW);
        let validity = estimate.validity();
        assert_eq!(
            validity,
            Validity {
                tilt: Some(true),
                rates: Some(true),
                heading: Some(false),
                velocity_ne: Some(false),
                velocity_d: Some(true),
                position_ne: Some(false),
                position_d: Some(true),
            }
        );
        let position = estimate.position.unwrap().value;
        assert_eq!(
            (position.down_m, position.down_mps),
            (Some(-2.5), Some(0.1))
        );
        assert_eq!(position.north_m, None);
        let status = estimate.status.unwrap().value;
        assert!(status.velocity_vertical && status.position_vertical);
        assert!(!status.attitude && !status.velocity_horizontal && !status.position_horizontal);
        assert_eq!(status.vertical_accuracy_m, Some(0.4));
        assert_eq!(status.horizontal_accuracy_m, None);
        assert!(!estimate.heading_valid());
        status_flags_empty(&mut store);
        assert_eq!(read(&store, NOW).validity().position_d, Some(true));
        assert_eq!(read(&store, NOW).validity().heading, Some(false));
    }

    fn status_flags_empty(store: &mut MessageStore) {
        status(store, "", 9.9);
    }

    #[test]
    fn a_stream_older_than_a_second_is_stale_and_its_validity_unknown() {
        let mut store = MessageStore::default();
        quaternion(&mut store, [1.0, 0.0, 0.0, 0.0], [0.0; 3], 8.5);
        let estimate = read(&store, NOW);
        assert!(estimate.any_received());
        assert!(!estimate.any_fresh());
        assert!(!estimate.attitude.unwrap().fresh());
        assert_eq!(estimate.validity(), Validity::default());
        assert!(estimate.tilt_quat().is_none());
        assert!(!read(&MessageStore::default(), NOW).any_received());
    }

    #[test]
    fn the_modes_follow_the_valid_set() {
        let all = Validity {
            tilt: Some(true),
            rates: Some(true),
            heading: Some(true),
            velocity_ne: Some(true),
            velocity_d: Some(true),
            position_ne: Some(true),
            position_d: Some(true),
        };
        assert_eq!(
            modes(&all),
            [
                "Angle",
                "Altitude",
                "Position",
                "missions",
                "return to launch"
            ]
        );
        let eskf2 = Validity {
            heading: Some(false),
            velocity_ne: Some(false),
            position_ne: Some(false),
            ..all
        };
        assert_eq!(modes(&eskf2), ["Angle", "Altitude"]);
        let mahony = Validity {
            velocity_d: Some(false),
            position_d: Some(false),
            ..eskf2
        };
        assert_eq!(modes(&mahony), ["Angle"]);
        assert!(modes(&Validity::default()).is_empty());
    }
}
