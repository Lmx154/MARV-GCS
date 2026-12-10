#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Availability {
    Available,
    Coming,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Estimator {
    pub name: &'static str,
    pub feature: Option<&'static str>,
    pub sensors: &'static str,
    pub provides: &'static str,
    pub modes: &'static str,
    pub notes: &'static str,
    pub availability: Availability,
    pub hil_only: bool,
}

pub const ESTIMATORS: [Estimator; 8] = [
    Estimator {
        name: "ESKF3",
        feature: None,
        sensors: "IMU, barometer, compass, GNSS",
        provides: "attitude, heading, velocity, position, height",
        modes: "Angle, Altitude, Position, missions, return to launch",
        notes: "The default flight image.",
        availability: Availability::Available,
        hil_only: false,
    },
    Estimator {
        name: "Mahony",
        feature: Some("est-mahony"),
        sensors: "IMU only",
        provides: "attitude (tilt) and rates; no heading, velocity, position or height",
        modes: "Angle only",
        notes: "The Altitude and Position switch positions fly Angle. Missions and return to launch are refused. \
                Radio loss in the air makes the board descend blind.",
        availability: Availability::Available,
        hil_only: false,
    },
    Estimator {
        name: "ESKF1",
        feature: Some("est-eskf1"),
        sensors: "IMU",
        provides: "attitude (tilt), rates and gyro and accelerometer biases; no heading, velocity, position or height",
        modes: "Angle only",
        notes: "An error-state Kalman filter on the IMU alone. The Altitude and Position switch positions fly Angle. Missions and return to launch are refused. Radio loss in the air makes the board descend blind.",
        availability: Availability::Available,
        hil_only: false,
    },
    Estimator {
        name: "ESKF2",
        feature: Some("est-eskf2"),
        sensors: "IMU, barometer",
        provides: "attitude (tilt), rates, height and vertical speed; no heading, horizontal velocity or position",
        modes: "Angle, Altitude",
        notes: "An error-state Kalman filter on the IMU and barometer. The Position switch position flies Altitude. Missions and return to launch are refused.",
        availability: Availability::Available,
        hil_only: false,
    },
    Estimator {
        name: "EKF1",
        feature: Some("est-ekf1"),
        sensors: "IMU",
        provides: "attitude (tilt) and rates; no heading, velocity, position or height",
        modes: "Angle only",
        notes: "A classic quaternion EKF (attitude and gyro bias), from the Controls Lab. It learns the gyro bias on the ground and holds it in flight. The Altitude and Position switch positions fly Angle. Missions and return to launch are refused. Radio loss in the air makes the board descend blind.",
        availability: Availability::Available,
        hil_only: true,
    },
    Estimator {
        name: "MahonyBaro",
        feature: Some("est-mahony-baro"),
        sensors: "IMU, barometer",
        provides: "attitude (tilt), rates, height and vertical speed; no heading, horizontal velocity or position",
        modes: "Angle, Altitude",
        notes: "Mahony's attitude with a barometer vertical filter. The Position switch position flies Altitude. Missions and return to launch are refused. Radio loss in the air makes the board land on barometer height.",
        availability: Availability::Available,
        hil_only: false,
    },
    Estimator {
        name: "EKF2",
        feature: Some("est-ekf2"),
        sensors: "IMU, barometer",
        provides: "attitude (tilt), rates, height and vertical speed; no heading, horizontal velocity or position",
        modes: "Angle, Altitude",
        notes: "EKF1 plus a barometer vertical channel, from the Controls Lab. Altitude is valid; heading, horizontal velocity and position never are, so the Position switch position flies Altitude. Missions and return to launch are refused.",
        availability: Availability::Available,
        hil_only: true,
    },
    Estimator {
        name: "UKF2",
        feature: Some("est-ukf2"),
        sensors: "IMU, barometer",
        provides: "attitude (tilt), rates, height and vertical speed; no heading, horizontal velocity or position",
        modes: "Angle, Altitude",
        notes: "An unscented Kalman filter on the IMU and barometer (EKF2's model under a sigma-point transform, its work spread over five IMU steps). The Position switch position flies Altitude. Missions and return to launch are refused.",
        availability: Availability::Available,
        hil_only: true,
    },
];

impl Estimator {
    pub fn available(&self) -> bool {
        self.availability == Availability::Available
    }

    pub fn features(&self, hil: bool) -> Vec<String> {
        let mut features = Vec::new();
        if hil {
            features.push("hil".to_string());
        }
        if let Some(feature) = self.feature {
            features.push(feature.to_string());
        }
        features
    }
}

pub fn feature_text(features: &[String]) -> String {
    features.join(",")
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Identity {
    pub estimator: String,
    pub controller: String,
}

pub fn parse_identity(text: &str) -> Option<Identity> {
    let rest = text.trim().strip_prefix("estimator ")?;
    let (estimator, controller) = rest.split_once(", controller ")?;
    let word = |value: &str| {
        let value = value.trim();
        (!value.is_empty() && !value.contains(char::is_whitespace)).then(|| value.to_string())
    };
    Some(Identity {
        estimator: word(estimator)?,
        controller: word(controller)?,
    })
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Verdict {
    NotConnected,
    Unknown,
    Reported,
    Matches,
    Mismatch { expected: String, found: String },
    ControllerMismatch { expected: String, found: String },
}

pub fn verdict(
    flashed: Option<(&str, &str)>,
    connected: bool,
    identity: Option<&Identity>,
) -> Verdict {
    if !connected {
        return Verdict::NotConnected;
    }
    match (flashed, identity) {
        (_, None) => Verdict::Unknown,
        (None, Some(_)) => Verdict::Reported,
        (Some((expected, _)), Some(found)) if found.estimator != expected => Verdict::Mismatch {
            expected: expected.to_string(),
            found: found.estimator.clone(),
        },
        (Some((_, expected)), Some(found)) if found.controller != expected => {
            Verdict::ControllerMismatch {
                expected: expected.to_string(),
                found: found.controller.clone(),
            }
        }
        (Some(_), Some(_)) => Verdict::Matches,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn named(name: &str) -> Estimator {
        ESTIMATORS
            .into_iter()
            .find(|e| e.name == name)
            .unwrap_or(ESTIMATORS[0])
    }

    #[test]
    fn the_feature_string_is_hil_first_then_the_estimator_and_empty_for_the_default_flight_image() {
        let text = |name: &str, hil: bool| feature_text(&named(name).features(hil));
        assert_eq!(text("ESKF3", false), "");
        assert_eq!(text("ESKF3", true), "hil");
        assert_eq!(text("Mahony", false), "est-mahony");
        assert_eq!(text("Mahony", true), "hil,est-mahony");
        assert_eq!(text("MahonyBaro", true), "hil,est-mahony-baro");
        assert_eq!(text("EKF1", true), "hil,est-ekf1");
    }

    #[test]
    fn the_list_is_data_with_the_default_first_and_all_eight_available() {
        assert_eq!(ESTIMATORS[0].name, "ESKF3");
        assert_eq!(ESTIMATORS[0].feature, None);
        let available: Vec<&str> = ESTIMATORS
            .iter()
            .filter(|e| e.available())
            .map(|e| e.name)
            .collect();
        assert_eq!(
            available,
            [
                "ESKF3",
                "Mahony",
                "ESKF1",
                "ESKF2",
                "EKF1",
                "MahonyBaro",
                "EKF2",
                "UKF2"
            ]
        );
        assert!(
            ESTIMATORS
                .iter()
                .all(|e| e.availability != Availability::Coming)
        );
        let mut features: Vec<&str> = ESTIMATORS.iter().filter_map(|e| e.feature).collect();
        features.sort_unstable();
        features.dedup();
        assert_eq!(features.len(), 7);
        assert!(!named("MahonyBaro").hil_only);
        assert!(
            named("MahonyBaro")
                .notes
                .contains("land on barometer height")
        );
        assert!(named("UKF2").notes.contains("five IMU steps"));
    }

    #[test]
    fn exactly_the_lab_estimators_are_hil_only() {
        let hil_only: Vec<&str> = ESTIMATORS
            .iter()
            .filter(|e| e.hil_only)
            .map(|e| e.name)
            .collect();
        assert_eq!(hil_only, ["EKF1", "EKF2", "UKF2"]);
    }

    #[test]
    fn the_identity_line_is_read_and_anything_else_is_not() {
        assert_eq!(
            parse_identity("estimator ESKF3, controller CascadedPid"),
            Some(Identity {
                estimator: "ESKF3".to_string(),
                controller: "CascadedPid".to_string()
            })
        );
        assert_eq!(
            parse_identity("  estimator Mahony, controller CascadedPid \n")
                .map(|identity| identity.estimator),
            Some("Mahony".to_string())
        );
        for text in [
            "",
            "estimator ESKF3",
            "estimator , controller CascadedPid",
            "estimator ESKF3, controller ",
            "estimator ESKF3 x, controller CascadedPid",
            "HOVREF saved",
            "the estimator ESKF3, controller CascadedPid",
        ] {
            assert_eq!(parse_identity(text), None, "{text:?}");
        }
    }

    #[test]
    fn the_verdict_tells_match_mismatch_and_unknown() {
        let found = |name: &str| Identity {
            estimator: name.to_string(),
            controller: "CascadedPid".to_string(),
        };
        assert_eq!(
            verdict(
                Some(("Mahony", "CascadedPid")),
                false,
                Some(&found("Mahony"))
            ),
            Verdict::NotConnected
        );
        assert_eq!(
            verdict(Some(("Mahony", "CascadedPid")), true, None),
            Verdict::Unknown
        );
        assert_eq!(
            verdict(
                Some(("Mahony", "CascadedPid")),
                true,
                Some(&found("Mahony"))
            ),
            Verdict::Matches
        );
        assert_eq!(
            verdict(Some(("Mahony", "CascadedPid")), true, Some(&found("ESKF3"))),
            Verdict::Mismatch {
                expected: "Mahony".to_string(),
                found: "ESKF3".to_string()
            }
        );
        assert_eq!(
            verdict(None, true, Some(&found("ESKF3"))),
            Verdict::Reported
        );
        let lqr = Identity {
            estimator: "ESKF3".to_string(),
            controller: "LQR".to_string(),
        };
        assert_eq!(
            verdict(Some(("ESKF3", "CascadedPid")), true, Some(&lqr)),
            Verdict::ControllerMismatch {
                expected: "CascadedPid".to_string(),
                found: "LQR".to_string()
            }
        );
        assert_eq!(
            verdict(Some(("ESKF3", "LQR")), true, Some(&lqr)),
            Verdict::Matches
        );
        assert_eq!(
            verdict(Some(("Mahony", "LQR")), true, Some(&lqr)),
            Verdict::Mismatch {
                expected: "Mahony".to_string(),
                found: "ESKF3".to_string()
            }
        );
    }
}
