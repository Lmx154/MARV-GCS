use super::estimator::{Availability, Estimator, feature_text};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    pub name: &'static str,
    pub identity: &'static str,
    pub feature: Option<&'static str>,
    pub kind: &'static str,
    pub notes: &'static str,
    pub availability: Availability,
    pub hil_only: bool,
}

const LADRC_NOTE: &str = "Replaces only the attitude and rate loops; the thrust, altitude and position loops stay \
CascadedPid's. A bad torque falls back to the PID. HIL timing: ESC-pacing gate marginal (1704 us vs 1613 us limit); \
flight and IMU timing pass.";

const INDI_NOTE: &str = "Replaces only the attitude and rate loops; the thrust, altitude and position loops stay \
CascadedPid's. A bad torque falls back to the PID. HIL timing: ESC-pacing gate marginal (1648 us vs 1613 us limit); \
flight and IMU timing pass. The board reports rotor-model use in its [STAT] CTL line.";

const LAB_NOTE: &str = "Replaces only the attitude and rate loops; the thrust, altitude and position loops stay \
CascadedPid's. A bad torque falls back to the PID.";

const AINDI_NOTE: &str = "Learns each axis's control effectiveness from measured rotor speed while excited; the estimate \
is bounded to half or one and a half times nominal, frozen on the rotor model, below ground or when saturated, and starts \
again from nominal each flight. The board reports the estimate and its update counts in its [STAT] CTL line.";

const GEOL1_NOTE: &str = "Removes the SO(3) law's steady tilt under a constant disturbance.";

const EMPC_NOTE: &str = "Solves the constrained per-axis problem offline into 7 regions per axis (1.4 KB of tables in SRAM); \
the lightest lab controller per step. HIL timing: ESC-pacing gate marginal (1691 us vs 1613 us limit); flight and IMU \
timing pass.";

const LMPC_NOTE: &str = "Solves the same problem online with 20 fixed iterations each step; the board reports unconverged \
solves and the last residual in its [STAT] CTL line.";

const STSMC_NOTE: &str = "Rejects slow disturbances without a steady error but is soft against fast or large ones (its \
disturbance estimate ramps at about 0.1 N m/s on roll); expect larger tilt in gusts.";

pub const CONTROLLERS: [Controller; 11] = [
    Controller {
        name: "CascadedPid",
        identity: "CascadedPid",
        feature: None,
        kind: "cascaded PID (rate+attitude+altitude+position)",
        notes: "The default flight controller.",
        availability: Availability::Available,
        hil_only: false,
    },
    Controller {
        name: "LQR",
        identity: "LQR",
        feature: Some("ctl-lqr"),
        kind: "LQR attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "LQI",
        identity: "LQI",
        feature: Some("ctl-lqi"),
        kind: "LQR with integral action, attitude and rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "Geometric SO(3)",
        identity: "SO3",
        feature: Some("ctl-so3"),
        kind: "geometric attitude law on SO(3) with gyroscopic cancellation (lab)",
        notes: LAB_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "LADRC",
        identity: "LADRC",
        feature: Some("ctl-ladrc"),
        kind: "linear active disturbance rejection, per-axis observer (lab)",
        notes: LADRC_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "INDI",
        identity: "INDI",
        feature: Some("ctl-indi"),
        kind: "incremental nonlinear dynamic inversion on measured rotor speed, model fallback (lab)",
        notes: INDI_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "AINDI",
        identity: "AINDI",
        feature: Some("ctl-aindi"),
        kind: "INDI with an online control-effectiveness estimate (lab)",
        notes: AINDI_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "GeoL1",
        identity: "GEOL1",
        feature: Some("ctl-geol1"),
        kind: "geometric SO(3) law with an L1 adaptive disturbance estimate (lab)",
        notes: GEOL1_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "STSMC",
        identity: "STSMC",
        feature: Some("ctl-stsmc"),
        kind: "super-twisting sliding mode with a boundary layer (lab)",
        notes: STSMC_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "EMPC",
        identity: "EMPC",
        feature: Some("ctl-empc"),
        kind: "explicit model predictive control, 7 regions per axis (lab)",
        notes: EMPC_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "LMPC",
        identity: "LMPC",
        feature: Some("ctl-lmpc"),
        kind: "online model predictive control, 20 fixed FISTA iterations (lab)",
        notes: LMPC_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
];

pub const LAB_WITH_ESTIMATOR: &str =
    "lab controllers are tested with the default ESKF3 estimator only";
pub const FALLBACK_TEXT: &str = "LQR torque refused: PID torque until reset";

impl Controller {
    pub fn available(&self) -> bool {
        self.availability == Availability::Available
    }

    pub fn lab(&self) -> bool {
        self.feature.is_some()
    }
}

pub fn build_features(estimator: &Estimator, controller: &Controller, hil: bool) -> Vec<String> {
    let mut features = estimator.features(hil);
    if let Some(feature) = controller.feature {
        features.push(feature.to_string());
    }
    features
}

pub fn combination_error(estimator: &Estimator, controller: &Controller) -> Option<String> {
    (controller.lab() && estimator.feature.is_some()).then(|| {
        format!(
            "{}: {} is not built with {}",
            LAB_WITH_ESTIMATOR, controller.name, estimator.name
        )
    })
}

pub fn feature_string(estimator: &Estimator, controller: &Controller, hil: bool) -> String {
    feature_text(&build_features(estimator, controller, hil))
}

#[cfg(test)]
mod tests {
    use super::super::estimator::ESTIMATORS;
    use super::*;

    fn named(name: &str) -> Controller {
        CONTROLLERS
            .into_iter()
            .find(|c| c.name == name)
            .unwrap_or(CONTROLLERS[0])
    }

    #[test]
    fn the_list_has_the_default_first_and_every_lab_controller_available() {
        assert_eq!(CONTROLLERS[0].name, "CascadedPid");
        assert_eq!(CONTROLLERS[0].feature, None);
        let available: Vec<&str> = CONTROLLERS
            .iter()
            .filter(|c| c.available())
            .map(|c| c.name)
            .collect();
        assert_eq!(
            available,
            [
                "CascadedPid",
                "LQR",
                "LQI",
                "Geometric SO(3)",
                "LADRC",
                "INDI",
                "AINDI",
                "GeoL1",
                "STSMC",
                "EMPC",
                "LMPC"
            ]
        );
        let coming: Vec<&str> = CONTROLLERS
            .iter()
            .filter(|c| c.availability == Availability::Coming)
            .map(|c| c.name)
            .collect();
        assert!(coming.is_empty());
        let lab: Vec<&str> = CONTROLLERS
            .iter()
            .filter(|c| c.hil_only)
            .map(|c| c.name)
            .collect();
        assert_eq!(
            lab,
            [
                "LQR",
                "LQI",
                "Geometric SO(3)",
                "LADRC",
                "INDI",
                "AINDI",
                "GeoL1",
                "STSMC",
                "EMPC",
                "LMPC"
            ]
        );
        assert!(CONTROLLERS.iter().all(|c| c.hil_only == c.lab()));
        let features: Vec<&str> = CONTROLLERS.iter().filter_map(|c| c.feature).collect();
        assert_eq!(
            features,
            [
                "ctl-lqr",
                "ctl-lqi",
                "ctl-so3",
                "ctl-ladrc",
                "ctl-indi",
                "ctl-aindi",
                "ctl-geol1",
                "ctl-stsmc",
                "ctl-empc",
                "ctl-lmpc"
            ]
        );
    }

    #[test]
    fn the_board_identity_names_are_the_ones_it_prints() {
        let identities: Vec<&str> = CONTROLLERS.iter().map(|c| c.identity).collect();
        assert_eq!(
            identities,
            [
                "CascadedPid",
                "LQR",
                "LQI",
                "SO3",
                "LADRC",
                "INDI",
                "AINDI",
                "GEOL1",
                "STSMC",
                "EMPC",
                "LMPC"
            ]
        );
        assert_eq!(named("Geometric SO(3)").identity, "SO3");
    }

    #[test]
    fn the_timing_notes_are_on_ladrc_and_indi_only() {
        assert!(named("LADRC").notes.contains("1704 us vs 1613 us"));
        assert!(named("INDI").notes.contains("1648 us vs 1613 us"));
        assert!(named("INDI").notes.contains("[STAT] CTL line"));
        assert!(!named("LQR").notes.contains("HIL timing"));
    }

    #[test]
    fn the_two_mpc_rows_are_available_hil_only_and_the_new_lab_rows_build() {
        let eskf3 = ESTIMATORS[0];
        for name in ["EMPC", "LMPC"] {
            let c = named(name);
            assert_eq!(c.name, name);
            assert!(c.available());
            assert!(c.hil_only);
            assert!(combination_error(&ESTIMATORS[1], &c).is_some());
            assert_eq!(
                feature_string(&eskf3, &c, true),
                format!("hil,{}", c.feature.unwrap_or_default())
            );
        }
        assert!(named("EMPC").notes.contains("1691 us vs 1613 us"));
        assert!(named("EMPC").notes.contains("7 regions per axis"));
        assert!(named("LMPC").notes.contains("[STAT] CTL line"));
        assert!(named("LMPC").notes.contains("20 fixed iterations"));
        assert_eq!(
            feature_string(&eskf3, &named("AINDI"), true),
            "hil,ctl-aindi"
        );
        assert_eq!(
            feature_string(&eskf3, &named("GeoL1"), true),
            "hil,ctl-geol1"
        );
        assert_eq!(
            feature_string(&eskf3, &named("STSMC"), true),
            "hil,ctl-stsmc"
        );
        assert!(named("AINDI").notes.contains("[STAT] CTL line"));
        assert!(named("STSMC").notes.contains("0.1 N m/s"));
    }

    #[test]
    fn the_feature_string_puts_hil_then_the_estimator_then_the_controller() {
        let eskf3 = ESTIMATORS[0];
        assert_eq!(feature_string(&eskf3, &named("LQR"), true), "hil,ctl-lqr");
        assert_eq!(feature_string(&eskf3, &named("CascadedPid"), true), "hil");
        assert_eq!(feature_string(&eskf3, &named("CascadedPid"), false), "");
    }

    #[test]
    fn a_lab_controller_with_another_estimator_is_refused_and_with_the_default_is_not() {
        let mahony = ESTIMATORS[1];
        let lqr = named("LQR");
        assert!(combination_error(&mahony, &lqr).is_some_and(|e| e.contains("ESKF3")));
        assert_eq!(combination_error(&ESTIMATORS[0], &lqr), None);
        assert_eq!(combination_error(&mahony, &named("CascadedPid")), None);
    }
}
