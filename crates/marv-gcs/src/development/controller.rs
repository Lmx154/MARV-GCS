use super::estimator::{Availability, Estimator, feature_text};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Controller {
    pub name: &'static str,
    pub feature: Option<&'static str>,
    pub kind: &'static str,
    pub notes: &'static str,
    pub availability: Availability,
    pub hil_only: bool,
}

const LAB_NOTE: &str = "Replaces only the attitude and rate loops; the thrust, altitude and position loops stay \
CascadedPid's. A bad torque falls back to the PID.";

pub const CONTROLLERS: [Controller; 6] = [
    Controller {
        name: "CascadedPid",
        feature: None,
        kind: "cascaded PID (rate+attitude+altitude+position)",
        notes: "The default flight controller.",
        availability: Availability::Available,
        hil_only: false,
    },
    Controller {
        name: "LQR",
        feature: Some("ctl-lqr"),
        kind: "LQR attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Available,
        hil_only: true,
    },
    Controller {
        name: "LQI",
        feature: Some("ctl-lqi"),
        kind: "LQI attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Coming,
        hil_only: true,
    },
    Controller {
        name: "Geometric SO(3)",
        feature: Some("ctl-so3"),
        kind: "geometric SO(3) attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Coming,
        hil_only: true,
    },
    Controller {
        name: "LADRC",
        feature: Some("ctl-ladrc"),
        kind: "LADRC attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Coming,
        hil_only: true,
    },
    Controller {
        name: "INDI",
        feature: Some("ctl-indi"),
        kind: "INDI attitude+rate (lab)",
        notes: LAB_NOTE,
        availability: Availability::Coming,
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
    fn the_list_has_the_default_first_and_lqr_the_only_lab_controller_available() {
        assert_eq!(CONTROLLERS[0].name, "CascadedPid");
        assert_eq!(CONTROLLERS[0].feature, None);
        let available: Vec<&str> = CONTROLLERS
            .iter()
            .filter(|c| c.available())
            .map(|c| c.name)
            .collect();
        assert_eq!(available, ["CascadedPid", "LQR"]);
        let lab: Vec<&str> = CONTROLLERS
            .iter()
            .filter(|c| c.hil_only)
            .map(|c| c.name)
            .collect();
        assert_eq!(lab, ["LQR", "LQI", "Geometric SO(3)", "LADRC", "INDI"]);
        assert!(CONTROLLERS.iter().all(|c| c.hil_only == c.lab()));
        let features: Vec<&str> = CONTROLLERS.iter().filter_map(|c| c.feature).collect();
        assert_eq!(
            features,
            ["ctl-lqr", "ctl-lqi", "ctl-so3", "ctl-ladrc", "ctl-indi"]
        );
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
