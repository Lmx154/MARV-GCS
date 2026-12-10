use crate::Vec3;
use crate::fit::Fit;
use crate::linalg;
use crate::undo::Calibration;
use crate::wmm::Field;

pub const FITNESS_LIMIT_UT: f64 = 1.6;
pub const RADIUS_MIN_UT: f64 = 15.0;
pub const RADIUS_MAX_UT: f64 = 95.0;
pub const DIAG_MIN_RATIO: f64 = 0.2;
pub const DIAG_MAX_RATIO: f64 = 5.0;
pub const OFFDIAG_MAX_RATIO: f64 = 1.0;
pub const OFFSET_LIMIT_UT: f64 = 200.0;
pub const INCLINATION_TOLERANCE_DEG: f64 = 10.0;
pub const SCALE_MAX_RATIO: f64 = 1.5;
pub const SCALE_MIN_RATIO: f64 = 1.0 / SCALE_MAX_RATIO;

pub const ACCEPTED_MESSAGE: &str = "Compass calibrated (guided): in use now, not saved to flash";

#[derive(Clone, Copy, Debug)]
pub struct Inputs<'a> {
    pub incomplete_poses: &'a [&'a str],
    pub fit: &'a Fit,
    pub samples_ut: &'a [Vec3],
    pub down_norm: &'a [Vec3],
    pub model: &'a Field,
    pub inclination_tolerance_deg: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Accepted {
    pub calibration: Calibration,
    pub field_ut: f64,
    pub inclination_deg: f64,
    pub fitness_ut: f64,
    pub measured_inclination_deg: f64,
    pub correction_ratio: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Refusal {
    Coverage { pose: String },
    FitFailed,
    TooScattered { fitness_ut: f64 },
    ImplausibleStrength { radius_ut: f64 },
    Distortion,
    NotPositiveDefinite,
    OffsetOutOfRange { offsets_ut: Vec3 },
    Disturbed { dip_deg: f64, expected_deg: f64 },
    Scale { radius_ut: f64, expected_ut: f64 },
}

impl Refusal {
    pub fn message(&self) -> String {
        match self {
            Refusal::Coverage { pose } => format!("Not finished: {pose} still needs a full turn"),
            Refusal::FitFailed => "The fit failed: try again away from metal".to_string(),
            Refusal::TooScattered { fitness_ut } => format!(
                "Readings too scattered (fit {fitness_ut:.2} uT, limit {FITNESS_LIMIT_UT}): keep away from metal, turn more slowly, try again"
            ),
            Refusal::ImplausibleStrength { radius_ut } => {
                format!(
                    "Field strength {radius_ut:.1} uT is not plausible: compass faulty or a magnet nearby"
                )
            }
            Refusal::Distortion | Refusal::NotPositiveDefinite => {
                "Compass distortion too large: is something magnetic mounted near it?".to_string()
            }
            Refusal::OffsetOutOfRange { offsets_ut: o } => {
                format!("Offset {:.1} {:.1} {:.1} uT out of range", o[0], o[1], o[2])
            }
            Refusal::Disturbed {
                dip_deg,
                expected_deg,
            } => format!(
                "The field here is disturbed (dip {dip_deg:.1} deg, expected {expected_deg:.1}): move away from metal or the ground spot and try again"
            ),
            Refusal::Scale {
                radius_ut,
                expected_ut,
            } => format!(
                "Field strength {radius_ut:.1} uT against {expected_ut:.1} expected here: compass faulty or a magnet nearby"
            ),
        }
    }
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.message())
    }
}

pub fn measured_inclination_deg(fit: &Fit, samples_ut: &[Vec3], down_norm: &[Vec3]) -> f64 {
    assert_eq!(
        samples_ut.len(),
        down_norm.len(),
        "one down vector per sample"
    );
    let mut dips: Vec<f64> = samples_ut
        .iter()
        .zip(down_norm)
        .map(|(&r, &d)| {
            let m = fit.correct_ut(r);
            (linalg::dot_any(d, m) / (linalg::norm_any(d) * linalg::norm_any(m)))
                .clamp(-1.0, 1.0)
                .asin()
                .to_degrees()
        })
        .filter(|v| v.is_finite())
        .collect();
    if dips.is_empty() {
        return f64::NAN;
    }
    dips.sort_by(f64::total_cmp);
    let n = dips.len();
    if n % 2 == 1 {
        dips[n / 2]
    } else {
        0.5 * (dips[n / 2 - 1] + dips[n / 2])
    }
}

pub fn accept(inputs: &Inputs) -> Result<Accepted, Refusal> {
    let fit = inputs.fit;
    if let Some(pose) = inputs.incomplete_poses.first() {
        return Err(Refusal::Coverage {
            pose: pose.to_string(),
        });
    }
    let finite = fit
        .offsets_ut
        .iter()
        .chain(&fit.diag_ratio)
        .chain(&fit.offdiag_ratio)
        .all(|v| v.is_finite())
        && fit.radius_ut.is_finite()
        && fit.fitness_ut.is_finite();
    if !fit.converged() || !finite {
        return Err(Refusal::FitFailed);
    }
    if fit.fitness_ut > FITNESS_LIMIT_UT {
        return Err(Refusal::TooScattered {
            fitness_ut: fit.fitness_ut,
        });
    }
    if !(fit.radius_ut > RADIUS_MIN_UT && fit.radius_ut < RADIUS_MAX_UT) {
        return Err(Refusal::ImplausibleStrength {
            radius_ut: fit.radius_ut,
        });
    }
    if !fit
        .diag_ratio
        .iter()
        .all(|&d| d > DIAG_MIN_RATIO && d < DIAG_MAX_RATIO)
        || !fit
            .offdiag_ratio
            .iter()
            .all(|&o| o.abs() < OFFDIAG_MAX_RATIO)
    {
        return Err(Refusal::Distortion);
    }
    if !linalg::is_positive_definite(&fit.matrix_ratio()) {
        return Err(Refusal::NotPositiveDefinite);
    }
    if !fit.offsets_ut.iter().all(|&o| o.abs() <= OFFSET_LIMIT_UT) {
        return Err(Refusal::OffsetOutOfRange {
            offsets_ut: fit.offsets_ut,
        });
    }
    let dip = measured_inclination_deg(fit, inputs.samples_ut, inputs.down_norm);
    let expected = inputs.model.inclination_deg;
    if !dip.is_finite() || (dip - expected).abs() > inputs.inclination_tolerance_deg {
        return Err(Refusal::Disturbed {
            dip_deg: dip,
            expected_deg: expected,
        });
    }
    let correction = inputs.model.intensity_ut / fit.radius_ut;
    if !(SCALE_MIN_RATIO..=SCALE_MAX_RATIO).contains(&correction) {
        return Err(Refusal::Scale {
            radius_ut: fit.radius_ut,
            expected_ut: inputs.model.intensity_ut,
        });
    }
    let scale = |v: Vec3| [v[0] * correction, v[1] * correction, v[2] * correction];
    let (diag, offdiag) = (scale(fit.diag_ratio), scale(fit.offdiag_ratio));
    if !diag
        .iter()
        .all(|&d| d > DIAG_MIN_RATIO && d < DIAG_MAX_RATIO)
        || !offdiag.iter().all(|&o| o.abs() < OFFDIAG_MAX_RATIO)
    {
        return Err(Refusal::Distortion);
    }
    if !fit.offsets_ut.iter().all(|&o| o.abs() <= OFFSET_LIMIT_UT) {
        return Err(Refusal::OffsetOutOfRange {
            offsets_ut: fit.offsets_ut,
        });
    }
    Ok(Accepted {
        calibration: Calibration {
            offsets_ut: fit.offsets_ut,
            diag_ratio: diag,
            offdiag_ratio: offdiag,
        },
        field_ut: inputs.model.intensity_ut,
        inclination_deg: expected,
        fitness_ut: fit.fitness_ut,
        measured_inclination_deg: dip,
        correction_ratio: correction,
    })
}
