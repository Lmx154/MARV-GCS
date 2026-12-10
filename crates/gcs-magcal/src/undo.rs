use crate::Vec3;
use crate::linalg::{self, Mat3};

pub const UT_PER_GAUSS_RATIO: f64 = 100.0;

pub const INVALID_MATRIX_MESSAGE: &str =
    "The stored compass matrix is not valid. Reset the compass calibration first.";

pub fn gauss_to_ut(mag_meas: [f32; 3]) -> Vec3 {
    [
        f64::from(mag_meas[0]) * UT_PER_GAUSS_RATIO,
        f64::from(mag_meas[1]) * UT_PER_GAUSS_RATIO,
        f64::from(mag_meas[2]) * UT_PER_GAUSS_RATIO,
    ]
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Calibration {
    pub offsets_ut: Vec3,
    pub diag_ratio: Vec3,
    pub offdiag_ratio: Vec3,
}

impl Default for Calibration {
    fn default() -> Self {
        Calibration {
            offsets_ut: [0.0; 3],
            diag_ratio: [1.0; 3],
            offdiag_ratio: [0.0; 3],
        }
    }
}

impl Calibration {
    pub fn matrix_ratio(&self) -> [[f64; 3]; 3] {
        let (d, o) = (self.diag_ratio, self.offdiag_ratio);
        [[d[0], o[0], o[1]], [o[0], d[1], o[2]], [o[1], o[2], d[2]]]
    }

    pub fn apply_ut(&self, raw_ut: Vec3) -> Vec3 {
        linalg::mul_vec_any(
            &self.matrix_ratio(),
            linalg::sub_any(raw_ut, self.offsets_ut),
        )
    }

    pub fn undo(&self) -> Result<Undo, InvalidMatrix> {
        let s = self.matrix_ratio();
        if !linalg::is_positive_definite(&s) {
            return Err(InvalidMatrix);
        }
        let s_inv = linalg::invert_any(&s).ok_or(InvalidMatrix)?;
        Ok(Undo {
            s_inv,
            offsets: self.offsets_ut,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InvalidMatrix;

impl InvalidMatrix {
    pub fn message(&self) -> &'static str {
        INVALID_MATRIX_MESSAGE
    }
}

impl std::fmt::Display for InvalidMatrix {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(INVALID_MATRIX_MESSAGE)
    }
}

impl std::error::Error for InvalidMatrix {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Undo {
    s_inv: Mat3,
    offsets: Vec3,
}

impl Undo {
    pub fn raw_ut(&self, published_ut: Vec3) -> Vec3 {
        linalg::add_any(linalg::mul_vec_any(&self.s_inv, published_ut), self.offsets)
    }
}
