use crate::Vec3;
use crate::undo::{Undo, gauss_to_ut};

pub const SPACING_FACTOR_RATIO: f64 = 5.4;
pub const SPACING_POINTS_COUNT: f64 = 240.0;
pub const SPACING_DIVISOR_RATIO: f64 = 3.0;

pub fn min_spacing_ut(radius_ut: f64) -> f64 {
    (SPACING_FACTOR_RATIO * radius_ut / SPACING_POINTS_COUNT.sqrt()).abs() / SPACING_DIVISOR_RATIO
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub raw_ut: Vec3,
    pub down_norm: Vec3,
}

#[derive(Clone, Debug)]
pub struct Collector {
    undo: Undo,
    min_distance_ut: f64,
    samples: Vec<Sample>,
}

impl Collector {
    pub fn new(undo: Undo, radius_ut: f64) -> Self {
        Collector {
            undo,
            min_distance_ut: min_spacing_ut(radius_ut),
            samples: Vec::new(),
        }
    }

    pub fn offer(&mut self, mag_meas: [f32; 3], down_norm: Vec3) -> bool {
        let raw = self.undo.raw_ut(gauss_to_ut(mag_meas));
        if !raw.iter().chain(&down_norm).all(|v| v.is_finite()) {
            return false;
        }
        let too_close = self.samples.iter().any(|s| {
            let d = [
                raw[0] - s.raw_ut[0],
                raw[1] - s.raw_ut[1],
                raw[2] - s.raw_ut[2],
            ];
            (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt() < self.min_distance_ut
        });
        if too_close {
            return false;
        }
        self.samples.push(Sample {
            raw_ut: raw,
            down_norm,
        });
        true
    }

    pub fn len(&self) -> usize {
        self.samples.len()
    }

    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    pub fn samples(&self) -> &[Sample] {
        &self.samples
    }

    pub fn raws_ut(&self) -> Vec<Vec3> {
        self.samples.iter().map(|s| s.raw_ut).collect()
    }

    pub fn downs_norm(&self) -> Vec<Vec3> {
        self.samples.iter().map(|s| s.down_norm).collect()
    }
}
