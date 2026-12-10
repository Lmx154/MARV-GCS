use crate::Vec3;

pub const MIN_SPEED_MPS: f64 = 1.0;
pub const MIN_RECORDS: usize = 10;
pub const TOLERANCE_DEG: f64 = 10.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub time_usec: u64,
    pub accel_mps2: [f32; 3],
    pub mag_meas: [f32; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GpsRecord {
    pub time_usec: u64,
    pub course_deg: f64,
    pub speed_mps: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum HeadingCheck {
    NotEnough {
        records: usize,
    },
    Measured {
        records: usize,
        median_deg: f64,
        spread_deg: f64,
        within: bool,
    },
}

impl HeadingCheck {
    pub fn message(&self) -> String {
        match self {
            HeadingCheck::NotEnough { records } => {
                format!("not enough straight-line movement yet ({records} of {MIN_RECORDS})")
            }
            HeadingCheck::Measured {
                median_deg, within, ..
            } => {
                if *within {
                    format!("within {TOLERANCE_DEG:.0} deg")
                } else {
                    format!(
                        "off by {:.0} deg: calibrate again or check what is mounted near the compass",
                        median_deg.abs()
                    )
                }
            }
        }
    }
}

fn wrap180(deg: f64) -> f64 {
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

fn median(v: &mut [f64]) -> f64 {
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

pub fn compass_heading_deg(accel_mps2: [f32; 3], mag_meas: [f32; 3]) -> Option<f64> {
    let a = accel_mps2.map(f64::from);
    let m = mag_meas.map(f64::from);
    let an = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
    let d = [-a[0] / an, -a[1] / an, -a[2] / an];
    let f = [1.0 - d[0] * d[0], -d[0] * d[1], -d[0] * d[2]];
    let fnorm = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
    let f: Vec3 = [f[0] / fnorm, f[1] / fnorm, f[2] / fnorm];
    let r = [
        d[1] * f[2] - d[2] * f[1],
        d[2] * f[0] - d[0] * f[2],
        d[0] * f[1] - d[1] * f[0],
    ];
    let m_f = m[0] * f[0] + m[1] * f[1] + m[2] * f[2];
    let m_r = m[0] * r[0] + m[1] * r[1] + m[2] * r[2];
    let heading = (-m_r).atan2(m_f).to_degrees();
    heading.is_finite().then(|| heading.rem_euclid(360.0))
}

pub fn check(imu: &[ImuSample], gps: &[GpsRecord], declination_deg: f64) -> HeadingCheck {
    let mut diffs = Vec::new();
    for g in gps {
        if !(g.course_deg.is_finite() && g.speed_mps.is_finite() && g.speed_mps >= MIN_SPEED_MPS) {
            continue;
        }
        let i = imu.partition_point(|s| s.time_usec < g.time_usec);
        let nearest = [i.checked_sub(1), (i < imu.len()).then_some(i)]
            .into_iter()
            .flatten()
            .min_by_key(|&k| imu[k].time_usec.abs_diff(g.time_usec));
        let Some(s) = nearest.map(|k| &imu[k]) else {
            continue;
        };
        if let Some(h) = compass_heading_deg(s.accel_mps2, s.mag_meas) {
            diffs.push(wrap180(h + declination_deg - g.course_deg));
        }
    }
    if diffs.len() < MIN_RECORDS {
        return HeadingCheck::NotEnough {
            records: diffs.len(),
        };
    }
    let records = diffs.len();
    let med = median(&mut diffs);
    let mut dev: Vec<f64> = diffs.iter().map(|d| wrap180(d - med).abs()).collect();
    let spread = median(&mut dev);
    HeadingCheck::Measured {
        records,
        median_deg: med,
        spread_deg: spread,
        within: med.abs() <= TOLERANCE_DEG,
    }
}
