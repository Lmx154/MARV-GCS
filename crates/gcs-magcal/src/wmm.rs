use std::sync::OnceLock;

use crate::Vec3;

const COF: &str = include_str!("../data/WMM.COF");

pub const DEGREE: usize = 12;
pub const EPOCH_MEAS: f64 = 2025.0;
pub const VALID_UNTIL_MEAS: f64 = 2030.0;

const WGS84_A_KM: f64 = 6378.137;
const WGS84_F: f64 = 1.0 / 298.257223563;
const REFERENCE_RADIUS_KM: f64 = 6371.2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Field {
    pub intensity_ut: f64,
    pub inclination_deg: f64,
    pub declination_deg: f64,
    pub horizontal_ut: f64,
    pub ned_ut: Vec3,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WmmError {
    OutsideValidity,
    InvalidPosition,
}

impl std::fmt::Display for WmmError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            WmmError::OutsideValidity => write!(
                f,
                "the date is outside WMM2025's validity ({EPOCH_MEAS} to {VALID_UNTIL_MEAS})"
            ),
            WmmError::InvalidPosition => write!(f, "the position is not valid"),
        }
    }
}

impl std::error::Error for WmmError {}

struct Coefficients {
    g: [[f64; DEGREE + 1]; DEGREE + 1],
    h: [[f64; DEGREE + 1]; DEGREE + 1],
    gdot: [[f64; DEGREE + 1]; DEGREE + 1],
    hdot: [[f64; DEGREE + 1]; DEGREE + 1],
}

fn coefficients() -> &'static Coefficients {
    static PARSED: OnceLock<Coefficients> = OnceLock::new();
    PARSED.get_or_init(|| {
        let z = [[0.0; DEGREE + 1]; DEGREE + 1];
        let mut c = Coefficients {
            g: z,
            h: z,
            gdot: z,
            hdot: z,
        };
        let mut lines = COF.lines();
        let header = lines.next().expect("WMM.COF has a header");
        let epoch: f64 = header
            .split_whitespace()
            .next()
            .and_then(|t| t.parse().ok())
            .expect("WMM.COF epoch");
        assert_eq!(epoch, EPOCH_MEAS, "WMM.COF epoch");
        let mut count = 0;
        for line in lines {
            if line.starts_with("9999") {
                break;
            }
            let t: Vec<&str> = line.split_whitespace().collect();
            assert_eq!(t.len(), 6, "WMM.COF line: {line}");
            let n: usize = t[0].parse().expect("n");
            let m: usize = t[1].parse().expect("m");
            let v: Vec<f64> = t[2..]
                .iter()
                .map(|s| s.parse().expect("coefficient"))
                .collect();
            c.g[n][m] = v[0];
            c.h[n][m] = v[1];
            c.gdot[n][m] = v[2];
            c.hdot[n][m] = v[3];
            count += 1;
        }
        assert_eq!(
            count,
            DEGREE * (DEGREE + 3) / 2,
            "WMM.COF coefficient count"
        );
        c
    })
}

pub fn field(
    lat_deg: f64,
    lon_deg: f64,
    height_m: f64,
    decimal_year_meas: f64,
) -> Result<Field, WmmError> {
    if !(lat_deg.is_finite()
        && lon_deg.is_finite()
        && height_m.is_finite()
        && decimal_year_meas.is_finite())
        || lat_deg.abs() > 90.0
    {
        return Err(WmmError::InvalidPosition);
    }
    if !(EPOCH_MEAS..=VALID_UNTIL_MEAS).contains(&decimal_year_meas) {
        return Err(WmmError::OutsideValidity);
    }
    let c = coefficients();
    let dt = decimal_year_meas - EPOCH_MEAS;

    let phi = lat_deg.to_radians();
    let lambda = lon_deg.to_radians();
    let h_km = height_m / 1000.0;
    let e2 = WGS84_F * (2.0 - WGS84_F);
    let (sin_phi, cos_phi) = phi.sin_cos();
    let rc = WGS84_A_KM / (1.0 - e2 * sin_phi * sin_phi).sqrt();
    let p = (rc + h_km) * cos_phi;
    let z = (rc * (1.0 - e2) + h_km) * sin_phi;
    let r = (p * p + z * z).sqrt();
    let phi_c = (z / r).asin();
    let (ct, st) = (phi_c.sin(), phi_c.cos());

    let mut pnm = [[0.0f64; DEGREE + 1]; DEGREE + 1];
    let mut dp = [[0.0f64; DEGREE + 1]; DEGREE + 1];
    let mut q = [[0.0f64; DEGREE + 1]; DEGREE + 1];
    pnm[0][0] = 1.0;
    for m in 0..=DEGREE {
        if m >= 1 {
            let k = if m == 1 {
                1.0
            } else {
                ((2 * m - 1) as f64 / (2 * m) as f64).sqrt()
            };
            pnm[m][m] = k * st * pnm[m - 1][m - 1];
            dp[m][m] = k * (ct * pnm[m - 1][m - 1] + st * dp[m - 1][m - 1]);
            q[m][m] = if m == 1 {
                1.0
            } else {
                k * st * q[m - 1][m - 1]
            };
        }
        for n in m + 1..=DEGREE {
            let a = (2 * n - 1) as f64;
            let b = (((n - 1) * (n - 1) - m * m) as f64).sqrt();
            let d = ((n * n - m * m) as f64).sqrt();
            let (p1, dp1, q1) = (pnm[n - 1][m], dp[n - 1][m], q[n - 1][m]);
            let (p2, dp2, q2) = if n >= m + 2 {
                (pnm[n - 2][m], dp[n - 2][m], q[n - 2][m])
            } else {
                (0.0, 0.0, 0.0)
            };
            pnm[n][m] = (a * ct * p1 - b * p2) / d;
            dp[n][m] = (a * (ct * dp1 - st * p1) - b * dp2) / d;
            q[n][m] = (a * ct * q1 - b * q2) / d;
        }
    }

    let (mut br, mut bt, mut bl) = (0.0f64, 0.0f64, 0.0f64);
    let ratio = REFERENCE_RADIUS_KM / r;
    let mut rn = ratio * ratio;
    for n in 1..=DEGREE {
        rn *= ratio;
        let (mut sr, mut st_sum, mut sl) = (0.0f64, 0.0f64, 0.0f64);
        for m in 0..=n {
            let g = c.g[n][m] + dt * c.gdot[n][m];
            let h = c.h[n][m] + dt * c.hdot[n][m];
            let (sm, cm) = (m as f64 * lambda).sin_cos();
            let gc = g * cm + h * sm;
            sr += gc * pnm[n][m];
            st_sum += gc * dp[n][m];
            if m >= 1 {
                sl += m as f64 * (g * sm - h * cm) * q[n][m];
            }
        }
        br += (n + 1) as f64 * rn * sr;
        bt -= rn * st_sum;
        bl += rn * sl;
    }
    let (xc, yc, zc) = (-bt, bl, -br);
    let psi = phi_c - phi;
    let (sp, cp) = psi.sin_cos();
    let x = xc * cp - zc * sp;
    let zg = xc * sp + zc * cp;
    let y = yc;

    let hz = (x * x + y * y).sqrt();
    let f = (hz * hz + zg * zg).sqrt();
    Ok(Field {
        intensity_ut: f / 1000.0,
        inclination_deg: zg.atan2(hz).to_degrees(),
        declination_deg: y.atan2(x).to_degrees(),
        horizontal_ut: hz / 1000.0,
        ned_ut: [x / 1000.0, y / 1000.0, zg / 1000.0],
    })
}
