use crate::signals::{ALTITUDE_MM, LATITUDE_E7, LONGITUDE_E7};

pub type M3 = [[f64; 3]; 3];

pub const DECIMAL_YEAR_MEAS: f64 = 2026.9;

#[derive(Debug, Clone, PartialEq)]
pub struct MagEnvironment {
    pub s_true_norm: M3,
    pub o_true_ut: [f64; 3],
    pub noise_ut: f64,
    pub inclination_shift_deg: f64,
    pub magnet_ut: f64,
}

impl Default for MagEnvironment {
    fn default() -> Self {
        Self {
            s_true_norm: IDENTITY_NORM,
            o_true_ut: [0.0; 3],
            noise_ut: 0.0,
            inclination_shift_deg: 0.0,
            magnet_ut: 0.0,
        }
    }
}

pub const IDENTITY_NORM: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub fn mul_vec_any(m_any: &M3, v_any: [f64; 3]) -> [f64; 3] {
    [0, 1, 2].map(|i| m_any[i][0] * v_any[0] + m_any[i][1] * v_any[1] + m_any[i][2] * v_any[2])
}

pub fn mul_any(a_any: &M3, b_any: &M3) -> M3 {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| (0..3).map(|k| a_any[i][k] * b_any[k][j]).sum())
    })
}

pub fn transpose_any(m_any: &M3) -> M3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m_any[j][i]))
}

pub fn invert_any(m_any: &M3) -> Option<M3> {
    let c = |i: usize, j: usize| {
        let (i1, i2, j1, j2) = ((i + 1) % 3, (i + 2) % 3, (j + 1) % 3, (j + 2) % 3);
        m_any[i1][j1] * m_any[i2][j2] - m_any[i1][j2] * m_any[i2][j1]
    };
    let det = m_any[0][0] * c(0, 0) + m_any[0][1] * c(0, 1) + m_any[0][2] * c(0, 2);
    if det.abs() < 1e-12 {
        return None;
    }
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|j| c(j, i) / det)
    }))
}

pub fn earth_ned_ut(env: &MagEnvironment) -> [f64; 3] {
    let f = gcs_magcal::wmm::field(
        f64::from(LATITUDE_E7) / 1e7,
        f64::from(LONGITUDE_E7) / 1e7,
        f64::from(ALTITUDE_MM) / 1e3,
        DECIMAL_YEAR_MEAS,
    )
    .expect("the simulator's position and date are inside the model");
    if env.inclination_shift_deg == 0.0 {
        return f.ned_ut;
    }
    let inc = (f.inclination_deg + env.inclination_shift_deg).to_radians();
    let (h, d) = (f.intensity_ut * inc.cos(), f.intensity_ut * inc.sin());
    let k = h / f.horizontal_ut;
    [f.ned_ut[0] * k, f.ned_ut[1] * k, d]
}

struct Noise(u64);

impl Noise {
    fn new(seed: u64, stamp_ms: u64) -> Self {
        let mut n = Self(seed.wrapping_add(stamp_ms.wrapping_mul(0x9E37_79B9_7F4A_7C15)) | 1);
        for _ in 0..4 {
            n.next();
        }
        n
    }

    fn next(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn uniform(&mut self) -> f64 {
        ((self.next() >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    fn gauss(&mut self) -> f64 {
        let (a, b) = (self.uniform(), self.uniform());
        (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
    }
}

pub fn raw_field_ut(
    env: &MagEnvironment,
    body_from_ned_norm: &M3,
    stamp_ms: u64,
    seed: u64,
) -> [f64; 3] {
    let earth_body = mul_vec_any(body_from_ned_norm, earth_ned_ut(env));
    let s_inv = invert_any(&env.s_true_norm).expect("S_true is invertible");
    let mut r = mul_vec_any(&s_inv, earth_body);
    let mut noise = Noise::new(seed, stamp_ms);
    let t = stamp_ms as f64 / 1000.0;
    for (i, v) in r.iter_mut().enumerate() {
        let magnet = env.magnet_ut
            * (std::f64::consts::TAU * (0.9 + 0.4 * i as f64) * t + 2.1 * i as f64).sin();
        *v += env.o_true_ut[i] + magnet + env.noise_ut * noise.gauss();
    }
    r
}

pub fn published_gauss_meas(
    raw_ut: [f64; 3],
    offsets_ut: [f32; 3],
    diag_ratio: [f32; 3],
    offdiag_ratio: [f32; 3],
) -> [f32; 3] {
    let r = raw_ut.map(|v| v as f32);
    let d = [
        r[0] - offsets_ut[0],
        r[1] - offsets_ut[1],
        r[2] - offsets_ut[2],
    ];
    let s = [
        [diag_ratio[0], offdiag_ratio[0], offdiag_ratio[1]],
        [offdiag_ratio[0], diag_ratio[1], offdiag_ratio[2]],
        [offdiag_ratio[1], offdiag_ratio[2], diag_ratio[2]],
    ];
    [0, 1, 2].map(|i| ((s[i][0] * d[0] + s[i][1] * d[1]) + s[i][2] * d[2]) / 100.0)
}
