#![allow(
    dead_code,
    reason = "shared by several test binaries, each using a part of it"
)]

use gcs_magcal::Vec3;

pub type M3 = [[f64; 3]; 3];

pub fn mv_any(m_any: &M3, v_any: Vec3) -> Vec3 {
    [0, 1, 2].map(|i| m_any[i][0] * v_any[0] + m_any[i][1] * v_any[1] + m_any[i][2] * v_any[2])
}
pub fn mm_any(a_any: &M3, b_any: &M3) -> M3 {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| a_any[i][k] * b_any[k][j]).sum()))
}
pub fn transpose_any(m_any: &M3) -> M3 {
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| m_any[j][i]))
}
pub fn inv3_any(m_any: &M3) -> M3 {
    let c = |r: usize, s: usize| {
        let (r1, r2, s1, s2) = ((r + 1) % 3, (r + 2) % 3, (s + 1) % 3, (s + 2) % 3);
        m_any[r1][s1] * m_any[r2][s2] - m_any[r1][s2] * m_any[r2][s1]
    };
    let det = m_any[0][0] * c(0, 0) + m_any[0][1] * c(0, 1) + m_any[0][2] * c(0, 2);
    [0, 1, 2].map(|i| [0, 1, 2].map(|j| c(j, i) / det))
}
pub fn to_f32_any(v_any: Vec3) -> [f32; 3] {
    v_any.map(|x| x as f32)
}

pub struct Rng(pub u64);
impl Rng {
    pub fn uniform_norm(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^= z >> 31;
        ((z >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }
    pub fn gauss_norm(&mut self) -> f64 {
        let (u1, u2) = (self.uniform_norm(), self.uniform_norm());
        (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
    }
}

pub fn attitude_norm(yaw_deg: f64, pitch_deg: f64, roll_deg: f64) -> M3 {
    let (sy, cy) = yaw_deg.to_radians().sin_cos();
    let (sp, cp) = pitch_deg.to_radians().sin_cos();
    let (sr, cr) = roll_deg.to_radians().sin_cos();
    let rz: M3 = [[cy, sy, 0.0], [-sy, cy, 0.0], [0.0, 0.0, 1.0]];
    let ry: M3 = [[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]];
    let rx: M3 = [[1.0, 0.0, 0.0], [0.0, cr, sr], [0.0, -sr, cr]];
    mm_any(&rx, &mm_any(&ry, &rz))
}

pub const POSES_NORM: [M3; 6] = [
    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
    [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]],
    [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]],
    [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
    [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
];

pub fn pose_attitude_norm(pose: usize, yaw_deg: f64) -> M3 {
    mm_any(&POSES_NORM[pose], &attitude_norm(yaw_deg, 0.0, 0.0))
}

pub fn rotation_norm(axis_norm: Vec3, angle_rad: f64) -> M3 {
    let (s, c) = angle_rad.sin_cos();
    let (x, y, z) = (axis_norm[0], axis_norm[1], axis_norm[2]);
    let t = 1.0 - c;
    [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]
}

pub struct AxisAngle {
    pub axis_norm: Vec3,
    pub angle_rad: f64,
}

pub fn axis_angle(r_norm: &M3) -> AxisAngle {
    let angle = ((r_norm[0][0] + r_norm[1][1] + r_norm[2][2] - 1.0) / 2.0)
        .clamp(-1.0, 1.0)
        .acos();
    let v = [
        r_norm[2][1] - r_norm[1][2],
        r_norm[0][2] - r_norm[2][0],
        r_norm[1][0] - r_norm[0][1],
    ];
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n < 1e-12 {
        AxisAngle {
            axis_norm: [0.0, 0.0, 1.0],
            angle_rad: 0.0,
        }
    } else {
        AxisAngle {
            axis_norm: [v[0] / n, v[1] / n, v[2] / n],
            angle_rad: angle,
        }
    }
}

pub fn body_rate_rads(r1_norm: &M3, r2_norm: &M3, dt_s: f64) -> Vec3 {
    let d = mm_any(r2_norm, &transpose_any(r1_norm));
    [
        -(d[2][1] - d[1][2]) / (2.0 * dt_s),
        -(d[0][2] - d[2][0]) / (2.0 * dt_s),
        -(d[1][0] - d[0][1]) / (2.0 * dt_s),
    ]
}
