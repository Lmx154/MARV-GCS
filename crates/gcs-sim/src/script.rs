use gcs_magcal::pose::{ONE_G, Pose};

use crate::mag::{IDENTITY_NORM, M3, mul_any, mul_vec_any, transpose_any};
use crate::signals::GRAVITY_MPS2;

pub const TRANSITION_S: f64 = 1.5;
pub const HOLD_S: f64 = 0.5;
pub const TURN_S: f64 = 12.0;

#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationUser {
    pub start_ms: u64,
    pub turn_s: f64,
    pub skip_pose: Option<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion {
    pub body_from_ned_norm: M3,
    pub accel_mps2: [f64; 3],
    pub gyro_rads: [f64; 3],
}

fn rodrigues(axis: [f64; 3], angle: f64) -> M3 {
    let (s, c) = angle.sin_cos();
    let [x, y, z] = axis;
    let t = 1.0 - c;
    [
        [c + x * x * t, x * y * t - z * s, x * z * t + y * s],
        [y * x * t + z * s, c + y * y * t, y * z * t - x * s],
        [z * x * t - y * s, z * y * t + x * s, c + z * z * t],
    ]
}

fn axis_angle(r: &M3) -> ([f64; 3], f64) {
    let angle = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0)
        .clamp(-1.0, 1.0)
        .acos();
    if angle < 1e-9 {
        return ([0.0, 0.0, 1.0], 0.0);
    }
    if angle.sin() > 1e-6 {
        let k = 2.0 * angle.sin();
        return (
            [
                (r[2][1] - r[1][2]) / k,
                (r[0][2] - r[2][0]) / k,
                (r[1][0] - r[0][1]) / k,
            ],
            angle,
        );
    }
    let i = (0..3)
        .max_by(|&a, &b| r[a][a].total_cmp(&r[b][b]))
        .unwrap_or(0);
    let ki = ((r[i][i] + 1.0) / 2.0).sqrt();
    let mut k = [0.0; 3];
    for (j, kj) in k.iter_mut().enumerate() {
        *kj = if j == i {
            ki
        } else {
            (r[i][j] + r[j][i]) / (4.0 * ki)
        };
    }
    (k, angle)
}

fn level(psi: f64) -> M3 {
    transpose_any(&rodrigues([0.0, 0.0, 1.0], psi))
}

fn pose_attitude(index: usize, psi: f64) -> M3 {
    let a = Pose::ALL[index].expected_accel_mps2();
    let down = [-a[0] / ONE_G, -a[1] / ONE_G, -a[2] / ONE_G];
    let q = if down[2] < -0.999_999 {
        rodrigues([1.0, 0.0, 0.0], std::f64::consts::PI)
    } else {
        let axis = [-down[1], down[0], 0.0];
        let n = (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
        if n < 1e-12 {
            IDENTITY_NORM
        } else {
            rodrigues([axis[0] / n, axis[1] / n, 0.0], n.atan2(down[2]))
        }
    };
    mul_any(&q, &level(psi))
}

impl CalibrationUser {
    pub fn new(start_ms: u64) -> Self {
        Self {
            start_ms,
            turn_s: TURN_S,
            skip_pose: None,
        }
    }

    #[must_use]
    pub fn skipping(mut self, index: usize) -> Self {
        self.skip_pose = Some(index);
        self
    }

    pub fn duration_s(&self) -> f64 {
        let visited = Pose::ALL.len() - usize::from(self.skip_pose.is_some());
        visited as f64 * self.leg_s() - TRANSITION_S
    }

    fn leg_s(&self) -> f64 {
        TRANSITION_S + HOLD_S + self.turn_s + HOLD_S
    }

    fn attitude(&self, t_s: f64) -> M3 {
        let poses: Vec<usize> = (0..Pose::ALL.len())
            .filter(|p| Some(*p) != self.skip_pose)
            .collect();
        let t = t_s.max(0.0) + TRANSITION_S;
        let leg = (t / self.leg_s()).floor() as usize;
        let Some(&pose) = poses.get(leg) else {
            return pose_attitude(*poses.last().unwrap_or(&0), 0.0);
        };
        let u = t - leg as f64 * self.leg_s();
        if u < TRANSITION_S {
            let previous = if leg == 0 { pose } else { poses[leg - 1] };
            let (a, b) = (pose_attitude(previous, 0.0), pose_attitude(pose, 0.0));
            let (axis, angle) = axis_angle(&mul_any(&b, &transpose_any(&a)));
            let s = u / TRANSITION_S;
            let s = s * s * (3.0 - 2.0 * s);
            return mul_any(&rodrigues(axis, angle * s), &a);
        }
        let turned = u - TRANSITION_S - HOLD_S;
        if (0.0..self.turn_s).contains(&turned) {
            return pose_attitude(pose, std::f64::consts::TAU * turned / self.turn_s);
        }
        pose_attitude(pose, 0.0)
    }

    pub fn motion(&self, now_ms: u64) -> Motion {
        let t = (now_ms as f64 - self.start_ms as f64) / 1000.0;
        let r = self.attitude(t);
        let h = 0.005;
        let (p, m) = (self.attitude(t + h), self.attitude(t - h));
        let rdot: M3 =
            std::array::from_fn(|i| std::array::from_fn(|j| (p[i][j] - m[i][j]) / (2.0 * h)));
        let w = mul_any(&rdot, &transpose_any(&r));
        let gyro = [
            (w[1][2] - w[2][1]) / 2.0,
            (w[2][0] - w[0][2]) / 2.0,
            (w[0][1] - w[1][0]) / 2.0,
        ];
        let down = mul_vec_any(&r, [0.0, 0.0, 1.0]);
        Motion {
            body_from_ned_norm: r,
            accel_mps2: down.map(|d| -GRAVITY_MPS2 * d),
            gyro_rads: gyro,
        }
    }
}
