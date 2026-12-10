use crate::Vec3;
use crate::linalg;
use crate::undo::UT_PER_GAUSS_RATIO;

const LMA_DAMPING: f64 = 10.0;
const MAX_ITERATIONS: usize = 100;
const MIN_ITERATIONS: usize = 10;
const COST_THRESHOLD: f64 = 0.01;
const STEP_THRESHOLD: f64 = 0.001;
const INITIAL_COST: f64 = 1e30;
const INITIAL_DAMPING: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fit {
    pub offsets_ut: Vec3,
    pub diag_ratio: Vec3,
    pub offdiag_ratio: Vec3,
    pub radius_ut: f64,
    pub fitness_ut: f64,
    pub sphere_converged: bool,
    pub ellipsoid_converged: bool,
}

impl Fit {
    pub fn converged(&self) -> bool {
        self.sphere_converged && self.ellipsoid_converged
    }

    pub fn matrix_ratio(&self) -> [[f64; 3]; 3] {
        let (d, o) = (self.diag_ratio, self.offdiag_ratio);
        [[d[0], o[0], o[1]], [o[0], d[1], o[2]], [o[1], o[2], d[2]]]
    }

    pub fn correct_ut(&self, raw_ut: Vec3) -> Vec3 {
        linalg::mul_vec_any(
            &self.matrix_ratio(),
            linalg::sub_any(raw_ut, self.offsets_ut),
        )
    }
}

#[derive(Clone, Copy)]
struct Params {
    offset: Vec3,
    diag: Vec3,
    offdiag: Vec3,
    radius: f64,
}

struct Iteration {
    gradient_damping: f64,
    cost: f64,
    success: bool,
}

fn abc(diag: Vec3, offdiag: Vec3, offset: Vec3, s: Vec3) -> (f64, f64, f64) {
    let (dx, dy, dz) = (s[0] - offset[0], s[1] - offset[1], s[2] - offset[2]);
    (
        diag[0] * dx + offdiag[0] * dy + offdiag[1] * dz,
        offdiag[0] * dx + diag[1] * dy + offdiag[2] * dz,
        offdiag[1] * dx + offdiag[2] * dy + diag[2] * dz,
    )
}

fn decide<const N: usize>(
    result: &mut Iteration,
    fit1: f64,
    fit2: f64,
    mut fit1_params: [f64; N],
    fit2_params: [f64; N],
) -> Option<[f64; N]> {
    let mut fitness = result.cost;
    if fit1 > result.cost && fit2 > result.cost {
        result.gradient_damping *= LMA_DAMPING;
    } else if fit2 < result.cost && fit2 < fit1 {
        result.gradient_damping /= LMA_DAMPING;
        fit1_params = fit2_params;
        fitness = fit2;
    } else if fit1 < result.cost {
        fitness = fit1;
    }
    if fitness.is_finite() && fitness <= result.cost {
        result.cost = fitness;
        result.success = true;
        Some(fit1_params)
    } else {
        result.success = false;
        None
    }
}

fn steps<const N: usize>(
    jtj: &[[f64; N]; N],
    jtfi: &[f64; N],
    params: [f64; N],
    damping: f64,
) -> Option<([f64; N], [f64; N])> {
    let mut a = *jtj;
    let mut b = *jtj;
    for i in 0..N {
        a[i][i] += damping;
        b[i][i] += damping / LMA_DAMPING;
    }
    let a = linalg::invert_any(&a)?;
    let b = linalg::invert_any(&b)?;
    let (mut p1, mut p2) = (params, params);
    for row in 0..N {
        for col in 0..N {
            p1[row] -= jtfi[col] * a[row][col];
            p2[row] -= jtfi[col] * b[row][col];
        }
    }
    Some((p1, p2))
}

#[allow(clippy::needless_range_loop, reason = "index loops as in the C++")]
fn sphere_iteration(samples: &[Vec3], params: &mut Params, result: &mut Iteration) {
    let n = samples.len() as f64;
    let mut jtj = [[0.0f64; 4]; 4];
    let mut jtfi = [0.0f64; 4];
    for &s in samples {
        let (a, b, c) = abc(params.diag, params.offdiag, params.offset, s);
        let length = (a * a + b * b + c * c).sqrt();
        let (d, o) = (params.diag, params.offdiag);
        let jac = [
            1.0,
            (d[0] * a + o[0] * b + o[1] * c) / length,
            (o[0] * a + d[1] * b + o[2] * c) / length,
            (o[1] * a + o[2] * b + d[2] * c) / length,
        ];
        let residual = params.radius - length;
        for i in 0..4 {
            for j in 0..4 {
                jtj[i][j] += jac[i] * jac[j];
            }
            jtfi[i] += jac[i] * residual;
        }
    }
    for i in 0..4 {
        for j in 0..i {
            let m = (jtj[i][j] + jtj[j][i]) * 0.5;
            jtj[i][j] = m;
            jtj[j][i] = m;
        }
    }
    let current = [
        params.radius,
        params.offset[0],
        params.offset[1],
        params.offset[2],
    ];
    let Some((p1, p2)) = steps(&jtj, &jtfi, current, result.gradient_damping) else {
        result.success = false;
        return;
    };
    let (mut fit1, mut fit2) = (0.0f64, 0.0f64);
    for &s in samples {
        let (a, b, c) = abc(params.diag, params.offdiag, [p1[1], p1[2], p1[3]], s);
        let r = p1[0] - (a * a + b * b + c * c).sqrt();
        fit1 += r * r;
        let (a, b, c) = abc(params.diag, params.offdiag, [p2[1], p2[2], p2[3]], s);
        let r = p2[0] - (a * a + b * b + c * c).sqrt();
        fit2 += r * r;
    }
    let fit1 = fit1.sqrt() / n;
    let fit2 = fit2.sqrt() / n;
    if let Some(p) = decide(result, fit1, fit2, p1, p2) {
        params.radius = p[0];
        params.offset = [p[1], p[2], p[3]];
    }
}

#[allow(clippy::needless_range_loop, reason = "index loops as in the C++")]
fn ellipsoid_iteration(samples: &[Vec3], params: &mut Params, result: &mut Iteration) {
    let n = samples.len() as f64;
    let mut jtj = [[0.0f64; 9]; 9];
    let mut jtfi = [0.0f64; 9];
    let (mut fit1, mut fit2) = (0.0f64, 0.0f64);
    for &s in samples {
        let (a, b, c) = abc(params.diag, params.offdiag, params.offset, s);
        let length = (a * a + b * b + c * c).sqrt();
        let residual = params.radius - length;
        fit1 += residual * residual;
        let (d, o, off) = (params.diag, params.offdiag, params.offset);
        let (dx, dy, dz) = (s[0] - off[0], s[1] - off[1], s[2] - off[2]);
        let jac = [
            (d[0] * a + o[0] * b + o[1] * c) / length,
            (o[0] * a + d[1] * b + o[2] * c) / length,
            (o[1] * a + o[2] * b + d[2] * c) / length,
            -(dx * a) / length,
            -(dy * b) / length,
            -(dz * c) / length,
            -(dy * a + dx * b) / length,
            -(dz * a + dx * c) / length,
            -(dz * b + dy * c) / length,
        ];
        for i in 0..9 {
            for j in 0..9 {
                jtj[i][j] += jac[i] * jac[j];
            }
            jtfi[i] += jac[i] * residual;
        }
    }
    let (d, o, off) = (params.diag, params.offdiag, params.offset);
    let current = [off[0], off[1], off[2], d[0], d[1], d[2], o[0], o[1], o[2]];
    let Some((p1, p2)) = steps(&jtj, &jtfi, current, result.gradient_damping) else {
        result.success = false;
        return;
    };
    for &s in samples {
        let (a, b, c) = abc(
            [p1[3], p1[4], p1[5]],
            [p1[6], p1[7], p1[8]],
            [p1[0], p1[1], p1[2]],
            s,
        );
        let r = params.radius - (a * a + b * b + c * c).sqrt();
        fit1 += r * r;
        let (a, b, c) = abc(
            [p2[3], p2[4], p2[5]],
            [p2[6], p2[7], p2[8]],
            [p2[0], p2[1], p2[2]],
            s,
        );
        let r = params.radius - (a * a + b * b + c * c).sqrt();
        fit2 += r * r;
    }
    let fit1 = fit1.sqrt() / n;
    let fit2 = fit2.sqrt() / n;
    if let Some(p) = decide(result, fit1, fit2, p1, p2) {
        params.offset = [p[0], p[1], p[2]];
        params.diag = [p[3], p[4], p[5]];
        params.offdiag = [p[6], p[7], p[8]];
    }
}

fn lm_mag_fit(samples: &[Vec3], params: &mut Params, full_ellipsoid: bool) -> bool {
    let mut iter = Iteration {
        gradient_damping: INITIAL_DAMPING,
        cost: INITIAL_COST,
        success: true,
    };
    for i in 0..MAX_ITERATIONS {
        if full_ellipsoid {
            ellipsoid_iteration(samples, params, &mut iter);
        } else {
            sphere_iteration(samples, params, &mut iter);
        }
        if iter.success
            && params.radius.is_finite()
            && i > MIN_ITERATIONS
            && (iter.cost < COST_THRESHOLD || iter.gradient_damping < STEP_THRESHOLD)
        {
            return true;
        }
    }
    false
}

pub fn fit(samples_ut: &[Vec3], initial_radius_ut: f64) -> Fit {
    let samples: Vec<Vec3> = samples_ut
        .iter()
        .map(|s| {
            [
                s[0] / UT_PER_GAUSS_RATIO,
                s[1] / UT_PER_GAUSS_RATIO,
                s[2] / UT_PER_GAUSS_RATIO,
            ]
        })
        .collect();
    let mut p = Params {
        offset: [0.0; 3],
        diag: [1.0; 3],
        offdiag: [0.0; 3],
        radius: initial_radius_ut / UT_PER_GAUSS_RATIO,
    };
    let (mut sphere_converged, mut ellipsoid_converged) = (false, false);
    if !samples.is_empty() {
        sphere_converged = lm_mag_fit(&samples, &mut p, false);
        if sphere_converged {
            ellipsoid_converged = lm_mag_fit(&samples, &mut p, true);
        }
    }
    let mut result = Fit {
        offsets_ut: [
            p.offset[0] * UT_PER_GAUSS_RATIO,
            p.offset[1] * UT_PER_GAUSS_RATIO,
            p.offset[2] * UT_PER_GAUSS_RATIO,
        ],
        diag_ratio: p.diag,
        offdiag_ratio: p.offdiag,
        radius_ut: p.radius * UT_PER_GAUSS_RATIO,
        fitness_ut: f64::NAN,
        sphere_converged,
        ellipsoid_converged,
    };
    if !samples_ut.is_empty() {
        let sum: f64 = samples_ut
            .iter()
            .map(|&s| {
                let e = result.radius_ut - linalg::norm_any(result.correct_ut(s));
                e * e
            })
            .sum();
        result.fitness_ut = (sum / samples_ut.len() as f64).sqrt();
    }
    result
}
