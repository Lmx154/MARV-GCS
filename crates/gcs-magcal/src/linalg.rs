use crate::Vec3;

pub type Mat3 = [[f64; 3]; 3];

pub fn mul_vec_any(m_any: &Mat3, v_any: Vec3) -> Vec3 {
    [
        m_any[0][0] * v_any[0] + m_any[0][1] * v_any[1] + m_any[0][2] * v_any[2],
        m_any[1][0] * v_any[0] + m_any[1][1] * v_any[1] + m_any[1][2] * v_any[2],
        m_any[2][0] * v_any[0] + m_any[2][1] * v_any[1] + m_any[2][2] * v_any[2],
    ]
}

pub fn sub_any(a_any: Vec3, b_any: Vec3) -> Vec3 {
    [
        a_any[0] - b_any[0],
        a_any[1] - b_any[1],
        a_any[2] - b_any[2],
    ]
}

pub fn add_any(a_any: Vec3, b_any: Vec3) -> Vec3 {
    [
        a_any[0] + b_any[0],
        a_any[1] + b_any[1],
        a_any[2] + b_any[2],
    ]
}

pub fn dot_any(a_any: Vec3, b_any: Vec3) -> f64 {
    a_any[0] * b_any[0] + a_any[1] * b_any[1] + a_any[2] * b_any[2]
}

pub fn norm_any(a_any: Vec3) -> f64 {
    dot_any(a_any, a_any).sqrt()
}

#[allow(
    clippy::needless_range_loop,
    reason = "index loops are the plain form of the factorisation"
)]
pub fn is_positive_definite(m_any: &Mat3) -> bool {
    let mut l = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..=i {
            let mut s = m_any[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if !s.is_finite() || s <= 0.0 {
                    return false;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    true
}

#[allow(
    clippy::needless_range_loop,
    reason = "index loops are the plain form of the elimination"
)]
pub fn invert_any<const N: usize>(m_any: &[[f64; N]; N]) -> Option<[[f64; N]; N]> {
    let mut a = *m_any;
    let mut inv = [[0.0f64; N]; N];
    for (i, row) in inv.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    for col in 0..N {
        let mut pivot = col;
        for row in col + 1..N {
            if a[row][col].abs() > a[pivot][col].abs() {
                pivot = row;
            }
        }
        let p = a[pivot][col];
        if p == 0.0 || !p.is_finite() {
            return None;
        }
        a.swap(col, pivot);
        inv.swap(col, pivot);
        for k in 0..N {
            a[col][k] /= p;
            inv[col][k] /= p;
        }
        for row in 0..N {
            if row != col {
                let f = a[row][col];
                if f != 0.0 {
                    for k in 0..N {
                        a[row][k] -= f * a[col][k];
                        inv[row][k] -= f * inv[col][k];
                    }
                }
            }
        }
    }
    if inv.iter().flatten().all(|v| v.is_finite()) {
        Some(inv)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[allow(
        clippy::needless_range_loop,
        reason = "index loops check the product element by element"
    )]
    fn inverse_times_matrix_is_identity() {
        let m = [
            [4.0, 1.0, 0.5, 0.0],
            [1.0, 3.0, 0.2, 0.1],
            [0.5, 0.2, 2.0, 0.3],
            [0.0, 0.1, 0.3, 1.0],
        ];
        let inv = invert_any(&m).unwrap();
        for i in 0..4 {
            for j in 0..4 {
                let s: f64 = (0..4).map(|k| m[i][k] * inv[k][j]).sum();
                assert!((s - if i == j { 1.0 } else { 0.0 }).abs() < 1e-12);
            }
        }
        assert!(invert_any(&[[1.0, 2.0], [2.0, 4.0]]).is_none());
    }

    #[test]
    fn positive_definite_test() {
        assert!(is_positive_definite(&[
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0]
        ]));
        assert!(!is_positive_definite(&[
            [1.0, 2.0, 0.0],
            [2.0, 1.0, 0.0],
            [0.0, 0.0, 1.0]
        ]));
        assert!(!is_positive_definite(&[
            [1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0]
        ]));
    }
}
