use crate::Vec3;

pub const ONE_G: f64 = 9.80665;
pub const POSE_TOLERANCE_MPS2: f64 = 5.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Pose {
    Level,
    UpsideDown,
    NoseDown,
    NoseUp,
    LeftSideDown,
    RightSideDown,
}

impl Pose {
    pub const ALL: [Pose; 6] = [
        Pose::Level,
        Pose::UpsideDown,
        Pose::NoseDown,
        Pose::NoseUp,
        Pose::LeftSideDown,
        Pose::RightSideDown,
    ];

    pub fn index(self) -> usize {
        match self {
            Pose::Level => 0,
            Pose::UpsideDown => 1,
            Pose::NoseDown => 2,
            Pose::NoseUp => 3,
            Pose::LeftSideDown => 4,
            Pose::RightSideDown => 5,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Pose::Level => "level",
            Pose::UpsideDown => "upside down",
            Pose::NoseDown => "nose down",
            Pose::NoseUp => "nose up",
            Pose::LeftSideDown => "left side down",
            Pose::RightSideDown => "right side down",
        }
    }

    pub fn expected_accel_mps2(self) -> Vec3 {
        match self {
            Pose::Level => [0.0, 0.0, -ONE_G],
            Pose::UpsideDown => [0.0, 0.0, ONE_G],
            Pose::NoseDown => [-ONE_G, 0.0, 0.0],
            Pose::NoseUp => [ONE_G, 0.0, 0.0],
            Pose::LeftSideDown => [0.0, ONE_G, 0.0],
            Pose::RightSideDown => [0.0, -ONE_G, 0.0],
        }
    }

    pub fn matches(self, accel_mps2: Vec3) -> bool {
        let e = self.expected_accel_mps2();
        (0..3).all(|i| (accel_mps2[i] - e[i]).abs() < POSE_TOLERANCE_MPS2)
    }
}

impl std::fmt::Display for Pose {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.name())
    }
}

pub fn recognise(accel_mps2: Vec3) -> Option<Pose> {
    let mut best: Option<(Pose, f64)> = None;
    for pose in Pose::ALL {
        if !pose.matches(accel_mps2) {
            continue;
        }
        let e = pose.expected_accel_mps2();
        let d2: f64 = (0..3).map(|i| (accel_mps2[i] - e[i]).powi(2)).sum();
        if best.is_none_or(|(_, b)| d2 < b) {
            best = Some((pose, d2));
        }
    }
    best.map(|(p, _)| p)
}
