use crate::Vec3;
use crate::pose::{Pose, recognise};

pub const SECTORS: usize = 12;
pub const SECTOR_DEG: f64 = 360.0 / SECTORS as f64;
pub const MAX_STEP_S: f64 = 0.5;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ring {
    visited: u16,
    angle_rad: f64,
}

impl Ring {
    pub fn visited_mask(&self) -> u16 {
        self.visited
    }

    pub fn is_visited(&self, sector: usize) -> bool {
        sector < SECTORS && self.visited & (1 << sector) != 0
    }

    pub fn visited_count(&self) -> usize {
        self.visited.count_ones() as usize
    }

    pub fn is_complete(&self) -> bool {
        self.visited_count() == SECTORS
    }

    fn sector_of(angle_rad: f64) -> i64 {
        (angle_rad.to_degrees() / SECTOR_DEG).floor() as i64
    }

    fn mark_here(&mut self) {
        let s = Self::sector_of(self.angle_rad).rem_euclid(SECTORS as i64);
        self.visited |= 1 << s;
    }

    fn advance(&mut self, delta_rad: f64) {
        let from = Self::sector_of(self.angle_rad);
        self.angle_rad += delta_rad;
        let to = Self::sector_of(self.angle_rad);
        for s in from.min(to)..=from.max(to) {
            self.visited |= 1 << s.rem_euclid(SECTORS as i64);
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Update {
    pub pose: Option<Pose>,
    pub completed: Option<Pose>,
}

#[derive(Clone, Debug, Default)]
pub struct TurnTracker {
    rings: [Ring; 6],
    previous: Option<(u64, Pose)>,
    last_pose: Option<Pose>,
}

impl TurnTracker {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn ring(&self, pose: Pose) -> &Ring {
        &self.rings[pose.index()]
    }

    pub fn is_complete(&self, pose: Pose) -> bool {
        self.ring(pose).is_complete()
    }

    pub fn all_complete(&self) -> bool {
        self.rings.iter().all(Ring::is_complete)
    }

    pub fn incomplete(&self) -> Vec<Pose> {
        Pose::ALL
            .into_iter()
            .filter(|&p| !self.is_complete(p))
            .collect()
    }

    pub fn update(&mut self, time_usec: u64, accel_mps2: Vec3, gyro_rads: Vec3) -> Update {
        let pose = recognise(accel_mps2);
        let mut completed = None;
        if let Some(p) = pose {
            if let Some(last) = self.last_pose
                && last != p
                && !self.rings[last.index()].is_complete()
            {
                self.rings[last.index()] = Ring::default();
            }
            self.last_pose = Some(p);
            let was_complete = self.rings[p.index()].is_complete();
            if !was_complete {
                let norm = (accel_mps2[0] * accel_mps2[0]
                    + accel_mps2[1] * accel_mps2[1]
                    + accel_mps2[2] * accel_mps2[2])
                    .sqrt();
                if let Some((t_prev, p_prev)) = self.previous
                    && p_prev == p
                    && norm > 0.0
                    && time_usec > t_prev
                {
                    let dt = (time_usec - t_prev) as f64 * 1e-6;
                    if dt <= MAX_STEP_S {
                        let rate = -(gyro_rads[0] * accel_mps2[0]
                            + gyro_rads[1] * accel_mps2[1]
                            + gyro_rads[2] * accel_mps2[2])
                            / norm;
                        if rate.is_finite() {
                            self.rings[p.index()].advance(rate * dt);
                        }
                    }
                }
                self.rings[p.index()].mark_here();
                if self.rings[p.index()].is_complete() {
                    completed = Some(p);
                }
            }
        }
        self.previous = pose.map(|p| (time_usec, p));
        Update { pose, completed }
    }
}
