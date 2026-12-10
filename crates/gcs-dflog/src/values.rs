use crate::flight_report::{Flight, FlightReport, MotorFit, MotorFitResult};
use crate::vibration::{FilteredShare, IntervalKind};

#[derive(Clone, Debug, PartialEq)]
pub struct WeightedStat {
    pub mean_meas: f64,
    pub min_meas: f64,
    pub max_meas: f64,
    pub flights: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ThrustValue {
    pub k2_n_per_rads2: f64,
    pub flights_min_n_per_rads2: f64,
    pub flights_max_n_per_rads2: f64,
    pub flights: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct HoverValues {
    pub flights: usize,
    pub stick: Option<WeightedStat>,
    pub collective_fraction: Option<WeightedStat>,
    pub volts_min_lowest_v: Option<f64>,
    pub volts_min_highest_v: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OneGValues {
    pub samples: u64,
    pub raw_frac: f64,
    pub filtered: Vec<FilteredShare>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ValuesSupported {
    pub thrust: Option<ThrustValue>,
    pub line: Option<MotorFitResult>,
    pub hover: HoverValues,
    pub one_g: Option<OneGValues>,
}

impl ValuesSupported {
    pub(crate) fn empty() -> ValuesSupported {
        ValuesSupported {
            thrust: None,
            line: None,
            hover: HoverValues {
                flights: 0,
                stick: None,
                collective_fraction: None,
                volts_min_lowest_v: None,
                volts_min_highest_v: None,
            },
            one_g: None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LineSpeed {
    pub speed_rads: f64,
    pub extrapolated: bool,
}

pub fn line_speed(fit: &MotorFit, level_meas: f64) -> LineSpeed {
    LineSpeed {
        speed_rads: fit.a_rads + fit.b_rads_per_meas * level_meas,
        extrapolated: level_meas < fit.level_min_meas || level_meas > fit.level_max_meas,
    }
}

fn weighted(flights: &[&Flight], value: impl Fn(&Flight) -> Option<f64>) -> Option<WeightedStat> {
    let (mut sum, mut weight, mut n) = (0.0, 0.0, 0);
    let (mut min, mut max) = (f64::INFINITY, f64::NEG_INFINITY);
    for f in flights {
        let Some(v) = value(f) else { continue };
        let w = (f.end_us - f.start_us) as f64;
        sum += v * w;
        weight += w;
        n += 1;
        min = min.min(v);
        max = max.max(v);
    }
    (n > 0 && weight > 0.0).then(|| WeightedStat {
        mean_meas: sum / weight,
        min_meas: min,
        max_meas: max,
        flights: n,
    })
}

pub(crate) fn values_of(r: &FlightReport) -> ValuesSupported {
    let flights: Vec<&Flight> = r.windows.iter().flat_map(|w| &w.flights).collect();
    let thrust = r.identification.thrust.as_ref().and_then(|t| {
        t.k2_n_per_rads2.map(|k2| ThrustValue {
            k2_n_per_rads2: k2,
            flights_min_n_per_rads2: t.flights_min_n_per_rads2,
            flights_max_n_per_rads2: t.flights_max_n_per_rads2,
            flights: t.per_flight_n_per_rads2.len(),
        })
    });
    let volts: Vec<f64> = flights.iter().filter_map(|f| f.volts_min_v).collect();
    let hover = HoverValues {
        flights: flights.len(),
        stick: weighted(&flights, |f| f.stick_mean_norm),
        collective_fraction: weighted(&flights, |f| f.collective_frac),
        volts_min_lowest_v: volts.iter().copied().reduce(f64::min),
        volts_min_highest_v: volts.iter().copied().reduce(f64::max),
    };
    let ivs: Vec<_> = r
        .vibration
        .intervals
        .iter()
        .filter(|v| v.kind == IntervalKind::Flight && v.samples > 0)
        .filter_map(|v| v.one_g.as_ref().map(|g| (v.samples as f64, g)))
        .collect();
    let total: f64 = ivs.iter().map(|(n, _)| n).sum();
    let one_g = (total > 0.0).then(|| OneGValues {
        samples: total as u64,
        raw_frac: ivs.iter().map(|(n, g)| n * g.raw_frac).sum::<f64>() / total,
        filtered: ivs[0]
            .1
            .filtered
            .iter()
            .enumerate()
            .map(|(i, share)| FilteredShare {
                cutoff_hz: share.cutoff_hz,
                share_frac: ivs
                    .iter()
                    .map(|(n, g)| n * g.filtered[i].share_frac)
                    .sum::<f64>()
                    / total,
            })
            .collect(),
    });
    ValuesSupported {
        thrust,
        line: r.identification.pooled.clone(),
        hover,
        one_g,
    }
}
