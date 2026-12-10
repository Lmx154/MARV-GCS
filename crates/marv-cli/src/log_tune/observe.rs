use super::analysis::{AXES, Frf, GainValue, SAT_BITS, SpanReport};
use super::events::Stat;
use super::settings::{Id, Settings};

fn ms(s: f64) -> String {
    format!("{:.0} ms", s * 1e3)
}

fn range(st: &Stat, scale: f64, dec: usize) -> String {
    format!(
        "{:.dec$}-{:.dec$}",
        st.min_meas * scale,
        st.max_meas * scale
    )
}

fn z(v: f64) -> f64 {
    if v.abs() < 5e-5 { 0.0 } else { v }
}

fn rate_gain_name(axis: usize) -> &'static str {
    ["ATC_RAT_RLL_P", "ATC_RAT_PIT_P", "ATC_RAT_YAW_P"][axis]
}

pub fn observations(rep: &SpanReport, st: &Settings) -> Vec<String> {
    let mut o = Vec::new();
    for (a, name) in AXES.iter().enumerate() {
        let ax = &rep.axes[a];
        if let Some(r) = &ax.response {
            let lag = r.lag_s.map(|l| {
                format!(
                    "cross-correlation lag {} (n = {}, {} ms)",
                    ms(l.median_meas),
                    l.n,
                    range(&l, 1e3, 0)
                )
            });
            match (&r.dead_s, &r.tau_s) {
                (Some(d), Some(t)) => o.push(format!(
                    "{name}: achieved rate follows the target with {} dead time ({} ms) and a {} first-order time constant ({} ms) (first-order-plus-dead-time fit, n = {} of {} events, R2 median {}); {}",
                    ms(d.median_meas),
                    range(d, 1e3, 0),
                    ms(t.median_meas),
                    range(t, 1e3, 0),
                    r.fit_used,
                    r.n,
                    r.fit_r2.map_or("n/a".to_string(), |v| format!("{:.2}", v.median_meas)),
                    lag.unwrap_or_else(|| "no cross-correlation lag".to_string())
                )),
                _ => o.push(format!(
                    "{name}: {}; the first-order fit passed the quality gate (R2 >= FIT_MIN_R2, not on a search limit) on 0 of {} events",
                    lag.unwrap_or_else(|| "no cross-correlation lag".to_string()),
                    r.n
                )),
            }
            if let Some(p) = &r.peak_ratio {
                o.push(format!(
                    "{name}: achieved rate peaks at {:.0} % of the target peak in the first lobe (median, n = {}, {} %)",
                    100.0 * p.median_meas,
                    p.n,
                    range(p, 100.0, 0)
                ));
            }
            if let Some(v) = &r.overshoot_pct {
                o.push(format!(
                    "{name}: overshoot of a held target {:.1} % (median, n = {} held events, {} %)",
                    v.median_meas,
                    v.n,
                    range(v, 1.0, 1)
                ));
            }
        } else if let Some(why) = &ax.response_skipped {
            o.push(format!("{name}: response measures not made ({why})"));
        }
        match &ax.frf {
            Some(Frf::Done(f)) => match &f.f3 {
                Ok(f3) => o.push(format!(
                    "{name}: the rate response (achieved over target) falls 3 dB at {:.2} Hz with {:.0} deg phase lag there (coherence >= {}; {} segments; gain error about {:.0} % 1-sigma)",
                    f3.freq_hz,
                    f3.phase_lag_deg,
                    st.get_meas(Id::Coherence),
                    f.segments,
                    100.0 * f3.gain_err_ratio
                )),
                Err(why) => o.push(format!("{name}: frequency response measured, -3 dB point not found: {why}")),
            },
            Some(Frf::Insufficient(why)) => o.push(format!("{name}: frequency response: {why}")),
            None => {}
        }
        if let Some(t) = &ax.terms {
            if let Ok(hf) = &t.hf {
                let ratio = if hf.rms_p_nm > 0.0 && hf.rms_d_nm > 0.0 {
                    format!(
                        ", {:.1}x the P term ({:.4} N.m)",
                        hf.rms_d_nm / hf.rms_p_nm,
                        hf.rms_p_nm
                    )
                } else {
                    format!(" (P term {:.4} N.m)", hf.rms_p_nm)
                };
                o.push(format!(
                    "{name}: D torque above {} Hz is {:.4} N.m rms{ratio} (whole airborne time, {} segments of {} samples)",
                    st.get_meas(Id::HfSplit),
                    hf.rms_d_nm,
                    hf.segments,
                    st.count(Id::NoiseSeg)
                ));
            }
            if let Some(h) = &t.hover {
                o.push(format!(
                    "{name}: in hover-like flight ({:.1} s) the mean I term (trim) is {:.4} N.m; rms P {:.4}, I {:.4}, D {:.4} N.m",
                    h.duration_s, z(h.mean_i_nm), h.rms_p_nm, h.rms_i_nm, h.rms_d_nm
                ));
            }
            if let (Some(implied), Some(g)) = (&t.implied_kp, &rep.gains)
                && let Some(GainValue {
                    value_meas: Some(v),
                    ..
                }) = g.values.iter().find(|g| g.name == rate_gain_name(a))
            {
                o.push(format!(
                    "{name}: the P term implies a gain of {:.4} N.m/(rad/s) (n = {} steps) against {} = {v:.4} in force",
                    implied.kp_nm_per_rads,
                    implied.steps,
                    rate_gain_name(a)
                ));
            }
        }
    }
    if let Some(sat) = &rep.saturation {
        let per: Vec<String> = SAT_BITS
            .iter()
            .zip(sat.bits_frac)
            .map(|(n, f)| format!("{n} {:.2} %", 100.0 * f))
            .collect();
        o.push(format!(
            "demand saturated (any DMD.Sat bit) in {:.2} % of the {} airborne DMD records ({})",
            100.0 * sat.any_frac,
            sat.records,
            per.join(", ")
        ));
    }
    if let Ok(n) = &rep.noise {
        for (a, name) in AXES.iter().enumerate() {
            if let Some(p) = n.axes[a].peaks.first() {
                let near = p
                    .matches
                    .iter()
                    .map(|m| {
                        format!(
                            "h{} of line {} ({:.0}-{:.0} Hz)",
                            m.harmonic, m.line, m.lo_hz, m.hi_hz
                        )
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
                o.push(format!(
                    "gyro {name}: dominant peak {:.1} Hz ({:.4} rad/s rms in the band, whole airborne time), {}",
                    p.freq_hz,
                    p.rms_meas,
                    if near.is_empty() {
                        "inside no rotor harmonic range".to_string()
                    } else {
                        format!("inside {near}")
                    }
                ));
            }
        }
    }
    if let Some(f) = rep.notch_on_frac {
        o.push(format!(
            "RPM notch: NTCH.On is set in {:.0} % of the airborne steps{}",
            100.0 * f,
            rep.notch_param_meas.map_or(String::new(), |v| format!(
                "; RPM_NOTCH_EN = {v} in force at arming"
            ))
        ));
    }
    o
}
