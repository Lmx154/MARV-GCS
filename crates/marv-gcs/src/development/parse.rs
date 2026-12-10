#[derive(Debug, Clone, PartialEq)]
pub struct Status {
    pub motors_per_s: f64,
    pub rtt_us_meas: Option<f64>,
    pub ned_m: [f64; 3],
    pub levels_count: Vec<f64>,
    pub armed_looking: bool,
    pub bad_bytes: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Summary {
    pub duration_s: f64,
    pub motors_mean_per_s: f64,
    pub motors_min_per_s: f64,
    pub rtt_p50_us_meas: f64,
    pub rtt_p95_us_meas: f64,
    pub rtt_max_us_meas: f64,
    pub bad_bytes: u64,
    pub max_height_m: f64,
    pub armed_time_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct EnvReport {
    pub mass_kg_meas: f64,
    pub card_kg_meas: f64,
    pub payload_kg_meas: f64,
    pub thrust_gain_ratio: f64,
    pub wind_mps: f64,
    pub wind_from_deg: f64,
    pub gust_mps: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Line {
    Status(Status),
    Settling { before_rc_s: f64 },
    Ready,
    Env(EnvReport),
    Summary(Summary),
    Text(String),
}

pub fn classify(line: &str) -> Line {
    let line = line.trim_end();
    if let Some(summary) = parse_summary(line) {
        Line::Summary(summary)
    } else if let Some(status) = parse_status(line) {
        Line::Status(status)
    } else if let Some(before_rc_s) = parse_settling_s(line) {
        Line::Settling { before_rc_s }
    } else if line.trim() == "hil: ready" {
        Line::Ready
    } else if let Some(env) = parse_env(line) {
        Line::Env(env)
    } else {
        Line::Text(line.to_string())
    }
}

fn number(text: &str) -> Option<f64> {
    text.trim().parse::<f64>().ok().filter(|v| v.is_finite())
}

fn fields(line: &str) -> Option<Vec<&str>> {
    let rest = line.trim().strip_prefix("hil:")?;
    Some(rest.split('|').map(str::trim).collect())
}

fn value<'a>(field: &'a str, prefix: &str, suffix: &str) -> Option<&'a str> {
    Some(field.strip_prefix(prefix)?.strip_suffix(suffix)?.trim())
}

pub fn parse_settling_s(line: &str) -> Option<f64> {
    let rest = line.trim().strip_prefix("hil: settling")?;
    number(rest.trim().strip_suffix("s before RC")?)
}

pub fn parse_status(line: &str) -> Option<Status> {
    let parts = fields(line)?;
    let [motors, rtt, plant, levels, armed, bad] = parts.as_slice() else {
        return None;
    };
    let motors_per_s = number(value(motors, "motors", "/s")?)?;
    let rtt_us_meas = number(value(rtt, "rtt", "us")?);
    let ned = value(plant, "plant NED", "m")?;
    let mut ned = ned.split_whitespace().map(number);
    let ned_m = [ned.next()??, ned.next()??, ned.next()??];
    if ned.next().is_some() {
        return None;
    }
    let inside = value(levels, "levels [", "]")?;
    let levels_count = inside
        .split(',')
        .map(number)
        .collect::<Option<Vec<f64>>>()?;
    let armed_looking = match armed.strip_prefix("armed-looking")?.trim() {
        "true" => true,
        "false" => false,
        _ => return None,
    };
    let bad_bytes = bad.strip_prefix("bad bytes")?.trim().parse().ok()?;
    Some(Status {
        motors_per_s,
        rtt_us_meas,
        ned_m,
        levels_count,
        armed_looking,
        bad_bytes,
    })
}

pub fn parse_summary(line: &str) -> Option<Summary> {
    let parts = fields(line)?;
    let [head, duration, motors, rtt, bad, height, armed] = parts.as_slice() else {
        return None;
    };
    if head.trim() != "summary" {
        return None;
    }
    let duration_s = number(value(duration, "duration", "s")?)?;
    let motors = value(motors, "motors", "/s")?;
    let motors = motors.strip_prefix("mean")?;
    let (mean, min) = motors.split_once("/s min")?;
    let rtt = value(rtt, "rtt p50", "us")?;
    let (p50, rest) = rtt.split_once("us p95")?;
    let (p95, max) = rest.split_once("us max")?;
    Some(Summary {
        duration_s,
        motors_mean_per_s: number(mean)?,
        motors_min_per_s: number(min)?,
        rtt_p50_us_meas: number(p50)?,
        rtt_p95_us_meas: number(p95)?,
        rtt_max_us_meas: number(max)?,
        bad_bytes: bad.strip_prefix("bad bytes")?.trim().parse().ok()?,
        max_height_m: number(value(height, "max height", "m")?)?,
        armed_time_s: number(value(armed, "armed time", "s")?)?,
    })
}

pub fn parse_env(line: &str) -> Option<EnvReport> {
    let parts = fields(line)?;
    let [head, mass, thrust, wind, gust] = parts.as_slice() else {
        return None;
    };
    if head.trim() != "env" {
        return None;
    }
    let mass = mass.strip_prefix("mass")?.trim();
    let (total, rest) = mass.split_once("kg (card")?;
    let (card, rest) = rest.split_once("kg, payload")?;
    let payload = rest.strip_suffix("kg)")?;
    let (speed, from) = value(wind, "wind", "deg")?.split_once("m/s from")?;
    Some(EnvReport {
        mass_kg_meas: number(total)?,
        card_kg_meas: number(card)?,
        payload_kg_meas: number(payload)?,
        thrust_gain_ratio: number(thrust.strip_prefix("thrust gain")?)?,
        wind_mps: number(speed)?,
        wind_from_deg: number(from)?,
        gust_mps: number(value(gust, "gust", "m/s")?)?,
    })
}

pub fn card_mass_kg_meas(text: &str) -> Option<f64> {
    let mut in_mass = false;
    for line in text.lines().map(str::trim) {
        if line.starts_with('[') {
            in_mass = line == "[mass]";
            continue;
        }
        let Some(rest) = line.strip_prefix("mass") else {
            continue;
        };
        let Some(rest) = rest.trim_start().strip_prefix('=') else {
            continue;
        };
        if !in_mass {
            continue;
        }
        let (_, after) = rest.split_once("v =")?;
        let end = after.find([',', '}']).unwrap_or(after.len());
        return number(&after[..end]).filter(|kg| *kg > 0.0);
    }
    None
}

pub fn hover_learned_n(text: &str) -> Option<f64> {
    let rest = text.trim().strip_prefix("HOVREF ")?;
    let (newtons, rest) = rest.split_once(" N (lvl ")?;
    rest.ends_with(") learned").then_some(())?;
    number(newtons)
}

pub fn hover_notice(text: &str) -> Option<String> {
    let text = text.trim();
    let rest = text.strip_prefix("HOVREF ")?;
    if let Some(newtons) = hover_learned_n(text) {
        return Some(format!(
            "Learned while hovering, adopted at disarm: hovering takes {newtons:.1} N (the weight of {:.3} kg). \
             The drone uses it from now on.",
            newtons / super::GRAVITY_MPS2
        ));
    }
    if rest == "saved" {
        return Some("The learned value was saved to the board's memory.".to_string());
    }
    if rest.starts_with("not stored") || rest.starts_with("not saved") {
        return Some(
            "Not saved to the board's memory (the HIL image never writes its settings): it is used until the board \
             restarts."
                .to_string(),
        );
    }
    Some(format!("Hover reference: {rest}"))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Health {
    Good,
    Fair,
    Bad,
}

const RATE_GOOD: f64 = 500.0;
const RATE_FAIR: f64 = 250.0;
const DELAY_GOOD_US: f64 = 8000.0;
const DELAY_FAIR_US: f64 = 15000.0;

pub fn rate_health(per_s: f64) -> Health {
    if per_s >= RATE_GOOD {
        Health::Good
    } else if per_s >= RATE_FAIR {
        Health::Fair
    } else {
        Health::Bad
    }
}

pub fn delay_health(us_meas: f64) -> Health {
    if us_meas <= DELAY_GOOD_US {
        Health::Good
    } else if us_meas <= DELAY_FAIR_US {
        Health::Fair
    } else {
        Health::Bad
    }
}

pub fn ms(us_meas: f64) -> String {
    format!("{:.2} ms", us_meas / 1000.0)
}

impl Summary {
    pub fn rows(&self) -> Vec<(&'static str, String, &'static str)> {
        vec![
            (
                "Length",
                format!("{:.1} s", self.duration_s),
                "How long the simulator ran.",
            ),
            (
                "Motor updates per second",
                format!(
                    "{:.0} on average, {:.0} at the lowest",
                    self.motors_mean_per_s, self.motors_min_per_s
                ),
                "How often the board sent its motor commands to the simulator. About 830 a second is normal, about \
                 560 while the ground station is connected over USB too (its traffic shares the board's USB link). \
                 Well under that means the board or the link fell behind.",
            ),
            (
                "Delay",
                format!(
                    "{} typical, {} for 95 % of updates, {} at worst",
                    ms(self.rtt_p50_us_meas),
                    ms(self.rtt_p95_us_meas),
                    ms(self.rtt_max_us_meas)
                ),
                "The time from the simulator sending sensor readings to the board answering with motor commands.",
            ),
            (
                "Damaged bytes",
                self.bad_bytes.to_string(),
                "Bytes from the board the simulator could not read. 0 is right.",
            ),
            (
                "Highest altitude",
                format!("{:.2} m above the start", self.max_height_m),
                "The highest point the simulated drone reached.",
            ),
            (
                "Time with motors running",
                format!("{:.1} s", self.armed_time_s),
                "How long the board commanded the motors to spin.",
            ),
        ]
    }

    pub fn health(&self) -> Health {
        let bytes = if self.bad_bytes == 0 {
            Health::Good
        } else {
            Health::Fair
        };
        rate_health(self.motors_mean_per_s)
            .max(delay_health(self.rtt_p95_us_meas))
            .max(bytes)
    }

    pub fn verdict(&self) -> String {
        let link = format!(
            "the board sent {:.0} motor updates a second and answered within {} for 95 % of them, with {} damaged bytes",
            self.motors_mean_per_s,
            ms(self.rtt_p95_us_meas),
            self.bad_bytes
        );
        match self.health() {
            Health::Good => format!("Link healthy: {link}."),
            Health::Fair => format!("Link slower than normal: {link}."),
            Health::Bad => format!("Link much slower than normal: {link}."),
        }
    }

    pub fn text(&self) -> String {
        let mut lines = vec![self.verdict()];
        lines.extend(
            self.rows()
                .iter()
                .map(|(name, value, _)| format!("{name}: {value}")),
        );
        lines.join("\n")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STATUS: &str = "hil: motors 3998/s | rtt 212.5 us | plant NED 0.10 -0.20 -1.50 m | levels [0.1, 0.2, 0.3, 0.4] | armed-looking true | bad bytes 0";
    const SUMMARY: &str = "hil: summary | duration 60.2 s | motors mean 3999/s min 3950/s | rtt p50 210 us p95 480 us max 1250 us | bad bytes 3 | max height 2.05 m | armed time 41.5 s";

    #[test]
    fn a_status_line_is_read_field_by_field() {
        let Some(status) = parse_status(STATUS) else {
            panic!("the status line parses");
        };
        assert_eq!(status.motors_per_s, 3998.0);
        assert_eq!(status.rtt_us_meas, Some(212.5));
        assert_eq!(status.ned_m, [0.10, -0.20, -1.50]);
        assert_eq!(status.levels_count, vec![0.1, 0.2, 0.3, 0.4]);
        assert!(status.armed_looking);
        assert_eq!(status.bad_bytes, 0);
    }

    #[test]
    fn a_status_line_without_a_round_trip_still_parses() {
        let line = STATUS.replace("rtt 212.5 us", "rtt - us");
        assert_eq!(parse_status(&line).map(|s| s.rtt_us_meas), Some(None));
    }

    #[test]
    fn a_damaged_status_line_is_text() {
        for line in [
            STATUS.replace("armed-looking true", "armed-looking maybe"),
            STATUS.replace("bad bytes 0", "bad bytes -1"),
            STATUS.replace("levels [0.1, 0.2, 0.3, 0.4]", "levels [0.1, x]"),
            STATUS.replace("-1.50 m", "m"),
            STATUS.replace(" | bad bytes 0", ""),
            "hil: motors".to_string(),
            "motors 1/s".to_string(),
        ] {
            assert_eq!(parse_status(&line), None, "{line}");
            assert_eq!(classify(&line), Line::Text(line.clone()));
        }
    }

    #[test]
    fn a_summary_line_is_read_field_by_field() {
        let Some(summary) = parse_summary(SUMMARY) else {
            panic!("the summary parses");
        };
        assert_eq!(summary.duration_s, 60.2);
        assert_eq!(summary.motors_mean_per_s, 3999.0);
        assert_eq!(summary.motors_min_per_s, 3950.0);
        assert_eq!(summary.rtt_p50_us_meas, 210.0);
        assert_eq!(summary.rtt_p95_us_meas, 480.0);
        assert_eq!(summary.rtt_max_us_meas, 1250.0);
        assert_eq!(summary.bad_bytes, 3);
        assert_eq!(summary.max_height_m, 2.05);
        assert_eq!(summary.armed_time_s, 41.5);
        assert_eq!(parse_status(SUMMARY), None);
    }

    #[test]
    fn a_damaged_summary_is_text() {
        let line = SUMMARY.replace("max height 2.05 m | ", "");
        assert_eq!(parse_summary(&line), None);
        assert!(matches!(classify(&line), Line::Text(_)));
    }

    #[test]
    fn the_summary_makes_a_table_and_text_to_copy() {
        let Some(summary) = parse_summary(SUMMARY) else {
            panic!("the summary parses");
        };
        let rows = summary.rows();
        assert_eq!(rows.len(), 6);
        assert_eq!(rows[2].0, "Delay");
        assert_eq!(
            rows[2].1,
            "0.21 ms typical, 0.48 ms for 95 % of updates, 1.25 ms at worst"
        );
        assert_eq!(summary.health(), Health::Fair);
        let text = summary.text();
        assert!(
            text.starts_with("Link slower than normal: the board sent 3999 motor updates a second"),
            "{text}"
        );
        assert!(text.contains("\nLength: 60.2 s\n"), "{text}");
        assert!(text.ends_with("Time with motors running: 41.5 s"), "{text}");
    }

    #[test]
    fn the_notices_are_told_from_text() {
        assert_eq!(
            classify("hil: settling 12 s before RC"),
            Line::Settling { before_rc_s: 12.0 }
        );
        assert_eq!(
            classify("hil: settling 7.5 s before RC\r"),
            Line::Settling { before_rc_s: 7.5 }
        );
        assert_eq!(classify("hil: ready"), Line::Ready);
        assert_eq!(
            classify("hil: rc none: arm refused"),
            Line::Text("hil: rc none: arm refused".to_string())
        );
        assert_eq!(
            classify("hil: settling soon"),
            Line::Text("hil: settling soon".to_string())
        );
        assert!(matches!(classify(STATUS), Line::Status(_)));
        assert!(matches!(classify(SUMMARY), Line::Summary(_)));
    }

    const ENV: &str = "hil: env | mass 1.214 kg (card 0.914 kg, payload 0.300 kg) | thrust gain 0.85 | wind 5.00 m/s from 270.00 deg | gust 1.50 m/s";

    #[test]
    fn the_environment_line_is_read_field_by_field() {
        let Some(env) = parse_env(ENV) else {
            panic!("the env line parses");
        };
        assert_eq!(
            env,
            EnvReport {
                mass_kg_meas: 1.214,
                card_kg_meas: 0.914,
                payload_kg_meas: 0.3,
                thrust_gain_ratio: 0.85,
                wind_mps: 5.0,
                wind_from_deg: 270.0,
                gust_mps: 1.5,
            }
        );
        assert_eq!(classify(ENV), Line::Env(env));
        for line in [
            ENV.replace("thrust gain 0.85", "thrust gain x"),
            ENV.replace(" | gust 1.50 m/s", ""),
            ENV.replace("hil: env", "hil: envy"),
        ] {
            assert_eq!(parse_env(&line), None, "{line}");
        }
    }

    #[test]
    fn the_card_mass_is_the_value_of_the_mass_table() {
        let card = "[vehicle]\nmass = { v = 9.0 }\n[mass]\n# comment\nmass = { v = 0.914, unit = \"kg\", src = \"scale\" }\ncom = { v = 1 }\n";
        assert_eq!(card_mass_kg_meas(card), Some(0.914));
        assert_eq!(card_mass_kg_meas("[mass]\nmass = { v = 1.2 }"), Some(1.2));
        assert_eq!(card_mass_kg_meas("[mass]\nmass_extra = { v = 1.2 }"), None);
        assert_eq!(card_mass_kg_meas("[mass]\nmass = { v = -1 }"), None);
        assert_eq!(card_mass_kg_meas("[mass]\nmass = { v = heavy }"), None);
        assert_eq!(card_mass_kg_meas(""), None);
    }

    #[test]
    fn the_hover_reference_notices_are_told_in_words() {
        assert_eq!(hover_learned_n("HOVREF 9.7 N (lvl 642) learned"), Some(9.7));
        assert_eq!(hover_learned_n("HOVREF saved"), None);
        let Some(learned) = hover_notice("HOVREF 9.7 N (lvl 642) learned") else {
            panic!("a notice");
        };
        assert!(
            learned.contains("hovering takes 9.7 N (the weight of 0.989 kg)"),
            "{learned}"
        );
        assert!(
            hover_notice("HOVREF not saved: refused; in force until reboot")
                .is_some_and(|t| t.contains("used until the board restarts"))
        );
        assert!(
            hover_notice("HOVREF not stored: in force until reboot")
                .is_some_and(|t| t.contains("used until the board restarts"))
        );
        assert_eq!(
            hover_notice("HOVREF saved").as_deref(),
            Some("The learned value was saved to the board's memory.")
        );
        assert_eq!(
            hover_notice("HOVREF bounds bad").as_deref(),
            Some("Hover reference: bounds bad")
        );
        assert_eq!(hover_notice("HIL: reset requested by the simulator"), None);
    }

    #[test]
    fn the_link_health_follows_the_rate_and_the_delay() {
        assert_eq!(rate_health(851.0), Health::Good);
        assert_eq!(rate_health(559.0), Health::Good);
        assert_eq!(rate_health(400.0), Health::Fair);
        assert_eq!(rate_health(200.0), Health::Bad);
        assert_eq!(delay_health(6190.0), Health::Good);
        assert_eq!(delay_health(9000.0), Health::Fair);
        assert_eq!(delay_health(20000.0), Health::Bad);
        assert_eq!(ms(212.5), "0.21 ms");
    }
}
