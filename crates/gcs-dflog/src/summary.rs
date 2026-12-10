use std::io::{self, Read};
use std::path::Path;

use crate::format::Format;
use crate::reader::{Control, Progress, Reader, scan};

const GPS_EPOCH_UNIX_S: i64 = 315_964_800;
const SECONDS_PER_WEEK: i64 = 604_800;
const LEAP_SECONDS: i64 = 18;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TypeCount {
    pub type_id: u8,
    pub name: String,
    pub count: u64,
}

#[derive(Clone, Debug)]
pub struct Summary {
    pub bytes: u64,
    pub records: u64,
    pub counts: Vec<TypeCount>,
    pub first_time_us: Option<u64>,
    pub last_time_us: Option<u64>,
    pub bad_bytes: u64,
    pub tail_bytes: u64,
    pub formats: Vec<Format>,
    pub time_base_unix_us: Option<i64>,
}

impl Summary {
    pub fn duration_us(&self) -> Option<u64> {
        Some(self.last_time_us?.saturating_sub(self.first_time_us?))
    }

    pub fn unix_ms_at(&self, time_us: u64) -> Option<i64> {
        Some((self.time_base_unix_us? + time_us as i64).div_euclid(1000))
    }

    pub fn start_unix_ms(&self) -> Option<i64> {
        self.unix_ms_at(self.first_time_us?)
    }
}

fn gps_to_unix_us(week: i64, ms: i64) -> i64 {
    (GPS_EPOCH_UNIX_S + SECONDS_PER_WEEK * week - LEAP_SECONDS) * 1_000_000 + ms * 1000
}

pub fn summary_with<R: Read>(
    reader: &mut Reader<R>,
    on_progress: impl FnMut(Progress) -> Control,
) -> io::Result<Option<Summary>> {
    let mut per_type = [0u64; 256];
    let mut first = None;
    let mut last = None;
    let mut base = None;
    let done = scan(
        reader,
        |r| {
            per_type[usize::from(r.type_id())] += 1;
            if let Some(t) = r.time_us() {
                first.get_or_insert(t);
                last = Some(t);
                if base.is_none()
                    && r.type_name() == "GPS"
                    && let (Some(wk), Some(ms)) = (r.number_of_meas("GWk"), r.number_of_meas("GMS"))
                    && wk > 0.0
                {
                    base = Some(gps_to_unix_us(wk as i64, ms as i64) - t as i64);
                }
            }
        },
        on_progress,
    )?;
    if !done {
        return Ok(None);
    }
    let formats: Vec<Format> = reader.formats().cloned().collect();
    let counts = formats
        .iter()
        .filter(|f| per_type[usize::from(f.type_id)] > 0)
        .map(|f| TypeCount {
            type_id: f.type_id,
            name: f.name.clone(),
            count: per_type[usize::from(f.type_id)],
        })
        .collect();
    Ok(Some(Summary {
        bytes: reader.bytes_consumed(),
        records: reader.records(),
        counts,
        first_time_us: first,
        last_time_us: last,
        bad_bytes: reader.bad_bytes(),
        tail_bytes: reader.tail_bytes(),
        formats,
        time_base_unix_us: base,
    }))
}

pub fn summary_of<R: Read>(source: R, total: Option<u64>) -> io::Result<Summary> {
    let mut reader = Reader::new(source, total);
    Ok(summary_with(&mut reader, |_| Control::Continue)?
        .expect("a pass that is never stopped completes"))
}

pub fn summary(path: impl AsRef<Path>) -> io::Result<Summary> {
    let mut reader = Reader::open(path)?;
    Ok(summary_with(&mut reader, |_| Control::Continue)?
        .expect("a pass that is never stopped completes"))
}
