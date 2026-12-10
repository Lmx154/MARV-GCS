mod condition;
mod events;
mod export;
mod flight_report;
mod format;
mod ground;
mod reader;
mod summary;
mod tracking;
mod values;
mod vibration;

#[cfg(test)]
mod reader_tests;
#[cfg(test)]
mod tests_conditions;
#[cfg(test)]
mod tests_events;
#[cfg(test)]
mod tests_export;
#[cfg(test)]
mod tests_report;

pub use condition::{
    BoundCondition, Condition, ConditionError, FieldRange, Found, Interval, MAX_INTERVALS,
    find_with,
};
pub use events::{Event, EventSource, events, events_of, events_with};
pub use export::{Export, ExportError, ExportRequest, TypeExport, export_with};
pub use flight_report::{
    ArmedWindow, BIN_US, FLIGHT_END_R_RATIO, FLIGHT_START_RATIO, Flight, FlightReport,
    GRAVITY_MPS2, GROUND_RUN_MARGIN_MEAS, Health, IDLE_MARGIN_MEAS, Identification,
    MIN_FLIGHT_BINS, MIN_GROUND_RUN_BINS, MOTORS, MotorFit, MotorFitResult,
    NARROW_LEVEL_RANGE_RATIO, POLES_PARAMETER, PolesSource, ReportInputs, STEADY_LEVEL_STD_MEAS,
    ThrustConstant, TypesPresent, flight_report, flight_report_of, flight_report_with,
};
pub use format::{Format, Value};
pub use ground::{
    BinFigure, GROUND_REF_MIN_RECORDS, GROUND_REF_S, GroundCheck, GroundFigures, GroundRunCheck,
    GroundState,
};
pub use reader::{Control, Progress, Reader, Record, scan};
pub use summary::{Summary, TypeCount, summary, summary_of, summary_with};
pub use tracking::{
    AXES as TRACKING_AXES, AxisError, EVENTS as EXCURSION_EVENTS, EXCURSION_SEPARATION_S,
    EXCURSION_WINDOW_S, Excursion, ExcursionEvent, FlightTracking, HOLD_MIN_DEG, HOLD_MIN_S,
    HOLD_SETTLE_S, HOLD_TOL_DEG, Hold, HoldStats, TrackingReport, TrackingState,
};
pub use values::{
    HoverValues, LineSpeed, OneGValues, ThrustValue, ValuesSupported, WeightedStat, line_speed,
};
pub use vibration::{
    AxisSpectrum, BAND_MARGIN_RATIO, FilteredShare, IntervalKind, IntervalVibration,
    MIN_SPECTRUM_RATE_HZ, ONE_G_WINDOW_G, OneGShares, PEAK_HALF_WIDTH, PEAKS, Peak, RotorBand,
    SEGMENT, Spectra, VibrationReport, VibrationState, fft_in_place,
};
