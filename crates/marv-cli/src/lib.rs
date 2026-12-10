use std::io::Write;

pub mod args;
pub mod commands;
pub mod log_report;
pub mod log_survey;
pub mod log_tune;
pub mod session;
pub mod waypoints;

pub mod exit {
    pub const OK: i32 = 0;
    pub const FAILED: i32 = 1;
    pub const USAGE: i32 = 2;
    pub const NO_VEHICLE: i32 = 3;
    pub const REFUSED: i32 = 4;
}

pub fn run(args: &[String], out: &mut dyn Write, err: &mut dyn Write) -> i32 {
    let invocation = match args::parse(args) {
        Ok(args::Parsed::Help) => {
            let _ = out.write_all(args::USAGE.as_bytes());
            return exit::OK;
        }
        Ok(args::Parsed::Run(invocation)) => invocation,
        Ok(args::Parsed::Session(command)) => return session::run(&command, out, err),
        Ok(args::Parsed::Log(command)) => return log_report::run(&command, out, err),
        Ok(args::Parsed::LogTune(command)) => return log_tune::run(&command, out, err),
        Ok(args::Parsed::LogSurvey(command)) => return log_survey::run(&command, out, err),
        Err(message) => {
            let _ = writeln!(err, "marv-cli: {message}\nTry: marv-cli --help");
            return exit::USAGE;
        }
    };
    let access = gcs_link::access_of(&invocation.endpoint);
    let session = match gcs_link::start_session(&invocation.endpoint, access, Box::new(|| {})) {
        Ok(session) => session,
        Err(error) => {
            let _ = writeln!(err, "marv-cli: {error}");
            return exit::NO_VEHICLE;
        }
    };
    commands::execute(&invocation, &session, access, out, err)
}
