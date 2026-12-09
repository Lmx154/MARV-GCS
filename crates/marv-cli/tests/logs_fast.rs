//! `marv-cli logs get --fast` and the fast mode in a session, against the simulated vehicle over a real TCP
//! socket: the bytes, the hand-back to MAVLink, and the fallback. Every wait is bounded.

mod common;

use std::time::{Duration, Instant};

use common::{Rig, TempDir};
use gcs_mavlink::services::logs::{DownloadMode, DownloadStatus, ListStatus};
use gcs_mavlink::tlog::LogSink;
use gcs_mavlink::{Access, Command, LinkStatus, Session};
use gcs_sim::{SimConfig, log_bytes};

#[test]
fn get_fast_writes_the_log_byte_for_byte_and_says_the_mode_and_rate() {
    let rig = Rig::start();
    let dir = TempDir::new("fast-get");
    let file = dir.file("eight.bin");
    let r = rig.cli(&format!("logs get 8 -o {} --fast", file.display()));
    assert_eq!(r.code, 0, "{r:?}");
    assert_eq!(
        r.out,
        format!("downloaded\t{}\t60001 bytes\n", file.display()),
        "{r:?}"
    );
    assert_eq!(
        std::fs::read(&file).expect("the file"),
        log_bytes(8, 60_001)
    );
    let last = r
        .err
        .lines()
        .rev()
        .find(|l| l.starts_with("speed of log 8: 60001 bytes in "));
    let last = last.unwrap_or_else(|| panic!("no summary line: {r:?}"));
    assert!(last.ends_with(" MB/s, mode fast USB"), "{last}");
    assert!(!last.contains("not used"), "{last}");
    let vehicle = rig.vehicle.lock().unwrap();
    assert_eq!(
        vehicle.raw_stats(),
        (1, 0),
        "one raw period, no MAVLink sent into it"
    );
    assert!(!vehicle.raw_active(), "EXIT left the mode");
}

#[test]
fn get_on_a_tcp_link_is_mavlink_unless_fast_is_asked_for() {
    let rig = Rig::start();
    let dir = TempDir::new("fast-auto");
    let file = dir.file("two.bin");
    let r = rig.cli(&format!("logs get 2 -o {}", file.display()));
    assert_eq!(r.code, 0, "{r:?}");
    assert!(r.err.contains(" MB/s, mode MAVLink\n"), "{r:?}");
    assert_eq!(
        std::fs::read(&file).expect("the file"),
        log_bytes(2, 12_345)
    );
    assert_eq!(rig.vehicle.lock().unwrap().raw_stats().0, 0);
}

#[test]
fn a_vehicle_without_the_fast_mode_or_armed_gets_the_mavlink_download_with_the_reason() {
    let unsupported = Rig::with(SimConfig {
        raw_download: false,
        ..SimConfig::default()
    });
    let armed = Rig::start();
    armed.vehicle.lock().unwrap().set_armed(true);
    for (rig, why) in [
        (&unsupported, "the vehicle answered UNSUPPORTED"),
        (&armed, "the vehicle answered DENIED"),
    ] {
        let dir = TempDir::new(&format!("fast-fallback-{}", why.len()));
        let file = dir.file("five.bin");
        let r = rig.cli(&format!("logs get 5 -o {} --fast", file.display()));
        assert_eq!(r.code, 0, "{r:?}");
        assert!(
            r.err
                .contains(&format!("mode MAVLink (fast mode not used: {why})")),
            "{r:?}"
        );
        assert_eq!(std::fs::read(&file).expect("the file"), log_bytes(5, 9_000));
        assert_eq!(rig.vehicle.lock().unwrap().raw_stats().0, 0);
    }
}

fn wait(limit: Duration, mut check: impl FnMut() -> bool) -> bool {
    let end = Instant::now() + limit;
    while Instant::now() < end {
        if check() {
            return true;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    check()
}

fn session(rig: &Rig) -> Session {
    let endpoint = format!("tcp:{}", rig.addr).parse().expect("endpoint");
    let session =
        gcs_link::start_session(&endpoint, Access::Configure, Box::new(|| {})).expect("session");
    assert!(wait(Duration::from_secs(5), || {
        session.state().link.status == LinkStatus::Connected
    }));
    session
}

#[test]
fn after_a_fast_download_the_same_session_is_back_on_mavlink_both_ways() {
    let rig = Rig::start();
    let session = session(&rig);
    let dir = TempDir::new("fast-session");
    let file = dir.file("eight.bin");
    let sink = LogSink::new(std::fs::File::create(&file).expect("file"));
    session.send(Command::DownloadLogFast {
        number: 8,
        size: 60_001,
        sink,
    });
    assert!(wait(Duration::from_secs(10), || {
        session
            .state()
            .logs
            .download
            .as_ref()
            .is_some_and(|d| d.status != DownloadStatus::Running)
    }));
    {
        let state = session.state();
        let download = state.logs.download.as_ref().expect("a download");
        assert_eq!(download.status, DownloadStatus::Done);
        assert_eq!(state.logs.mode, DownloadMode::Fast);
        assert_eq!(state.link.status, LinkStatus::Connected);
    }
    assert_eq!(
        std::fs::read(&file).expect("the file"),
        log_bytes(8, 60_001)
    );
    assert!(!rig.vehicle.lock().unwrap().raw_active());
    // The station's heartbeats reach the vehicle again, and a MAVLink listing is answered.
    let heartbeats = rig.vehicle.lock().unwrap().heartbeats_received();
    assert!(wait(Duration::from_secs(3), || {
        rig.vehicle.lock().unwrap().heartbeats_received() > heartbeats
    }));
    session.send(Command::ListLogs);
    assert!(wait(Duration::from_secs(5), || {
        matches!(&session.state().logs.list, ListStatus::Done(list) if list.logs.len() == 5)
    }));
    assert_eq!(rig.vehicle.lock().unwrap().raw_stats(), (1, 0));
}

#[test]
fn a_cancelled_fast_download_exits_the_mode_and_the_session_carries_on() {
    let rig = Rig::with(SimConfig {
        logs: vec![gcs_sim::SimLog {
            number: 1,
            size: 40_000_000,
        }],
        ..SimConfig::default()
    });
    let session = session(&rig);
    session.send(Command::DownloadLogFast {
        number: 1,
        size: 40_000_000,
        sink: LogSink::new(std::io::sink()),
    });
    // Raw for over a second: the station's 1 Hz HEARTBEAT and the rest of its MAVLink must not be written.
    let began = Instant::now();
    assert!(wait(Duration::from_secs(15), || {
        session
            .state()
            .logs
            .download
            .as_ref()
            .is_some_and(|d| d.done > 100_000)
            && began.elapsed() > Duration::from_millis(1500)
    }));
    assert!(rig.vehicle.lock().unwrap().raw_active());
    assert_eq!(rig.vehicle.lock().unwrap().raw_stats(), (1, 0));
    assert_eq!(
        session.state().link.status,
        LinkStatus::Connected,
        "raw replies keep it alive"
    );
    session.send(Command::CancelLogDownload);
    assert!(wait(Duration::from_secs(5), || {
        session
            .state()
            .logs
            .download
            .as_ref()
            .is_some_and(|d| d.status == DownloadStatus::Cancelled)
    }));
    assert!(!rig.vehicle.lock().unwrap().raw_active());
    session.send(Command::ListLogs);
    assert!(wait(Duration::from_secs(5), || {
        matches!(&session.state().logs.list, ListStatus::Done(list) if list.logs.len() == 1)
    }));
}
