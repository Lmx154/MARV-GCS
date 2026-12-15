mod common;

use std::path::Path;

use common::{Rig, TempDir};
use gcs_sim::SimConfig;

const GAINS_WARNING: &str = "gains refused: ratio rule, set in force kept";

fn path(file: &Path) -> String {
    file.display().to_string()
}

fn edited(rig: &Rig, dir: &TempDir, edit: impl Fn(&str) -> String) -> String {
    let file = path(&dir.file("v.param"));
    let r = rig.cli(&format!("param dump {file}"));
    assert_eq!(r.code, 0, "{r:?}");
    let text = std::fs::read_to_string(&file).unwrap();
    std::fs::write(&file, edit(&text)).unwrap();
    file
}

fn raise_log_rate(text: &str) -> String {
    text.replace("LOG_RATE_HZ,100", "LOG_RATE_HZ,200")
}

#[test]
fn dump_writes_the_vehicles_parameters_and_keeps_an_existing_file() {
    let rig = Rig::start();
    let dir = TempDir::new("dump");
    let file = path(&dir.file("v.param"));
    let r = rig.cli(&format!("param dump {file}"));
    assert_eq!(r.code, 0, "{r:?}");
    assert_eq!(r.out, format!("wrote 93 parameters to {file}\n"), "{r:?}");
    let text = std::fs::read_to_string(&file).unwrap();
    assert!(text.starts_with("# MARV GCS parameters\n"), "{text}");
    assert!(text.contains("\nLOG_RATE_HZ,100\n"), "{text}");
    assert_eq!(text.lines().count(), 94, "{text}");

    std::fs::write(&file, "kept").unwrap();
    let r = rig.cli(&format!("param dump {file}"));
    assert_eq!(r.code, 1, "{r:?}");
    assert!(r.err.contains("exists (--force overwrites it)"), "{r:?}");
    assert_eq!(std::fs::read_to_string(&file).unwrap(), "kept");
    let r = rig.cli(&format!("param dump {file} --force"));
    assert_eq!(r.code, 0, "{r:?}");
    assert!(
        std::fs::read_to_string(&file)
            .unwrap()
            .contains("LOG_RATE_HZ")
    );
}

#[test]
fn a_dump_loaded_back_has_no_differences() {
    let rig = Rig::start();
    let dir = TempDir::new("round");
    let file = path(&dir.file("v.param"));
    assert_eq!(rig.cli(&format!("param dump {file}")).code, 0);
    let r = rig.cli(&format!("param load {file} --dry-run"));
    assert_eq!(r.code, 0, "{r:?}");
    assert_eq!(r.out, "dry run: 0 differences, nothing written\n", "{r:?}");
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 0, "{r:?}");
    assert_eq!(r.out, "loaded 0 values, 0 refused, 0 unanswered\n", "{r:?}");
    assert_eq!(rig.vehicle.lock().unwrap().param_sets_received(), 0);
}

#[test]
fn a_dry_run_lists_the_differences_and_writes_nothing() {
    let rig = Rig::start();
    let dir = TempDir::new("dry");
    let file = edited(&rig, &dir, raise_log_rate);
    let r = rig.cli(&format!("param load {file} --dry-run"));
    assert_eq!(r.code, 0, "{r:?}");
    assert_eq!(
        r.out, "LOG_RATE_HZ\t100\t200\ndry run: 1 differences, nothing written\n",
        "{r:?}"
    );
    assert_eq!(rig.vehicle.lock().unwrap().param_sets_received(), 0);
    let r = rig.cli("param get LOG_RATE_HZ");
    assert_eq!(r.out, "LOG_RATE_HZ\t100\ti32\n", "{r:?}");
}

#[test]
fn a_load_writes_the_differences_and_says_they_are_not_in_flash() {
    let rig = Rig::start();
    let dir = TempDir::new("load");
    let file = edited(&rig, &dir, |t| {
        raise_log_rate(t).replace("BAT_LOW_V,14", "BAT_LOW_V,13.5")
    });
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 0, "{r:?}");
    let lines = r.lines();
    assert!(lines.contains(&"LOG_RATE_HZ\t100\t200"), "{r:?}");
    assert!(lines.contains(&"BAT_LOW_V\t14\t13.5"), "{r:?}");
    assert!(
        lines.iter().any(|l| l.contains("param save")),
        "the missing flash save is said: {r:?}"
    );
    assert_eq!(
        lines.last(),
        Some(&"loaded 2 values, 0 refused, 0 unanswered"),
        "{r:?}"
    );
    let r = rig.cli("param get LOG_RATE_HZ");
    assert_eq!(r.out, "LOG_RATE_HZ\t200\ti32\n", "{r:?}");
    let r = rig.cli(&format!("param load {file} --dry-run"));
    assert_eq!(r.out, "dry run: 0 differences, nothing written\n", "{r:?}");
}

#[test]
fn a_warning_after_matching_echoes_fails_the_load() {
    let rig = Rig::with(SimConfig {
        warn_after_writes: Some((GAINS_WARNING.to_string(), 1000)),
        ..SimConfig::default()
    });
    let dir = TempDir::new("warn");
    let file = edited(&rig, &dir, raise_log_rate);
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 1, "{r:?}");
    let lines = r.lines();
    let at = lines.len() - 2;
    assert_eq!(
        lines[at], "loaded 1 values, 0 refused, 0 unanswered",
        "every echo matched: {r:?}"
    );
    assert_eq!(
        lines[at + 1],
        format!("the vehicle reported: WARNING: {GAINS_WARNING}"),
        "{r:?}"
    );
    assert!(
        r.err.contains(&format!("text\tWARNING\t{GAINS_WARNING}")),
        "the text is also shown as it arrives: {r:?}"
    );
}

#[test]
fn problems_in_the_file_stop_the_load_before_any_write() {
    let rig = Rig::start();
    let dir = TempDir::new("problems");
    let file = edited(&rig, &dir, |t| {
        format!("{}NOPE_PARAM,1\n", raise_log_rate(t))
    });
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 1, "{r:?}");
    assert!(
        r.out
            .contains("problem\tNOPE_PARAM: the vehicle has no such parameter"),
        "{r:?}"
    );
    assert!(r.err.contains("nothing written"), "{r:?}");
    assert_eq!(rig.vehicle.lock().unwrap().param_sets_received(), 0);
    let r = rig.cli(&format!("param load {file} --dry-run"));
    assert_eq!(r.code, 1, "a dry run reports the problems too: {r:?}");
}

#[test]
fn an_armed_vehicle_is_not_written() {
    let rig = Rig::start();
    let dir = TempDir::new("armed");
    let file = edited(&rig, &dir, raise_log_rate);
    rig.vehicle.lock().unwrap().set_armed(true);
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 1, "{r:?}");
    assert!(r.err.contains("armed, nothing written"), "{r:?}");
    assert_eq!(rig.vehicle.lock().unwrap().param_sets_received(), 0);
    let r = rig.cli(&format!("param load {file} --dry-run"));
    assert_eq!(
        r.code, 0,
        "a dry run writes nothing, so it is allowed: {r:?}"
    );
}

#[test]
fn a_value_the_vehicle_refuses_is_counted_and_fails_the_load() {
    let rig = Rig::start();
    let dir = TempDir::new("refused");
    let file = edited(&rig, &dir, |t| {
        raise_log_rate(t).replace("SYS_UID,1592460852", "SYS_UID,5")
    });
    let r = rig.cli(&format!("param load {file}"));
    assert_eq!(r.code, 1, "{r:?}");
    let lines = r.lines();
    assert!(
        lines.contains(&"refused\tSYS_UID\tasked 5, the vehicle keeps 1592460852"),
        "{r:?}"
    );
    assert!(
        lines.contains(&"loaded 1 values, 1 refused, 0 unanswered"),
        "{r:?}"
    );
    assert!(
        lines
            .last()
            .is_some_and(|l| l.starts_with("the vehicle reported: WARNING: SYS_UID")),
        "{r:?}"
    );
}
