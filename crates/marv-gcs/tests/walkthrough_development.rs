//! The Development tab driven like a person, against the real board (HIL image, battery off, transmitter off) and the
//! real `marv-hil`: flash, connect, set the payload, open Gazebo, start the simulation for the transmitter and wait
//! for it, change the payload live, stop, run the hop test and change the payload during its flight. A picture of the window is saved after each step to `MARV_WALKTHROUGH_DIR`
//! (default `target/walkthrough`). Ignored by default:
//! `cargo test -p marv-gcs --test walkthrough_development -- --ignored --nocapture`.

use std::fs::{self, File};
use std::io::BufWriter;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use eframe::egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use marv_gcs::app::App;
use marv_gcs::cli::{self, Parsed};
use marv_gcs::screenshot::Outcome;

struct Rig {
    app: Option<App>,
    args: Vec<String>,
}

fn out_dir() -> PathBuf {
    std::env::var("MARV_WALKTHROUGH_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from("target/walkthrough"))
}

fn harness() -> Harness<'static, Rig> {
    let dir = out_dir();
    fs::create_dir_all(dir.join("logs")).expect("create the picture folder");
    let rig = Rig {
        app: None,
        args: vec![
            "--view".to_string(),
            "development".to_string(),
            "--log-dir".to_string(),
            dir.join("logs").display().to_string(),
        ],
    };
    Harness::builder()
        .with_size(eframe::egui::vec2(1280.0, 3300.0))
        .with_accessibility_check(false)
        .build_ui_state(
            |ui, rig: &mut Rig| {
                if rig.app.is_none() {
                    let Ok(Parsed::Run(cli)) = cli::parse(rig.args.clone()) else {
                        panic!("the arguments parse");
                    };
                    let outcome: Outcome = Arc::new(Mutex::new(None));
                    rig.app = Some(App::with_context(ui.ctx(), cli, outcome));
                }
                if let Some(app) = rig.app.as_mut() {
                    app.frame(ui);
                }
            },
            rig,
        )
}

fn shot(h: &mut Harness<'_, Rig>, name: &str) {
    let image = h.render().expect("the window renders");
    let path = out_dir().join(format!("{name}.png"));
    let file = File::create(&path).expect("create the picture");
    let mut encoder = png::Encoder::new(BufWriter::new(file), image.width(), image.height());
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .and_then(|mut writer| writer.write_image_data(image.as_raw()))
        .expect("write the picture");
    println!("WALKTHROUGH picture {}", path.display());
}

fn frames_for(h: &mut Harness<'_, Rig>, span: Duration) {
    let start = Instant::now();
    while start.elapsed() < span {
        h.step();
        thread::sleep(Duration::from_millis(40));
    }
}

fn until(
    h: &mut Harness<'_, Rig>,
    what: &str,
    limit: Duration,
    done: impl Fn(&Harness<'_, Rig>) -> bool,
) {
    let start = Instant::now();
    loop {
        h.step();
        if done(h) {
            println!(
                "WALKTHROUGH {what} after {:.1} s",
                start.elapsed().as_secs_f64()
            );
            return;
        }
        if start.elapsed() > limit {
            shot(h, &format!("timeout-{}", what.replace(' ', "-")));
            panic!("timed out waiting for: {what}");
        }
        thread::sleep(Duration::from_millis(40));
    }
}

fn has(h: &Harness<'_, Rig>, text: &str) -> bool {
    h.query_by_label_contains(text).is_some()
}

fn click(h: &mut Harness<'_, Rig>, label: &str) {
    h.get_by_label(label).click();
    frames_for(h, Duration::from_millis(300));
}

fn text_of(node: &egui_kittest::Node<'_>) -> String {
    let node = node.accesskit_node();
    node.label()
        .filter(|label| !label.is_empty())
        .or_else(|| node.value())
        .unwrap_or_default()
}

fn altitude(h: &Harness<'_, Rig>) -> Option<f64> {
    h.query_all_by_label_contains("m above the start")
        .filter_map(|node| text_of(&node).split(" m above").next().map(str::to_string))
        .find_map(|number| number.trim().parse::<f64>().ok())
}

fn print_labels(h: &Harness<'_, Rig>, needle: &str) {
    for node in h.query_all_by_label_contains(needle) {
        println!("WALKTHROUGH label: {}", text_of(&node));
    }
}

#[test]
#[ignore = "needs the real board with the HIL image on USB and MARV-sim's marv-hil built"]
fn a_person_flies_the_simulated_drone_from_the_development_tab() {
    let mut h = harness();
    frames_for(&mut h, Duration::from_secs(2));
    shot(&mut h, "00-open");

    until(
        &mut h,
        "the HIL image is detected",
        Duration::from_secs(10),
        |h| has(h, "The board runs the HIL image"),
    );
    shot(&mut h, "01-board-hil");

    click(&mut h, "Flash HIL image");
    frames_for(&mut h, Duration::from_secs(12));
    shot(&mut h, "02-flash-progress");
    until(&mut h, "the flash is done", Duration::from_secs(240), |h| {
        !has(h, "Building the firmware")
            && !has(h, "Checking the build")
            && (has(h, "Done in") || has(h, "The flash failed") || has(h, "Not flashed"))
    });
    shot(&mut h, "03-flash-done");
    print_labels(&h, "Not flashed");
    assert!(
        has(&h, "the board now runs the HIL image"),
        "the flash ended well"
    );
    until(
        &mut h,
        "the board is back with the HIL image",
        Duration::from_secs(40),
        |h| has(h, "The board runs the HIL image"),
    );

    click(&mut h, "Connect the GCS to the board");
    until(
        &mut h,
        "the GCS is connected",
        Duration::from_secs(20),
        |h| has(h, "The ground station is connected"),
    );
    until(
        &mut h,
        "the hover reference is read",
        Duration::from_secs(90),
        |h| has(h, "N: the thrust that holds"),
    );
    shot(&mut h, "04-connected");

    h.get_by_role_and_label(Role::SpinButton, "Extra payload")
        .set_value_accesskit(0.3);
    frames_for(&mut h, Duration::from_millis(500));
    assert!(has(&h, "Total mass 1.214 kg"), "the payload is set");
    shot(&mut h, "05-payload");

    click(&mut h, "Show in Gazebo (MARV world)");
    frames_for(&mut h, Duration::from_secs(15));
    shot(&mut h, "06-gazebo");
    assert!(has(&h, "Gazebo is open with the MARV world"));

    click(&mut h, "Start simulation");
    until(&mut h, "settling", Duration::from_secs(40), |h| {
        has(h, "while the board's sensors settle")
    });
    frames_for(&mut h, Duration::from_secs(3));
    shot(&mut h, "07-settling");
    until(&mut h, "ready", Duration::from_secs(40), |h| {
        has(h, "Ready, waiting for your transmitter")
    });
    until(
        &mut h,
        "the GCS is back after the restart",
        Duration::from_secs(30),
        |h| has(h, "The ground station is connected"),
    );
    frames_for(&mut h, Duration::from_secs(3));
    print_labels(&h, "In the simulator now");
    print_labels(&h, "m above the start");
    print_labels(&h, "updates/s");
    print_labels(&h, "satellites");
    shot(&mut h, "08-ready-waiting-for-transmitter");

    h.get_by_role_and_label(Role::SpinButton, "Extra payload")
        .set_value_accesskit(0.0);
    frames_for(&mut h, Duration::from_millis(500));
    shot(&mut h, "09-payload-changed-while-running");
    click(&mut h, "Apply now");
    frames_for(&mut h, Duration::from_secs(2));
    print_labels(&h, "In the simulator now");
    shot(&mut h, "10-payload-applied");

    click(&mut h, "Stop simulation");
    until(&mut h, "the run result", Duration::from_secs(20), |h| {
        has(h, "How the last flight went")
    });
    shot(&mut h, "11-stopped-result");

    h.get_by_role_and_label(Role::SpinButton, "Extra payload")
        .set_value_accesskit(0.3);
    frames_for(&mut h, Duration::from_millis(500));
    click(&mut h, "Run Hop");
    until(&mut h, "the hop flies", Duration::from_secs(60), |h| {
        has(h, "Hop is flying")
    });
    until(
        &mut h,
        "the hop is in the air",
        Duration::from_secs(30),
        |h| altitude(h).is_some_and(|a| a > 2.0),
    );
    print_labels(&h, "m above the start");
    shot(&mut h, "12-hop-flying-heavy");
    h.get_by_role_and_label(Role::SpinButton, "Extra payload")
        .set_value_accesskit(0.0);
    frames_for(&mut h, Duration::from_millis(300));
    click(&mut h, "Apply now");
    frames_for(&mut h, Duration::from_secs(2));
    print_labels(&h, "In the simulator now");
    print_labels(&h, "m above the start");
    shot(&mut h, "13-hop-payload-applied-in-flight");
    let gz = out_dir().join("gz-root.png");
    let status = std::process::Command::new("import")
        .args(["-display", ":1", "-window", "root"])
        .arg(&gz)
        .status();
    println!("WALKTHROUGH gazebo screen {} {status:?}", gz.display());
    until(&mut h, "the hop result", Duration::from_secs(120), |h| {
        has(h, "Result of Hop")
    });
    print_labels(&h, "Link ");
    print_labels(&h, "Learned while hovering");
    print_labels(&h, "N: the thrust that holds");
    shot(&mut h, "14-hop-result");

    click(&mut h, "Close Gazebo");
    frames_for(&mut h, Duration::from_secs(3));
    shot(&mut h, "15-end");
}
