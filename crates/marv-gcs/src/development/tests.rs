use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;

use super::*;

static NEXT: AtomicU32 = AtomicU32::new(0);

struct Dir(PathBuf);

impl Dir {
    fn new() -> Dir {
        let path = std::env::temp_dir().join(format!(
            "marv-gcs-development-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir_all(&path).expect("create the test folder");
        Dir(path)
    }

    fn file(&self, relative: &str, text: &str, executable: bool) {
        let path = self.0.join(relative);
        fs::create_dir_all(path.parent().expect("a parent")).expect("create the folder");
        if executable {
            let mut writer = std::process::Command::new("sh")
                .arg("-c")
                .arg("cat > \"$1\" && chmod 755 \"$1\"")
                .arg("sh")
                .arg(&path)
                .stdin(std::process::Stdio::piped())
                .spawn()
                .expect("spawn the writer");
            std::io::Write::write_all(
                &mut writer.stdin.take().expect("the writer's stdin"),
                text.as_bytes(),
            )
            .expect("write the file");
            assert!(writer.wait().expect("the writer").success());
        } else {
            fs::write(&path, text).expect("write the file");
        }
    }
}

impl Drop for Dir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn wake() -> Wake {
    Arc::new(|| {})
}

fn sh_spec(script: &str) -> Spec {
    Spec {
        program: "sh".to_string(),
        args: vec!["-c".to_string(), script.to_string()],
        cwd: std::env::temp_dir(),
        env: Vec::new(),
    }
}

fn development_in(dir: &Dir) -> Development {
    let mut development = Development::new(None, Some(dir.0.display().to_string()), wake());
    development.paths = Paths {
        firmware: dir.0.join("fw").display().to_string(),
        sim: dir.0.join("sim").display().to_string(),
    };
    development
}

fn poll_until(development: &mut Development, done: impl Fn(&Development) -> bool) {
    let deadline = Instant::now() + Duration::from_secs(10);
    while Instant::now() < deadline {
        development.poll(Instant::now());
        if done(development) {
            return;
        }
        thread::sleep(Duration::from_millis(5));
    }
    panic!("the condition was not reached in 10 s");
}

#[test]
fn the_default_folders_are_under_documents() {
    assert_eq!(
        Paths::defaults(Some("/home/u")),
        Paths {
            firmware: "/home/u/Documents/MARV-V2-firmware".to_string(),
            sim: "/home/u/Documents/MARV-sim".to_string(),
        }
    );
    assert_eq!(Paths::defaults(None).sim, "Documents/MARV-sim");
}

#[test]
fn a_leading_tilde_is_the_home_folder() {
    assert_eq!(
        expand("~/a/b", Some("/home/u")),
        PathBuf::from("/home/u/a/b")
    );
    assert_eq!(expand(" /x/y ", Some("/home/u")), PathBuf::from("/x/y"));
    assert_eq!(expand("~/a", None), PathBuf::from("~/a"));
}

#[test]
fn the_config_file_follows_the_xdg_rules() {
    assert_eq!(
        Store::config_file(Some("/x/cfg"), Some("/home/u")),
        Some(PathBuf::from("/x/cfg/marv-gcs/development.txt"))
    );
    assert_eq!(
        Store::config_file(None, Some("/home/u")),
        Some(PathBuf::from("/home/u/.config/marv-gcs/development.txt"))
    );
    assert_eq!(Store::config_file(Some("rel"), None), None);
    assert_eq!(Store::config_file(None, None), None);
}

#[test]
fn the_folders_are_saved_and_loaded_again() {
    let dir = Dir::new();
    let store = Store::new(dir.0.join("cfg").join("development.txt"));
    let defaults = Paths::defaults(Some("/home/u"));
    assert_eq!(store.load(defaults.clone()), defaults);
    let paths = Paths {
        firmware: "/a/fw".to_string(),
        sim: "~/sim two".to_string(),
    };
    assert_eq!(store.save(&paths), Ok(()));
    assert_eq!(store.load(defaults.clone()), paths);
    dir.file(
        "cfg/development.txt",
        "junk\nsim=\nfirmware=/only/fw\n",
        false,
    );
    let loaded = store.load(defaults.clone());
    assert_eq!(loaded.firmware, "/only/fw");
    assert_eq!(loaded.sim, defaults.sim);
}

#[test]
fn editing_the_folders_saves_them() {
    let dir = Dir::new();
    let store = Store::new(dir.0.join("development.txt"));
    let mut development = Development::new(Some(store.clone()), Some("/home/u".into()), wake());
    development.paths.sim = "/elsewhere".to_string();
    development.paths_edited();
    let reopened = Development::new(Some(store), Some("/home/u".into()), wake());
    assert_eq!(reopened.paths.sim, "/elsewhere");
    assert_eq!(development.notice, None);
}

#[test]
fn the_flash_command_is_the_run_script_with_the_hil_feature_or_none() {
    let hil = flash_spec(Path::new("/fw"), &["hil".to_string()]);
    assert_eq!(hil.program, "/fw/tools/run.sh");
    assert_eq!(hil.args, vec!["70"]);
    assert_eq!(hil.cwd, PathBuf::from("/fw"));
    assert_eq!(hil.env, vec![("FEATURES".to_string(), "hil".to_string())]);
    let flight = flash_spec(Path::new("/fw"), &[]);
    assert_eq!(flight.args, vec!["70"]);
    assert!(flight.env.is_empty());
    assert!(hil.args[0].parse::<u32>().is_ok_and(|s| s >= 60));
}

#[test]
fn the_flash_command_carries_the_estimator_feature_and_a_coming_one_is_refused() {
    let mahony = ESTIMATORS[1];
    let spec = flash_spec(Path::new("/fw"), &mahony.features(true));
    assert_eq!(
        spec.env,
        vec![("FEATURES".to_string(), "hil,est-mahony".to_string())]
    );
    assert_eq!(
        flash_spec(Path::new("/fw"), &mahony.features(false)).env,
        vec![("FEATURES".to_string(), "est-mahony".to_string())]
    );
    let mut development = Development::new(None, Some("/home/u".into()), wake());
    let coming = ESTIMATORS[5];
    assert!(
        development
            .start_flash_with(&coming, &CONTROLLERS[0], true)
            .is_err_and(|e| e.contains("MahonyBaro"))
    );
    assert!(
        development
            .start_flash_with(&ESTIMATORS[0], &CONTROLLERS[2], true)
            .is_err_and(|e| e.contains("LQI"))
    );
    assert_eq!(development.flash.result, FlashResult::Idle);
}

#[test]
fn a_lab_estimator_is_refused_without_hil_and_names_the_rule() {
    let ekf1 = ESTIMATORS[4];
    assert_eq!(ekf1.name, "EKF1");
    let spec = flash_spec(Path::new("/fw"), &ekf1.features(true));
    assert_eq!(
        spec.env,
        vec![("FEATURES".to_string(), "hil,est-ekf1".to_string())]
    );
    let mut development = Development::new(None, Some("/home/u".into()), wake());
    assert!(
        development
            .start_flash_with(&ekf1, &CONTROLLERS[0], false)
            .is_err_and(|e| e.contains("EKF1") && e.contains("HIL only"))
    );
    assert_eq!(development.flash.result, FlashResult::Idle);
}

#[test]
fn a_lab_controller_carries_its_feature_and_is_refused_without_hil_or_with_another_estimator() {
    let lqr = CONTROLLERS[1];
    assert_eq!(lqr.name, "LQR");
    let spec = flash_spec(
        Path::new("/fw"),
        &build_features(&ESTIMATORS[0], &lqr, true),
    );
    assert_eq!(
        spec.env,
        vec![("FEATURES".to_string(), "hil,ctl-lqr".to_string())]
    );
    let mut development = Development::new(None, Some("/home/u".into()), wake());
    assert!(
        development
            .start_flash_with(&ESTIMATORS[0], &lqr, false)
            .is_err_and(|e| e.contains("LQR") && e.contains("HIL only"))
    );
    assert!(
        development
            .start_flash_with(&ESTIMATORS[1], &lqr, true)
            .is_err_and(|e| e.contains("ESKF3 estimator only"))
    );
    assert_eq!(development.flash.result, FlashResult::Idle);
}

#[test]
fn gazebo_is_the_simulator_and_the_pose_bridge() {
    let [sim, bridge] = gazebo_specs(Path::new("/s"));
    assert_eq!(sim.program, "gz");
    assert_eq!(
        sim.args,
        vec!["sim", "-r", "--force-version", "8.15.0", "/s/gz/world.sdf"]
    );
    assert_eq!(
        sim.env,
        vec![("GZ_SIM_RESOURCE_PATH".to_string(), "/s/gz".to_string())]
    );
    assert_eq!(bridge.program, "python3");
    assert_eq!(bridge.args, vec!["/s/gz/pose_bridge.py"]);
    assert_eq!(bridge.cwd, PathBuf::from("/s"));
}

#[test]
fn marv_hil_is_started_with_the_rc_mode_of_the_control_and_the_vehicle() {
    let sim = Path::new("/s");
    let env = Env::default();
    let stock = [
        "--payload-kg",
        "0.000",
        "--thrust-gain",
        "1.00",
        "--wind-mps",
        "0.0",
        "--wind-from-deg",
        "0",
        "--gust-mps",
        "0.0",
    ];
    let manual = hil_spec(sim, Control::Sticks, None, &env);
    assert_eq!(manual.program, "/s/target/release/marv-hil");
    assert_eq!(manual.cwd, PathBuf::from("/s"));
    assert_eq!(manual.args[..2], ["--rc", "virtual"]);
    assert_eq!(manual.args[2..], stock);
    let script = hil_spec(sim, Control::Sticks, Some("hop.txt"), &env);
    assert_eq!(
        script.args[..4],
        ["--rc", "virtual", "--script", "/s/hil/hop.txt"]
    );
    let user = hil_spec(sim, Control::Transmitter, Some("hop.txt"), &env);
    assert_eq!(user.args[..2], ["--rc", "none"]);
    assert_eq!(user.args[2..], stock);
    let heavy = Env {
        payload_kg_meas: 0.3,
        thrust_gain_ratio: 0.85,
        wind_mps: 5.0,
        wind_from_deg: 270.0,
        gust_mps: 1.0,
    };
    let windy = hil_spec(sim, Control::Sticks, None, &heavy);
    assert_eq!(
        windy.args[2..],
        [
            "--payload-kg",
            "0.300",
            "--thrust-gain",
            "0.85",
            "--wind-mps",
            "5.0",
            "--wind-from-deg",
            "270",
            "--gust-mps",
            "1.0"
        ]
    );
}

#[test]
fn the_environment_is_kept_in_range_and_sent_as_console_lines() {
    let wild = Env {
        payload_kg_meas: 3.0,
        thrust_gain_ratio: f64::NAN,
        wind_mps: -1.0,
        wind_from_deg: 400.0,
        gust_mps: 9.0,
    };
    assert_eq!(
        wild.clamped(),
        Env {
            payload_kg_meas: 0.8,
            thrust_gain_ratio: 1.0,
            wind_mps: 0.0,
            wind_from_deg: 360.0,
            gust_mps: 5.0,
        }
    );
    let env = Env {
        payload_kg_meas: -0.25,
        thrust_gain_ratio: 1.2,
        wind_mps: 4.0,
        wind_from_deg: 90.0,
        gust_mps: 0.5,
    };
    assert_eq!(
        env.lines(),
        [
            "payload -0.250".to_string(),
            "thrust 1.20".to_string(),
            "wind 4.0 90 0.5".to_string()
        ]
    );
    assert!((env.total_kg_meas(0.914) - 0.664).abs() < 1e-9);
    let report = EnvReport {
        mass_kg_meas: 0.664,
        card_kg_meas: 0.914,
        payload_kg_meas: -0.25,
        thrust_gain_ratio: 1.2,
        wind_mps: 4.0,
        wind_from_deg: 90.0,
        gust_mps: 0.5,
    };
    assert!(env.matches(&report));
    assert!(
        !Env {
            payload_kg_meas: 0.0,
            ..env
        }
        .matches(&report)
    );
}

#[test]
fn the_presets_set_the_total_mass_from_the_card_and_keep_the_wind() {
    let mut env = Env {
        wind_mps: 3.0,
        ..Env::default()
    };
    let names: Vec<&str> = PRESETS.iter().map(|p| p.name).collect();
    assert_eq!(
        names,
        [
            "Stock",
            "Light 992 g",
            "Heavy rig 1518 g",
            "Props worn 0.85"
        ]
    );
    PRESETS[2].apply(&mut env, Some(0.914));
    assert!((env.payload_kg_meas - 0.604).abs() < 1e-9);
    assert_eq!(env.wind_mps, 3.0);
    assert!(PRESETS[2].selected(&env, Some(0.914)));
    assert!(!PRESETS[0].selected(&env, Some(0.914)));
    PRESETS[1].apply(&mut env, Some(0.914));
    assert!((env.payload_kg_meas - 0.078).abs() < 1e-9);
    PRESETS[3].apply(&mut env, Some(0.914));
    assert_eq!((env.payload_kg_meas, env.thrust_gain_ratio), (0.0, 0.85));
    PRESETS[2].apply(&mut env, None);
    assert_eq!(env.payload_kg_meas, 0.0);
    assert!(PRESETS[0].selected(&env, None));
}

#[test]
fn the_wind_direction_has_a_compass_word() {
    assert_eq!(compass_word(0.0), "north");
    assert_eq!(compass_word(359.0), "north");
    assert_eq!(compass_word(90.0), "east");
    assert_eq!(compass_word(210.0), "south-west");
    assert_eq!(compass_word(270.0), "west");
    assert_eq!(compass_word(-45.0), "north-west");
}

#[test]
fn the_board_image_is_told_from_its_serial_ports() {
    let dir = Path::new("/dev/serial/by-id");
    let if00 = "usb-MARV_MARV_V2_firmware_marv-v2-fw-if00";
    let if02 = "usb-MARV_MARV_V2_firmware_marv-v2-fw-if02";
    let probe = "usb-Raspberry_Pi_Debugprobe_on_Pico__CMSIS-DAP__9006-if01";
    let hil = Board::from_names(dir, [probe, if00, if02]);
    assert_eq!(hil.image, Image::Hil);
    assert_eq!(
        hil.mavlink.as_deref(),
        Some("/dev/serial/by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00")
    );
    assert_eq!(Board::from_names(dir, [if00, probe]).image, Image::Flight);
    let none = Board::from_names(dir, [probe]);
    assert_eq!((none.image, none.mavlink), (Image::Absent, None));
    assert_eq!(
        Board::from_names(dir, ["usb-Other_thing-if02"]).image,
        Image::Absent
    );
    let scanned = Dir::new();
    scanned.file(if00, "", false);
    assert_eq!(Board::scan(&scanned.0).image, Image::Flight);
    scanned.file(if02, "", false);
    assert_eq!(Board::scan(&scanned.0).image, Image::Hil);
    assert_eq!(Board::scan(&scanned.0.join("missing")).image, Image::Absent);
}

#[test]
fn the_board_is_scanned_once_a_second_while_polling() {
    let dir = Dir::new();
    let mut development = development_in(&dir);
    development.set_board_dir(dir.0.join("by-id"));
    let t0 = Instant::now();
    development.poll(t0);
    assert_eq!(development.board.image, Image::Absent);
    dir.file("by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00", "", false);
    development.poll(t0 + Duration::from_millis(500));
    assert_eq!(development.board.image, Image::Absent);
    development.poll(t0 + Duration::from_secs(1));
    assert_eq!(development.board.image, Image::Flight);
}

#[test]
fn a_link_started_here_is_reopened_after_the_board_restarts() {
    let dir = Dir::new();
    dir.file("by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00", "", false);
    let mut development = development_in(&dir);
    development.set_board_dir(dir.0.join("by-id"));
    let t0 = Instant::now();
    development.poll(t0);
    let port = dir
        .0
        .join("by-id/usb-MARV_MARV_V2_firmware_marv-v2-fw-if00")
        .display()
        .to_string();
    assert_eq!(development.reconnect(LinkSeen::Closed, t0), None);
    development.connect_requested(t0);
    assert_eq!(development.reconnect(LinkSeen::NoSession, t0), None);
    assert_eq!(development.reconnect(LinkSeen::Open, t0), None);
    assert_eq!(
        development.reconnect(LinkSeen::Closed, t0 + Duration::from_secs(1)),
        None
    );
    let t1 = t0 + Duration::from_secs(3);
    assert_eq!(
        development.reconnect(LinkSeen::Closed, t1),
        Some(port.clone())
    );
    assert_eq!(
        development.reconnect(LinkSeen::Closed, t1 + Duration::from_secs(1)),
        None
    );
    assert_eq!(
        development.reconnect(LinkSeen::Closed, t1 + Duration::from_secs(3)),
        Some(port)
    );
    development.reconnect(LinkSeen::NoSession, t1 + Duration::from_secs(10));
    assert_eq!(
        development.reconnect(LinkSeen::Closed, t1 + Duration::from_secs(20)),
        None
    );
}

#[test]
fn the_scripts_are_the_text_files_of_the_hil_folder_in_order() {
    let dir = Dir::new();
    assert!(list_scripts(&dir.0).is_empty());
    dir.file("hil/hop.txt", "", false);
    dir.file("hil/benchmark.txt", "", false);
    dir.file("hil/notes.md", "", false);
    dir.file("hil/demo.txt", "", false);
    assert_eq!(
        list_scripts(&dir.0),
        vec!["benchmark.txt", "demo.txt", "hop.txt"]
    );
}

#[test]
fn the_scripts_are_described_and_timed_and_the_card_mass_is_read() {
    let dir = Dir::new();
    dir.file(
        "sim/hil/hop.txt",
        "center\nsleep 2\narm\nsleep 3.5\nquit\n",
        false,
    );
    dir.file(
        "sim/hil/spin_up.txt",
        "# Spins the motors up and down.\nsleep 1\n",
        false,
    );
    dir.file("sim/hil/plain.txt", "arm\nsleep x\n", false);
    dir.file(
        "sim/marv-card/marv.toml",
        "[mass]\nmass = { v = 0.914, unit = \"kg\" }\n",
        false,
    );
    let mut development = development_in(&dir);
    development.refresh_scripts();
    assert_eq!(development.card_kg_meas, Some(0.914));
    let infos = &development.script_infos;
    assert_eq!(infos.len(), 3);
    assert_eq!(infos[0].name, "hop.txt");
    assert_eq!(infos[0].title, "Hop");
    assert_eq!(infos[0].duration_s, 5.5);
    assert!(infos[0].about.starts_with("Takes off to about 3 m"));
    assert_eq!(infos[1].title, "Plain");
    assert_eq!(infos[1].about, "Transmitter commands from plain.txt.");
    assert_eq!(infos[1].duration_s, 0.0);
    assert_eq!(infos[2].title, "Spin up");
    assert_eq!(infos[2].about, "Spins the motors up and down.");
    assert_eq!(
        describe_script("benchmark.txt", "").about,
        "Three hops in a row; its result tells how well the board and the USB link keep up."
    );
    fs::remove_file(dir.0.join("sim/marv-card/marv.toml")).expect("remove");
    development.refresh_scripts();
    assert_eq!(development.card_kg_meas, None);
    assert_eq!(
        development.start_test("gone.txt"),
        Err("there is no test gone.txt in the hil folder".to_string())
    );
}

#[test]
fn the_buttons_are_console_lines() {
    assert_eq!(Button::Arm.line(), "arm");
    assert_eq!(Button::Disarm.line(), "disarm");
    assert_eq!(Button::Mode(FlightMode::Angle).line(), "mode angle");
    assert_eq!(Button::Mode(FlightMode::Alt).line(), "mode alt");
    assert_eq!(Button::Mode(FlightMode::Pos).line(), "mode pos");
    assert_eq!(Button::Mission(true).line(), "mission on");
    assert_eq!(Button::Mission(false).line(), "mission off");
    assert_eq!(Button::Center.line(), "center");
}

#[test]
fn a_slider_change_is_sent_once_and_at_most_twenty_lines_a_second() {
    let mut virt = Virtual::default();
    let start = Instant::now();
    assert!(virt.pending());
    assert_eq!(virt.next_line(start), Some("thr 0.000".to_string()));
    assert_eq!(
        virt.next_line(start + SEND_EVERY),
        Some("stick 0.000 0.000 0.000".to_string())
    );
    let t0 = start + SEND_EVERY * 2;
    assert_eq!(virt.next_line(t0), None);
    assert!(!virt.pending());
    virt.throttle_norm = 0.5;
    virt.roll_norm = -0.25;
    assert!(virt.pending());
    assert_eq!(virt.next_line(t0), Some("thr 0.500".to_string()));
    assert_eq!(virt.next_line(t0 + Duration::from_millis(49)), None);
    assert!(virt.pending());
    assert_eq!(
        virt.next_line(t0 + Duration::from_millis(50)),
        Some("stick -0.250 0.000 0.000".to_string())
    );
    assert_eq!(virt.next_line(t0 + Duration::from_secs(1)), None);
    assert!(!virt.pending());

    let mut sent = 0;
    let mut now = t0 + Duration::from_secs(2);
    for step in 0..1000 {
        virt.throttle_norm = (step % 100) as f32 / 100.0;
        if virt.next_line(now).is_some() {
            sent += 1;
        }
        now += Duration::from_millis(1);
    }
    assert!(sent <= 21, "{sent} lines in one second");
    assert!(sent >= 15, "{sent} lines in one second");
}

#[test]
fn values_are_kept_in_range_and_nan_is_zero() {
    let mut virt = Virtual {
        throttle_norm: 7.0,
        roll_norm: f32::NAN,
        pitch_norm: -3.0,
        yaw_norm: 0.1234,
        ..Virtual::default()
    };
    let t0 = Instant::now();
    assert_eq!(virt.next_line(t0), Some("thr 1.000".to_string()));
    assert_eq!(
        virt.next_line(t0 + SEND_EVERY),
        Some("stick 0.000 -1.000 0.123".to_string())
    );
    virt.throttle_norm = -2.0;
    assert_eq!(
        virt.next_line(t0 + SEND_EVERY * 2),
        Some("thr 0.000".to_string())
    );
}

#[test]
fn center_zeroes_the_sticks_sets_half_throttle_and_needs_no_line_after() {
    let mut virt = Virtual {
        throttle_norm: 0.4,
        roll_norm: 0.5,
        yaw_norm: -0.5,
        ..Virtual::default()
    };
    let t0 = Instant::now();
    assert_eq!(virt.next_line(t0), Some("thr 0.400".to_string()));
    assert_eq!(virt.press(Button::Center), "center");
    assert_eq!(
        (virt.roll_norm, virt.pitch_norm, virt.yaw_norm),
        (0.0, 0.0, 0.0)
    );
    assert_eq!(virt.throttle_norm, CENTER_THROTTLE_NORM);
    assert!(!virt.pending());
    assert_eq!(virt.next_line(t0 + Duration::from_secs(1)), None);
}

#[test]
fn the_selected_mode_and_mission_are_remembered_for_the_buttons() {
    let mut virt = Virtual::default();
    assert_eq!(virt.press(Button::Mode(FlightMode::Pos)), "mode pos");
    assert_eq!(virt.mode, Some(FlightMode::Pos));
    assert_eq!(virt.press(Button::Mission(true)), "mission on");
    assert!(virt.mission);
    assert_eq!(virt.press(Button::Mission(false)), "mission off");
    assert!(!virt.mission);
}

#[test]
fn the_log_tail_keeps_the_last_five_hundred_lines() {
    let mut tail = Tail::default();
    assert!(tail.is_empty());
    for i in 0..LOG_LINES + 25 {
        tail.push(format!("line {i}"));
    }
    assert_eq!(tail.len(), LOG_LINES);
    assert_eq!(tail.iter().next().map(String::as_str), Some("line 25"));
    assert_eq!(tail.iter().last().map(String::as_str), Some("line 524"));
}

#[test]
fn a_run_goes_from_starting_through_settling_to_ready_and_ends_with_a_summary() {
    let t0 = Instant::now();
    let mut state = HilState::started();
    assert_eq!(state.phase, Phase::Starting);
    assert_eq!(state.settle_left_s(t0), None);
    state.apply("hil: settling 12 s before RC", t0);
    assert_eq!(state.phase, Phase::Settling { before_rc_s: 12.0 });
    assert_eq!(state.settle_left_s(t0 + Duration::from_secs(5)), Some(7.0));
    assert_eq!(state.settle_left_s(t0 + Duration::from_secs(20)), Some(0.0));
    state.apply("hil: motors 3990/s | rtt 200 us | plant NED 0 0 0 m | levels [0, 0, 0, 0] | armed-looking false | bad bytes 0", t0);
    assert!(
        state
            .status
            .as_ref()
            .is_some_and(|s| s.motors_per_s == 3990.0)
    );
    assert_eq!(state.log.len(), 1);
    state.apply("hil: ready", t0);
    assert_eq!(state.phase, Phase::Ready);
    assert_eq!(state.complaint, None);
    state.apply("hil: rc none: arm refused", t0);
    assert_eq!(state.complaint.as_deref(), Some("arm refused"));
    state.apply("hil: env | mass 1.214 kg (card 0.914 kg, payload 0.300 kg) | thrust gain 1.00 | wind 0.00 m/s from 0.00 deg | gust 0.00 m/s", t0);
    assert_eq!(state.env.as_ref().map(|e| e.mass_kg_meas), Some(1.214));
    state.apply("hil: summary | duration 5 s | motors mean 3990/s min 3900/s | rtt p50 200 us p95 300 us max 900 us | bad bytes 0 | max height 1 m | armed time 2 s", t0);
    assert!(state.summary.is_some());
    assert_eq!(state.log.len(), 5);
}

#[test]
fn the_flash_is_finished_when_the_log_says_finished_in_seconds() {
    assert!(flash_finished("x\n     Finished in 33.2s\ny"));
    assert!(flash_finished("Finished in 4s"));
    assert!(!flash_finished(
        "    Finished `release` profile [optimized] target(s) in 12s"
    ));
    assert!(!flash_finished("Finished in progress"));
    assert!(!flash_finished(""));
}

#[test]
fn a_second_start_of_a_running_slot_is_refused_and_a_stopped_one_starts_again() {
    let mut slot = Slot::default();
    assert_eq!(slot.start(&sh_spec("sleep 30"), &wake()), Ok(()));
    assert!(slot.running());
    assert_eq!(
        slot.start(&sh_spec("echo second"), &wake()),
        Err("already running".to_string())
    );
    slot.stop(None);
    let deadline = Instant::now() + Duration::from_secs(10);
    while slot.running() && Instant::now() < deadline {
        slot.poll();
        thread::sleep(Duration::from_millis(5));
    }
    assert!(!slot.running());
    assert_eq!(slot.start(&sh_spec("echo again"), &wake()), Ok(()));
}

fn fake_proc(script: &str) -> Proc {
    let Ok(proc) = Proc::spawn(&sh_spec(script), &wake()) else {
        panic!("sh starts");
    };
    proc
}

#[test]
fn nothing_starts_while_a_flash_or_marv_hil_runs() {
    let dir = Dir::new();
    dir.file("fw/tools/run.sh", "#!/bin/sh\nexit 0\n", true);
    dir.file("sim/target/release/marv-hil", "#!/bin/sh\nexit 0\n", true);
    let mut development = development_in(&dir);

    development
        .hil
        .slot
        .start_with(fake_proc("sleep 30"))
        .expect("slot is free");
    assert!(development.busy());
    assert!(development.start_flying().is_err());
    assert!(development.start_flash(true).is_err());
    assert!(development.start_flash(false).is_err());
    development.hil.slot.stop(Some("quit"));
    development.hil.slot = Slot::default();

    development
        .flash
        .slot
        .start_with(fake_proc("sleep 30"))
        .expect("slot is free");
    development.flash.result = FlashResult::Running;
    assert!(development.busy());
    assert!(development.start_flying().is_err());
    assert!(development.start_flash(true).is_err());
}

#[test]
fn gazebo_starts_both_processes_once_and_refuses_a_second_set() {
    let dir = Dir::new();
    let mut development = development_in(&dir);
    let Err(missing) = development.start_gazebo() else {
        panic!("no world file");
    };
    assert!(missing.contains("gz/world.sdf"), "{missing}");

    for slot in &mut development.gazebo.slots {
        slot.start_with(fake_proc("echo up; sleep 30"))
            .expect("slot is free");
    }
    assert!(development.gazebo.running());
    assert!(development.active());
    assert!(!development.busy());
    assert_eq!(
        development.start_gazebo(),
        Err("Gazebo is already open".to_string())
    );
    poll_until(&mut development, |d| d.gazebo.log.len() == 2);
    development.stop_gazebo();
    poll_until(&mut development, |d| !d.gazebo.running());
}

#[test]
fn a_missing_marv_hil_or_run_script_says_what_to_set() {
    let dir = Dir::new();
    let mut development = development_in(&dir);
    let Err(hil) = development.start_flying() else {
        panic!("no binary");
    };
    assert!(hil.contains("marv-hil is missing"), "{hil}");
    let Err(flash) = development.start_flash(true) else {
        panic!("no script");
    };
    assert!(flash.contains("tools/run.sh"), "{flash}");
    assert_eq!(development.flash.result, FlashResult::Idle);
}

const FAKE_HIL: &str = r#"#!/bin/sh
echo "hil: args $*"
echo "hil: settling 1 s before RC"
echo "hil: ready"
echo "hil: motors 4000/s | rtt 210 us | plant NED 1 2 -3 m | levels [0.1, 0.2, 0.3, 0.4] | armed-looking true | bad bytes 2"
while read line; do
  echo "hil: console $line"
  if [ "$line" = quit ]; then
    echo "hil: summary | duration 3 s | motors mean 3999/s min 3900/s | rtt p50 200 us p95 300 us max 900 us | bad bytes 2 | max height 1.5 m | armed time 2 s"
    exit 0
  fi
done
"#;

#[test]
fn a_manual_test_run_shows_the_readout_forwards_console_lines_and_ends_with_a_summary() {
    let dir = Dir::new();
    dir.file("sim/target/release/marv-hil", FAKE_HIL, true);
    let mut development = development_in(&dir);
    development.control = Control::Sticks;

    assert_eq!(development.start_flying(), Ok(()));
    assert_eq!(
        development.start_flying(),
        Err("wait for the flash or stop the simulation first".to_string())
    );
    poll_until(&mut development, |d| d.hil.state.status.is_some());
    assert_eq!(development.hil.state.phase, Phase::Ready);
    let status = development.hil.state.status.clone().expect("a status");
    assert_eq!(status.ned_m, [1.0, 2.0, -3.0]);
    assert!(status.armed_looking);
    assert_eq!(status.bad_bytes, 2);

    development.send_button(Button::Arm);
    development.virt.throttle_norm = 0.5;
    development.pump_virtual(Instant::now());
    assert!(!development.env_pending());
    development.env.payload_kg_meas = 0.3;
    assert!(development.env_pending());
    development.apply_env();
    assert!(!development.env_pending());
    development.stop_hil();
    poll_until(&mut development, |d| !d.hil.running());
    let log: Vec<&String> = development.hil.state.log.iter().collect();
    assert!(
        log.iter()
            .any(|l| l.starts_with("hil: args --rc virtual --payload-kg 0.000 --thrust-gain 1.00")),
        "{log:?}"
    );
    for line in [
        "hil: console payload 0.300",
        "hil: console thrust 1.00",
        "hil: console wind 0.0 0 0.0",
    ] {
        assert!(log.iter().any(|l| l.as_str() == line), "{line}: {log:?}");
    }
    assert!(
        log.iter().any(|l| l.as_str() == "hil: console arm"),
        "{log:?}"
    );
    assert!(
        log.iter().any(|l| l.as_str() == "hil: console thr 0.500"),
        "{log:?}"
    );
    assert!(
        log.iter().any(|l| l.as_str() == "hil: console quit"),
        "{log:?}"
    );
    assert_eq!(development.hil.state.phase, Phase::Ended(Some(0)));
    let Some(summary) = &development.hil.state.summary else {
        panic!("a summary");
    };
    assert_eq!(summary.max_height_m, 1.5);
}

#[test]
fn a_scripted_run_passes_the_script_and_a_user_run_passes_rc_none_and_sends_nothing() {
    let dir = Dir::new();
    dir.file("sim/target/release/marv-hil", FAKE_HIL, true);
    dir.file("sim/hil/hop.txt", "", false);
    let mut development = development_in(&dir);
    development.refresh_scripts();
    development.control = Control::Transmitter;
    assert_eq!(development.start_test("hop.txt"), Ok(()));
    assert_eq!(development.hil.running_test(), Some("hop.txt"));
    assert!(!development.sticks_live());
    poll_until(&mut development, |d| d.hil.state.status.is_some());
    let script_arg = format!(
        "hil: args --rc virtual --script {} --payload-kg",
        dir.0.join("sim/hil/hop.txt").display()
    );
    assert!(
        development
            .hil
            .state
            .log
            .iter()
            .any(|l| l.starts_with(&script_arg))
    );
    development.stop_hil();
    poll_until(&mut development, |d| !d.hil.running());

    assert_eq!(development.start_flying(), Ok(()));
    poll_until(&mut development, |d| d.hil.state.status.is_some());
    development.send_button(Button::Arm);
    development.virt.throttle_norm = 0.9;
    development.pump_virtual(Instant::now());
    development.stop_hil();
    poll_until(&mut development, |d| !d.hil.running());
    let log: Vec<&String> = development.hil.state.log.iter().collect();
    assert!(
        log.iter()
            .any(|l| l.starts_with("hil: args --rc none --payload-kg")),
        "{log:?}"
    );
    assert!(
        !log.iter()
            .any(|l| l.contains("console arm") || l.contains("console thr")),
        "{log:?}"
    );
}

#[test]
fn a_hil_flash_that_finishes_is_flashed_before_the_script_ends() {
    let dir = Dir::new();
    dir.file(
        "fw/tools/run.sh",
        "#!/bin/sh\nmkdir -p logs\necho \"building $FEATURES $1\"\nprintf 'gates ok\\n     Finished in 3.5s\\n' > logs/marv-v2-firmware-20261209-101500.log\nsleep 30\n",
        true,
    );
    let mut development = development_in(&dir);
    assert_eq!(development.start_flash(true), Ok(()));
    assert_eq!(development.flash.result, FlashResult::Running);
    assert!(development.start_flash(false).is_err());
    let deadline = Instant::now() + Duration::from_secs(15);
    while development.flash.result == FlashResult::Running && Instant::now() < deadline {
        development.poll(Instant::now() + Duration::from_secs(2));
        thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(development.flash.result, FlashResult::Flashed);
    assert!(!development.busy());
    assert!(development.flash.running());
    development.stop_flash();
    poll_until(&mut development, |d| !d.flash.running());
    assert!(
        development.flash.log.iter().any(|l| l == "building hil 70"),
        "{:?}",
        development.flash.log.iter().collect::<Vec<_>>()
    );
    assert_eq!(development.flash.result, FlashResult::Flashed);
    assert!(development.flash.took.is_some());
    assert_eq!(development.flash.progress_frac(Instant::now()), 1.0);
}

#[test]
fn a_flash_that_ends_with_status_three_is_a_gate_failure_and_other_failures_are_told() {
    let dir = Dir::new();
    dir.file(
        "fw/tools/run.sh",
        "#!/bin/sh\nmkdir -p logs\nprintf 'PASS a\\nFAIL check-ram-code: ldexpf in XIP\\n' > logs/marv-v2-firmware-20261209-161111.log\necho 'gate: no'\nexit 3\n",
        true,
    );
    let mut development = development_in(&dir);
    assert_eq!(development.start_flash(false), Ok(()));
    poll_until(&mut development, |d| !d.flash.running());
    assert_eq!(development.flash.result, FlashResult::GatesFailed);
    assert_eq!(
        development.flash.failure.as_deref(),
        Some("check-ram-code: ldexpf in XIP")
    );
    assert!(development.flash.log.iter().any(|l| l == "gate: no"));

    dir.file("fw/tools/run.sh", "#!/bin/sh\nexit 101\n", true);
    assert_eq!(development.start_flash(false), Ok(()));
    poll_until(&mut development, |d| !d.flash.running());
    assert!(matches!(&development.flash.result, FlashResult::Failed(m) if m.contains("101")));
}

#[test]
fn a_flash_that_ends_with_the_log_naming_the_finish_is_flashed_and_a_stop_without_it_is_stopped() {
    let dir = Dir::new();
    dir.file(
        "fw/tools/run.sh",
        "#!/bin/sh\nmkdir -p logs\nprintf 'Finished in 30s\\n' > logs/x.log\necho 'log: logs/x.log'\nexit 124\n",
        true,
    );
    let mut development = development_in(&dir);
    assert_eq!(development.start_flash(true), Ok(()));
    poll_until(&mut development, |d| !d.flash.running());
    assert_eq!(development.flash.result, FlashResult::Flashed);

    dir.file("fw/tools/run.sh", "#!/bin/sh\nsleep 30\n", true);
    assert_eq!(development.start_flash(true), Ok(()));
    development.stop_flash();
    poll_until(&mut development, |d| !d.flash.running());
    assert_eq!(development.flash.result, FlashResult::Stopped);
}

#[test]
fn the_flash_progress_grows_with_time_and_waits_below_full_until_done() {
    let mut flash = Flash::default();
    let t0 = Instant::now();
    assert_eq!(flash.progress_frac(t0), 0.0);
    flash.started_at = Some(t0);
    flash.result = FlashResult::Running;
    let half = flash.progress_frac(t0 + Duration::from_secs_f64(FLASH_TYPICAL_S / 2.0));
    assert!((half - 0.5).abs() < 0.01, "{half}");
    assert_eq!(flash.progress_frac(t0 + Duration::from_secs(600)), 0.95);
    flash.took = Some(Duration::from_secs(30));
    assert_eq!(
        flash.elapsed(t0 + Duration::from_secs(600)),
        Duration::from_secs(30)
    );
}

#[test]
fn the_build_stage_ends_when_cargo_says_finished() {
    let dir = Dir::new();
    dir.file(
        "fw/tools/run.sh",
        "#!/bin/sh\necho '   Compiling marv'\necho '    Finished `release` profile [optimized] target(s) in 20s' >&2\nsleep 30\n",
        true,
    );
    let mut development = development_in(&dir);
    assert_eq!(development.start_flash(true), Ok(()));
    assert!(!development.flash.built);
    poll_until(&mut development, |d| d.flash.built);
    development.stop_flash();
    poll_until(&mut development, |d| !d.flash.running());
    assert_eq!(development.flash.result, FlashResult::Stopped);
}

const LISTENER: &str = r#"#!/bin/sh
echo "hil: args $*"
echo "hil: ready"
echo "hil: motors 2000/s | rtt 900 us | plant NED 0 0 -2 m | levels [500, 500, 500, 500] | armed-looking true | bad bytes 0"
while read line; do
  echo "hil: console $line"
  [ "$line" = quit ] && exit 0
done
"#;

#[test]
fn changing_who_flies_restarts_a_running_flight_with_the_other_rc_mode() {
    let dir = Dir::new();
    dir.file("sim/target/release/marv-hil", LISTENER, true);
    let mut development = development_in(&dir);
    development.choose_control(Control::Sticks);
    assert!(development.queued.is_none());
    assert_eq!(development.start_flying(), Ok(()));
    poll_until(&mut development, |d| d.hil.state.status.is_some());
    assert!(development.hil.flying());
    assert!(development.sticks_live());
    development.choose_control(Control::Transmitter);
    assert_eq!(development.queued, Some(Run::Fly));
    assert!(development.active());
    poll_until(&mut development, |d| {
        d.queued.is_none()
            && d.hil.running()
            && d.hil
                .state
                .log
                .iter()
                .any(|l| l.starts_with("hil: args --rc none"))
    });
    assert!(!development.sticks_live());
    development.stop_hil();
    poll_until(&mut development, |d| !d.hil.running());
    assert!(development.queued.is_none());
}

#[test]
fn a_test_asked_for_while_flying_ends_the_flight_and_then_runs() {
    let dir = Dir::new();
    dir.file("sim/target/release/marv-hil", LISTENER, true);
    dir.file("sim/hil/hop.txt", "sleep 1\n", false);
    let mut development = development_in(&dir);
    development.refresh_scripts();
    assert_eq!(development.control, Control::Transmitter);
    assert_eq!(development.switch_to(Run::Fly), Ok(()));
    poll_until(&mut development, |d| d.hil.state.status.is_some());
    assert_eq!(
        development.switch_to(Run::Test("nope.txt".to_string())),
        Err("there is no test nope.txt in the hil folder".to_string())
    );
    assert_eq!(
        development.switch_to(Run::Test("hop.txt".to_string())),
        Ok(())
    );
    assert_eq!(development.queued, Some(Run::Test("hop.txt".to_string())));
    poll_until(&mut development, |d| {
        d.hil.running_test() == Some("hop.txt")
            && d.hil
                .state
                .log
                .iter()
                .any(|l| l.starts_with("hil: args --rc virtual --script"))
    });
    development.stop_hil();
    poll_until(&mut development, |d| !d.hil.running());
}
