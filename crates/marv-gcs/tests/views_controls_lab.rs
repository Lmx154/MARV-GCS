use std::time::Duration;

use eframe::egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use gcs_mavlink::services::messages::{Field, FieldValue, MessageEntry, MessageKey};
use gcs_mavlink::services::texts::{Severity, TextEntry};
use gcs_mavlink::{Access, LinkStatus, VehicleState};
use marv_gcs::views::{self, ViewCtx};

fn harness(state: VehicleState, connected: bool) -> Harness<'static> {
    let mut view = views::all()
        .into_iter()
        .find(|v| v.name() == "Controls Lab")
        .expect("Controls Lab view is registered");
    let now = Duration::from_secs(30);
    Harness::builder()
        .with_size(eframe::egui::vec2(1200.0, 2600.0))
        .build_ui(move |ui| {
            let mut commands = Vec::new();
            let mut cx = ViewCtx {
                state: &state,
                commands: &mut commands,
                now: connected.then_some(now),
                access: Access::Operate,
            };
            view.update(&state, cx.now);
            view.ui(ui, &mut cx);
        })
}

fn connected_with(texts: &[&str]) -> VehicleState {
    let mut state = VehicleState::default();
    state.link.status = LinkStatus::Connected;
    for text in texts {
        state.texts.entries.push_back(TextEntry {
            time: Duration::from_secs(1),
            severity: Severity::Info,
            text: (*text).to_string(),
            system_id: 1,
            component_id: 1,
        });
        state.texts.total += 1;
    }
    state
}

#[test]
fn the_page_is_six_sections_with_every_estimator_and_the_controller_row() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    for title in [
        "1 · Controls Lab: what this is",
        "2 · Estimators",
        "3 · Flash an image",
        "4 · What the board runs",
        "5 · Live from the board",
        "6 · Controller",
    ] {
        h.get_by_label(title);
    }
    for name in [
        "ESKF3",
        "Mahony",
        "ESKF1",
        "ESKF2",
        "EKF1",
        "MahonyBaro",
        "EKF2",
        "UKF2",
    ] {
        h.get_by_role_and_label(Role::RadioButton, name);
    }
    for name in [
        "CascadedPid",
        "LQR",
        "LQI",
        "Geometric SO(3)",
        "LADRC",
        "INDI",
        "AINDI",
        "GeoL1",
        "STSMC",
        "EMPC",
        "LMPC",
    ] {
        h.get_by_role_and_label(Role::RadioButton, name);
    }
    for name in [
        "CascadedPid",
        "LQR",
        "LQI",
        "Geometric SO(3)",
        "LADRC",
        "INDI",
        "AINDI",
        "GeoL1",
        "STSMC",
        "EMPC",
        "LMPC",
        "ESKF3",
        "Mahony",
        "ESKF1",
        "ESKF2",
        "EKF1",
        "MahonyBaro",
        "EKF2",
        "UKF2",
    ] {
        assert!(
            !h.get_by_role_and_label(Role::RadioButton, name)
                .accesskit_node()
                .is_disabled(),
            "{name} is available, selectable"
        );
    }
    assert_eq!(h.query_all_by_label("Coming").count(), 0);
    assert_eq!(h.query_all_by_label("Available").count(), 19);
    assert_eq!(h.query_all_by_label("Lab · HIL only").count(), 13);
    h.get_by_label("cascaded PID (rate+attitude+altitude+position)");
    h.get_by_label("LQR with integral action, attitude and rate (lab)");
    h.get_by_label("geometric attitude law on SO(3) with gyroscopic cancellation (lab)");
    h.get_by_label("linear active disturbance rejection, per-axis observer (lab)");
    h.get_by_label(
        "incremental nonlinear dynamic inversion on measured rotor speed, model fallback (lab)",
    );
    h.get_by_label("Solves the same problem online with 20 fixed iterations each step; the board reports unconverged solves and the last residual in its [STAT] CTL line.");
    h.get_by_label("IMU, barometer, compass, GNSS");
    h.get_by_label("IMU only");
    assert_eq!(h.query_all_by_label("Angle only").count(), 3);
    assert_eq!(h.query_all_by_label_contains("descend blind").count(), 3);
    h.get_by_label("Build features: hil");
    h.get_by_label("Flash ESKF3 (HIL image)");
    h.get_by_label("Connect the ground station to the board to read which estimator it runs.");
    h.get_by_label("Not connected: nothing to show. Connect the ground station in step 4.");
}

#[test]
fn choosing_mahony_changes_the_features_and_the_flash_button() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    h.get_by_role_and_label(Role::RadioButton, "Mahony").click();
    h.run();
    h.get_by_label("Build features: hil,est-mahony");
    h.get_by_label("Flash Mahony (HIL image)");
    h.get_by_label("Normal flight image").click();
    h.run();
    h.get_by_label("Build features: est-mahony");
    h.get_by_label("Flash Mahony (normal image)");
    h.get_by_role_and_label(Role::RadioButton, "ESKF3").click();
    h.run();
    h.get_by_label("Build features: none (the default flight image)");
}

#[test]
fn mahony_baro_allows_the_normal_image_and_ukf2_does_not() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    h.get_by_role_and_label(Role::RadioButton, "MahonyBaro")
        .click();
    h.run();
    h.get_by_label("Build features: hil,est-mahony-baro");
    h.get_by_label("Normal flight image").click();
    h.run();
    h.get_by_label("Build features: est-mahony-baro");
    h.get_by_label("Flash MahonyBaro (normal image)");
    h.get_by_role_and_label(Role::RadioButton, "UKF2").click();
    h.run();
    h.get_by_label("Build features: hil,est-ukf2");
    h.get_by_label("Flash UKF2 (HIL image)");
    assert!(
        h.get_by_label("Normal flight image")
            .accesskit_node()
            .is_disabled()
    );
}

#[test]
fn the_notes_of_the_new_images_are_shown() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    h.get_by_label_contains("land on barometer height");
    h.get_by_label_contains("sigma-point transform");
    h.get_by_label_contains("1704 us vs 1613 us limit");
    h.get_by_label_contains("1648 us vs 1613 us limit");
    assert_eq!(h.query_all_by_label_contains("[STAT] CTL line").count(), 3);
    h.get_by_label_contains("update counts in its [STAT] CTL line");
    h.get_by_label_contains("steady tilt under a constant disturbance");
    h.get_by_label_contains("expect larger tilt in gusts");
    h.get_by_label_contains("1691 us vs 1613 us limit");
    h.get_by_label_contains("7 regions per axis (1.4 KB of tables in SRAM)");
    h.get_by_label_contains("unconverged solves and the last residual");
}

#[test]
fn a_board_reporting_so3_is_named_as_such() {
    let mut h = harness(connected_with(&["estimator ESKF3, controller SO3"]), true);
    h.run();
    h.get_by_label("The board reports: SO3");
}

#[test]
fn a_lab_estimator_snaps_to_hil_and_disables_the_normal_image() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    h.get_by_role_and_label(Role::RadioButton, "Mahony").click();
    h.run();
    h.get_by_label("Normal flight image").click();
    h.run();
    h.get_by_label("Build features: est-mahony");
    h.get_by_role_and_label(Role::RadioButton, "EKF1").click();
    h.run();
    h.get_by_label("Build features: hil,est-ekf1");
    h.get_by_label("Flash EKF1 (HIL image)");
    assert!(
        h.get_by_label("Normal flight image")
            .accesskit_node()
            .is_disabled()
    );
}

#[test]
fn choosing_lqr_forces_eskf3_and_disables_the_other_estimators_and_the_reverse() {
    let mut h = harness(VehicleState::default(), false);
    h.run();
    h.get_by_role_and_label(Role::RadioButton, "Mahony").click();
    h.run();
    assert!(
        h.get_by_role_and_label(Role::RadioButton, "LQR")
            .accesskit_node()
            .is_disabled(),
        "LQR is blocked with a non-default estimator"
    );
    h.get_by_role_and_label(Role::RadioButton, "ESKF3").click();
    h.run();
    h.get_by_role_and_label(Role::RadioButton, "LQR").click();
    h.run();
    h.get_by_label("Build features: hil,ctl-lqr");
    h.get_by_label("Flash ESKF3 with LQR (HIL image)");
    assert!(
        h.get_by_label("Normal flight image")
            .accesskit_node()
            .is_disabled()
    );
    for name in ["Mahony", "ESKF1", "ESKF2", "EKF1", "EKF2"] {
        assert!(
            h.get_by_role_and_label(Role::RadioButton, name)
                .accesskit_node()
                .is_disabled(),
            "{name} is blocked with a lab controller"
        );
    }
    assert!(
        !h.get_by_role_and_label(Role::RadioButton, "ESKF3")
            .accesskit_node()
            .is_disabled()
    );
    h.get_by_role_and_label(Role::RadioButton, "CascadedPid")
        .click();
    h.run();
    h.get_by_label("Build features: hil");
    assert!(
        !h.get_by_role_and_label(Role::RadioButton, "Mahony")
            .accesskit_node()
            .is_disabled()
    );
}

#[test]
fn a_controller_other_than_the_one_flashed_is_not_a_match_and_the_fallback_text_is_a_red_line() {
    let mut h = harness(connected_with(&["estimator ESKF3, controller LQR"]), true);
    h.run();
    h.get_by_label("The board reports: LQR");
    assert!(
        h.query_by_label_contains("safety fallback has latched")
            .is_none()
    );
    let mut h = harness(
        connected_with(&[
            "estimator ESKF3, controller LQR",
            "LQR torque refused: PID torque until reset",
        ]),
        true,
    );
    h.run();
    assert_eq!(
        h.query_all_by_label_contains("safety fallback has latched")
            .count(),
        1
    );
}

#[test]
fn a_board_without_the_identity_line_is_unknown_and_one_with_it_is_named() {
    let mut h = harness(connected_with(&["HOVREF saved"]), true);
    h.run();
    h.get_by_label("The board runs: unknown (image predates the identity line).");
    let mut h = harness(
        connected_with(&["estimator Mahony, controller CascadedPid"]),
        true,
    );
    h.run();
    h.get_by_label("The board runs estimator Mahony, controller CascadedPid.");
    h.get_by_label("The board reports: CascadedPid");
    assert_eq!(h.query_all_by_label("Angle only").count(), 4);
    h.get_by_label("Flight state:");
    h.get_by_label("not reported yet");
    assert_eq!(
        h.query_all_by_label_contains("This firmware sends no estimator state")
            .count(),
        1
    );
    h.get_by_label("No attitude message received.");
    h.get_by_label("HIGHRES_IMU (IMU readings): not received");
}

fn num(name: &str, value: f64) -> Field {
    Field {
        name: name.into(),
        value: FieldValue::Number { value_meas: value },
    }
}

fn put(state: &mut VehicleState, id: u32, name: &str, fields: Vec<Field>, seen: f64) {
    state.messages.entries.insert(
        MessageKey {
            system_id: 1,
            component_id: 1,
            message_id: id,
            instance: 0,
        },
        MessageEntry {
            name: name.into(),
            label: name.into(),
            count: 1,
            rate_hz: 10.0,
            last_seen: Duration::from_secs_f64(seen),
            fields,
        },
    );
}

fn estimate_state(seen: f64, flags: &str, down: f64) -> VehicleState {
    let mut state = connected_with(&[]);
    let tilt = 10.0_f64.to_radians() / 2.0;
    put(
        &mut state,
        31,
        "ATTITUDE_QUATERNION",
        vec![
            num("q1", tilt.cos()),
            num("q2", tilt.sin()),
            num("q3", 0.0),
            num("q4", 0.0),
            num("rollspeed", 0.5),
            num("pitchspeed", 0.0),
            num("yawspeed", 0.0),
        ],
        seen,
    );
    put(
        &mut state,
        32,
        "LOCAL_POSITION_NED",
        vec![
            num("x", f64::NAN),
            num("y", f64::NAN),
            num("z", down),
            num("vx", f64::NAN),
            num("vy", f64::NAN),
            num("vz", -0.25),
        ],
        seen,
    );
    put(
        &mut state,
        230,
        "ESTIMATOR_STATUS",
        vec![
            num("pos_horiz_accuracy", f64::NAN),
            num("pos_vert_accuracy", 0.4),
            Field {
                name: "flags".into(),
                value: FieldValue::Text(flags.into()),
            },
        ],
        seen,
    );
    state
}

#[test]
fn a_board_with_height_but_no_heading_shows_what_is_valid_and_what_it_can_fly() {
    let state = estimate_state(
        29.95,
        "ESTIMATOR_VELOCITY_VERT | ESTIMATOR_POS_VERT_ABS",
        -2.5,
    );
    let mut h = harness(state, true);
    h.run();
    h.get_by_label("What is valid right now");
    assert_eq!(h.query_all_by_label("valid").count(), 4);
    assert_eq!(h.query_all_by_label("not valid").count(), 6);
    h.get_by_label("roll 10.0°  pitch 0.0°");
    h.get_by_label("not valid (no heading)");
    h.get_by_label("roll 28.6 °/s  pitch 0.0 °/s  yaw 0.0 °/s");
    h.get_by_label("2.50 m");
    h.get_by_label("0.25 m/s");
    h.get_by_label("0.40 m");
    h.get_by_label("With what is valid now this estimator can fly: Angle, Altitude.");
    h.get_by_label("ATTITUDE_QUATERNION (attitude and rates): 10.0 Hz, last 0 s ago");
    h.get_by_label("ESTIMATOR_STATUS (validity flags and accuracy): 10.0 Hz, last 0 s ago");
    assert!(
        h.query_by_label_contains("This firmware sends no estimator state")
            .is_none()
    );
}

#[test]
fn a_full_estimate_shows_the_heading_and_can_fly_every_mode() {
    let mut state = estimate_state(29.95, "ESTIMATOR_ATTITUDE", -1.0);
    for name in ["x", "y", "vx", "vy"] {
        let entry = state
            .messages
            .entries
            .values_mut()
            .find(|e| e.name == "LOCAL_POSITION_NED")
            .expect("position message");
        for field in &mut entry.fields {
            if field.name == name {
                field.value = FieldValue::Number { value_meas: 1.5 };
            }
        }
    }
    let mut h = harness(state, true);
    h.run();
    h.get_by_label("roll 10.0°  pitch 0.0°");
    h.get_by_label("000°");
    h.get_by_label("north 1.50 m  east 1.50 m");
    h.get_by_label("north 1.50 m/s  east 1.50 m/s");
}

#[test]
fn a_stream_that_stopped_is_stale_and_hides_the_values() {
    let state = estimate_state(20.0, "ESTIMATOR_ATTITUDE", -1.0);
    let mut h = harness(state, true);
    h.run();
    assert_eq!(
        h.query_all_by_label_contains("Stale: the board has stopped")
            .count(),
        1
    );
    assert!(h.query_by_label("What is valid right now").is_none());
    h.get_by_label("ATTITUDE_QUATERNION (attitude and rates): 10.0 Hz, last 10 s ago, stale");
}
