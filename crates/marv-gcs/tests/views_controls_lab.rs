use std::time::Duration;

use eframe::egui::accesskit::Role;
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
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
    for name in ["ESKF3", "Mahony", "ESKF1", "ESKF2", "MahonyBaro"] {
        h.get_by_role_and_label(Role::RadioButton, name);
    }
    assert!(
        !h.get_by_role_and_label(Role::RadioButton, "ESKF3")
            .accesskit_node()
            .is_disabled()
    );
    assert!(
        !h.get_by_role_and_label(Role::RadioButton, "Mahony")
            .accesskit_node()
            .is_disabled()
    );
    for name in ["ESKF1", "ESKF2", "MahonyBaro"] {
        assert!(
            h.get_by_role_and_label(Role::RadioButton, name)
                .accesskit_node()
                .is_disabled(),
            "{name} is coming, not selectable"
        );
    }
    assert_eq!(h.query_all_by_label("Coming").count(), 3);
    assert_eq!(h.query_all_by_label("Available").count(), 2);
    h.get_by_label("IMU, barometer, compass, GNSS");
    h.get_by_label("IMU only");
    h.get_by_label("Angle only");
    h.get_by_label_contains("descend blind");
    h.get_by_label("Build features: hil");
    h.get_by_label("Flash ESKF3 (HIL image)");
    h.get_by_label(
        "CascadedPid (the only controller today); controller choice comes after the estimators",
    );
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
    assert_eq!(h.query_all_by_label("Angle only").count(), 2);
    h.get_by_label("Flight state:");
    h.get_by_label("not reported yet");
    h.get_by_label("No attitude message received: this firmware does not send one.");
    h.get_by_label("HIGHRES_IMU (IMU readings): not received");
}
