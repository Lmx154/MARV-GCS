//! Headless test of the Development view: the seven steps a person reads top to bottom, what each offers, and what is
//! locked until it can work, with nothing started.

use eframe::egui::accesskit::{Role, Toggled};
use egui_kittest::Harness;
use egui_kittest::kittest::{NodeT, Queryable};
use gcs_mavlink::{Access, VehicleState};
use marv_gcs::views::{self, ViewCtx};

fn harness() -> Harness<'static> {
    let mut view = views::all()
        .into_iter()
        .find(|v| v.name() == "Development")
        .expect("Development view is registered");
    let state = Box::leak(Box::new(VehicleState::default()));
    Harness::builder()
        .with_size(eframe::egui::vec2(1200.0, 2600.0))
        .build_ui(move |ui| {
            let mut commands = Vec::new();
            let mut cx = ViewCtx {
                state,
                commands: &mut commands,
                now: None,
                access: Access::Operate,
            };
            view.update(state, None);
            view.ui(ui, &mut cx);
        })
}

#[test]
fn the_tab_is_registered_after_motors() {
    let names: Vec<&str> = views::all().iter().map(|v| v.name()).collect();
    assert_eq!(names.last(), Some(&"Development"));
}

#[test]
fn the_page_is_six_steps_in_order_with_their_controls() {
    let mut h = harness();
    h.run();
    for title in [
        "1 · Simulated flight: what this is",
        "2 · The board",
        "3 · Vehicle and environment",
        "4 · 3D view",
        "5 · Fly it yourself — your ELRS transmitter",
        "6 · Run tests — the test controller",
    ] {
        h.get_by_label(title);
    }
    h.get_by_label_contains("so no motor can spin");
    h.get_by_label(
        "Both use the same HIL image; the simulator restarts the board when you switch.",
    );
    h.get_by_label("Flash HIL image");
    h.get_by_label("Restore flight image");
    h.get_by_label("Connect the GCS to the board");
    h.get_by_label("The ground station is not connected to the board.");
    for preset in [
        "Stock",
        "Light 992 g",
        "Heavy rig 1518 g",
        "Props worn 0.85",
    ] {
        h.get_by_label(preset);
    }
    h.get_by_role_and_label(Role::SpinButton, "Extra payload");
    h.get_by_role_and_label(Role::SpinButton, "Motor and propeller strength");
    h.get_by_role_and_label(Role::SpinButton, "Wind speed");
    h.get_by_role_and_label(Role::SpinButton, "Wind from");
    h.get_by_role_and_label(Role::SpinButton, "Gusts");
    h.get_by_label("Wind direction dial");
    h.get_by_label_contains("The wind model is simple");
    h.get_by_label("Show in Gazebo (MARV world)");
    h.get_by_label_contains("Gazebo is closed. The button opens the MARV world");
    h.get_by_label_contains(
        "Arm with its arm switch; its mode switch picks Angle, Altitude or Position",
    );
    h.get_by_label_contains("the board accepts mission Start only from the radio");
    h.get_by_label("Start simulation");
    h.get_by_label("Not running. Start it once step 2 shows the HIL image.");
    h.get_by_label("Hover reference (adaptive thrust)");
    h.get_by_label_contains("Connect the GCS in step 2 to see the board's hover reference");
    h.get_by_label_contains("The hover reference is the thrust the drone believes it needs");
    h.get_by_label_contains("Each test is a script played by the test controller");
}

#[test]
fn there_are_no_on_screen_sticks() {
    let mut h = harness();
    h.run();
    for name in [
        "Arm",
        "Disarm",
        "Center",
        "On-screen sticks (no radio needed)",
        "My ELRS transmitter",
    ] {
        assert!(h.query_by_label(name).is_none(), "{name} is gone");
    }
    assert!(h.query_all_by_label("Throttle").next().is_none());
    assert!(h.query_by_label_contains("Left stick").is_none());
}

#[test]
fn a_preset_selects_itself_and_the_flight_image_needs_a_second_click() {
    let mut h = harness();
    h.run();
    h.get_by_label("Props worn 0.85").click();
    h.run();
    let on = |h: &Harness, name: &str| {
        h.get_by_label(name).accesskit_node().toggled() == Some(Toggled::True)
    };
    assert!(on(&h, "Props worn 0.85"));
    assert!(!on(&h, "Stock"));
    if !h
        .get_by_label("Restore flight image")
        .accesskit_node()
        .is_disabled()
    {
        h.get_by_label("Restore flight image").click();
        h.run();
        h.get_by_label("Confirm: Restore flight image");
    }
}
