use lcm_core::{geom::dist, BodyModel, SchedulerKind, SimConfig, StopReason};

#[test]
fn twelve_disk_robots_finish_without_overlapping() {
    for algorithm in ["Gathering", "GoToCenter"] {
        for scheduler in [SchedulerKind::Async, SchedulerKind::KAsync] {
            let config = SimConfig {
                algorithm: algorithm.to_owned(),
                num_of_robots: 12,
                body_model: BodyModel::Fat,
                robot_radius: 4.0,
                scheduler,
                max_events: Some(20_000),
                ..SimConfig::default()
            };
            let mut sim = lcm_algorithms::simulation(&config).unwrap();
            let check_overlap = |sim: &lcm_core::Simulation, t| {
                for i in 0..12 {
                    for j in i + 1..12 {
                        assert!(
                            dist(sim.position_at(i, t), sim.position_at(j, t)) >= 8.0,
                            "{algorithm} {scheduler:?}: robots {i} and {j} overlap at {t}"
                        );
                    }
                }
            };
            let reason = loop {
                if let Some(next) = sim.next_event_time() {
                    check_overlap(&sim, f64::midpoint(sim.time(), next));
                }
                match sim.step_checked() {
                    Ok(step) => check_overlap(&sim, step.time),
                    Err(reason) => break reason,
                }
            };
            assert!(
                matches!(reason, StopReason::Ended | StopReason::Stalled),
                "{algorithm} {scheduler:?}: {reason:?}"
            );
        }
    }
}
