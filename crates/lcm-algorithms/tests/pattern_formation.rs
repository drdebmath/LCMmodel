//! Integration tests for Pattern Formation (anonymous, any scheduler, any frame).
//!
//! Adapted from Shiva498689's `sqpf-clean` branch of `Shiva498689/LCMmodel`; the
//! tests that were there read the world's axes, so they are replaced by ones that
//! prove what the robots may and may not use: their own frame, no identities, no
//! order of the simulator's list, no counts the multiplicity model withholds.

use lcm_algorithms::{simulation, PatternFormation};
use lcm_core::{
    Algorithm, FaultSelection, Frames, IdModel, LocalFrame, Look, Model, MultiplicityModel,
    PatternShape, Point, Rng, RobotState, SchedulerKind, Scratch, SimConfig, Simulation,
    StopReason, View, ViewModel,
};

fn cfg(shape: PatternShape) -> SimConfig {
    let n = PatternFormation::of(&SimConfig {
        target_pattern: shape,
        ..SimConfig::default()
    })
    .unwrap()
    .len();
    SimConfig {
        algorithm: "PatternFormation".to_owned(),
        target_pattern: shape,
        num_of_robots: u32::try_from(n).unwrap(),
        max_events: Some(2_000_000),
        ..SimConfig::default()
    }
}

fn run(config: &SimConfig) -> (Simulation, StopReason) {
    let mut sim = simulation(config).expect("builds");
    let reason = sim.advance(lcm_core::Budget {
        max_events: u64::MAX,
        until_time: f64::INFINITY,
    });
    (sim, reason)
}

/// The robots' positions are the pattern's points, up to translation, rotation,
/// reflection and scale: the sorted pairwise distances, in units of the RMS
/// radius, are the pattern's, and so are the robots' distances from their centre.
fn is_pattern(positions: &[Point], pattern: &[Point]) -> bool {
    let signature = |pts: &[Point]| {
        let n = pts.len() as f64;
        let (cx, cy) = (
            pts.iter().map(|p| p.x).sum::<f64>() / n,
            pts.iter().map(|p| p.y).sum::<f64>() / n,
        );
        let r = (pts
            .iter()
            .map(|p| (p.x - cx).powi(2) + (p.y - cy).powi(2))
            .sum::<f64>()
            / n)
            .sqrt();
        let mut d: Vec<f64> = pts
            .iter()
            .enumerate()
            .flat_map(|(i, a)| {
                pts[i + 1..]
                    .iter()
                    .map(move |b| (a.x - b.x).hypot(a.y - b.y) / r)
            })
            .collect();
        d.sort_by(f64::total_cmp);
        d
    };
    signature(positions)
        .iter()
        .zip(signature(pattern))
        .all(|(a, b)| (a - b).abs() < 5e-3)
}

fn positions(sim: &Simulation) -> Vec<Point> {
    sim.robots().pos.clone()
}

fn formed_ok(config: &SimConfig, label: &str) {
    let pattern: Vec<Point> = match &config.target_points {
        Some(p) => p.iter().map(|p| Point::new(p[0], p[1])).collect(),
        None => lcm_algorithms::sq_pattern_formation::shape_points(config.target_pattern),
    };
    let (sim, reason) = run(config);
    assert!(sim.ended(), "{label}: ended with {reason:?}");
    assert!(
        sim.robots().terminated.iter().all(|&t| t),
        "{label}: a robot did not terminate ({reason:?})"
    );
    assert!(
        is_pattern(&positions(&sim), &pattern),
        "{label}: not the pattern"
    );
}

#[test]
fn every_shape_forms_under_every_scheduler_and_frame() {
    let shapes = [
        PatternShape::Star,
        PatternShape::Circle,
        PatternShape::Square,
        PatternShape::Triangle,
        PatternShape::Pentagon,
        PatternShape::Hexagon,
        PatternShape::Line,
        PatternShape::Cross,
        PatternShape::Heart,
    ];
    for shape in shapes {
        for (scheduler, name) in [
            (SchedulerKind::Async, "async"),
            (SchedulerKind::Ssync, "ssync"),
            (SchedulerKind::Fsync, "fsync"),
            (SchedulerKind::Sequential, "sequential"),
        ] {
            for frames in [Frames::Global, Frames::Rotated, Frames::Disoriented] {
                for seed in [1_u64, 2] {
                    let config = SimConfig {
                        scheduler,
                        frames,
                        random_seed: seed,
                        ..cfg(shape)
                    };
                    formed_ok(&config, &format!("{shape:?} {name} {frames:?} seed {seed}"));
                }
            }
        }
    }
}

#[test]
fn custom_points_are_formed_one_robot_per_point() {
    // An arrow of 7 user points for 7 robots (asymmetric, so it has a mirror image).
    let given = [
        [0.0, 0.0],
        [4.0, 0.0],
        [8.0, 0.0],
        [6.0, 2.0],
        [6.0, -2.0],
        [2.0, 0.5],
        [2.0, -1.5],
    ];
    for scheduler in [SchedulerKind::Async, SchedulerKind::Sequential] {
        let config = SimConfig {
            algorithm: "PatternFormation".to_owned(),
            num_of_robots: 7,
            random_seed: 3,
            scheduler,
            frames: Frames::Disoriented,
            target_points: Some(given.to_vec()),
            max_events: Some(2_000_000),
            ..SimConfig::default()
        };
        formed_ok(&config, &format!("custom {scheduler:?}"));
    }
}

#[test]
fn identities_play_no_part() {
    // The same start gives the same run under every labelling of the robots.
    let base = SimConfig {
        scheduler: SchedulerKind::Sequential,
        random_seed: 5,
        ..cfg(PatternShape::Cross)
    };
    let end = |ids| {
        let (sim, _) = run(&SimConfig {
            ids,
            ..base.clone()
        });
        positions(&sim)
    };
    let anonymous = end(IdModel::Anonymous);
    for ids in [IdModel::Homonymous, IdModel::Unique, IdModel::Legacy] {
        let other = end(ids);
        for (a, b) in anonymous.iter().zip(&other) {
            assert!(
                (a.x - b.x).hypot(a.y - b.y) < 1e-9,
                "{ids:?} changed the run"
            );
        }
    }
}

fn model() -> Model {
    Model {
        precision: 5,
        eps: 1e-5,
        visibility: f64::INFINITY,
        width_bound: None,
        height_bound: None,
        multiplicity: MultiplicityModel::Weak,
    }
}

fn view_of(points: &[Point], ids: &[u32]) -> View {
    let mut v = View::default();
    for (p, id) in points.iter().zip(ids) {
        v.id.push(*id);
        v.pos.push(*p);
        v.state.push(RobotState::Wait);
        v.terminated.push(false);
        v.frozen.push(false);
    }
    v
}

fn decide(
    algorithm: &PatternFormation,
    points: &[Point],
    ids: &[u32],
    me: usize,
    eps: f64,
) -> Point {
    let view = view_of(points, ids);
    let m = Model { eps, ..model() };
    algorithm
        .compute(
            &Look {
                me: ids[me],
                me_index: me,
                position: points[me],
                view: &view,
                model: &m,
                memory_model: Default::default(),
                light_palette_size: 0,
            },
            &mut Rng::new(1),
            &mut Scratch::default(),
        )
        .target
}

fn scatter(n: usize, rng: &mut Rng) -> Vec<Point> {
    (0..n)
        .map(|_| Point::new(rng.uniform(-100.0, 100.0), rng.uniform(-100.0, 100.0)))
        .collect()
}

#[test]
fn the_decision_is_the_same_from_every_private_frame() {
    // Robots with a common handedness (rotated, compass) turn the pattern; robots
    // without (disoriented) may also flip it. Either way every frame gives the same point.
    let (mut rng, mut frames) = (Rng::new(9), Rng::new(4));
    for (model, chiralities) in [
        (Frames::Rotated, vec![true]),
        (Frames::Disoriented, vec![true, false]),
    ] {
        let algorithm = PatternFormation::of(&SimConfig {
            frames: model,
            ..SimConfig::default()
        })
        .unwrap();
        for _ in 0..60 {
            let points = scatter(algorithm.len(), &mut rng);
            let ids: Vec<u32> = (0..10).collect();
            let me = rng.index(10);
            let global = decide(&algorithm, &points, &ids, me, 1e-5);
            for &chirality in &chiralities {
                let frame = LocalFrame::random(points[me], &mut frames, chirality);
                let local: Vec<Point> = points.iter().map(|p| frame.to_local(*p)).collect();
                let back =
                    frame.to_global(decide(&algorithm, &local, &ids, me, 1e-5 * frame.scale));
                assert!(
                    (back.x - global.x).hypot(back.y - global.y) < 1e-6,
                    "{model:?}, chirality {chirality}: {back:?} vs {global:?}"
                );
            }
        }
    }
}

#[test]
fn the_decision_ignores_ids_and_the_order_of_the_list() {
    let algorithm = PatternFormation::of(&SimConfig::default()).unwrap();
    let mut rng = Rng::new(21);
    for _ in 0..60 {
        let points = scatter(10, &mut rng);
        let ids: Vec<u32> = (0..10).collect();
        let me = rng.index(10);
        let reference = decide(&algorithm, &points, &ids, me, 1e-5);
        // Other ids for the same robots.
        let other_ids: Vec<u32> = ids.iter().map(|i| 7 * i + 3).collect();
        let same = decide(&algorithm, &points, &other_ids, me, 1e-5);
        // The robots listed in another order.
        let mut order: Vec<usize> = (0..10).collect();
        for i in (1..10).rev() {
            order.swap(i, rng.index(i + 1));
        }
        let shuffled: Vec<Point> = order.iter().map(|&k| points[k]).collect();
        let at = order.iter().position(|&k| k == me).unwrap();
        let moved = decide(&algorithm, &shuffled, &ids, at, 1e-5);
        for p in [same, moved] {
            assert!((p.x - reference.x).hypot(p.y - reference.y) < 1e-9);
        }
    }
}

#[test]
fn robots_sharing_a_point_are_not_counted_or_told_apart() {
    // Two robots on one point: with any multiplicity model they look like one
    // point, the swarm is not the pattern's size, and everybody waits.
    let config = SimConfig {
        initial_positions: Some(vec![[0.0, 0.0], [0.0, 0.0], [50.0, 10.0], [-40.0, 60.0]]),
        ..cfg(PatternShape::Square)
    };
    for multiplicity in [
        MultiplicityModel::None,
        MultiplicityModel::Weak,
        MultiplicityModel::Strong,
    ] {
        let (sim, reason) = run(&SimConfig {
            multiplicity,
            scheduler: SchedulerKind::Sequential,
            ..config.clone()
        });
        assert_eq!(reason, StopReason::Stalled, "{multiplicity:?}");
        assert!(sim.robots().terminated.iter().all(|&t| !t));
    }
}

#[test]
fn it_refuses_settings_outside_its_model() {
    let refusal = |config: &SimConfig| simulation(config).err().expect("refused").to_string();
    let limited = SimConfig {
        visibility_radius: Some(100.0),
        ..cfg(PatternShape::Star)
    };
    assert!(refusal(&limited).contains("see all the others"));
    let blocked = SimConfig {
        obstructed_visibility: true,
        ..cfg(PatternShape::Star)
    };
    assert!(refusal(&blocked).contains("see all the others"));
    let defected = SimConfig {
        view_model: ViewModel::PointsDefected {
            max_dropped: 1,
            k_seen: 1,
        },
        ..cfg(PatternShape::Star)
    };
    assert!(refusal(&defected).contains("see all the others"));
    let faulty = SimConfig {
        num_of_faults: 1,
        fault_type: FaultSelection::Crash,
        ..cfg(PatternShape::Star)
    };
    assert!(refusal(&faulty).contains("no faulty robots"));
    for robots in [2, 9, 11] {
        let message = refusal(&SimConfig {
            num_of_robots: robots,
            ..cfg(PatternShape::Star)
        });
        assert!(message.contains("exactly 10 robots"), "{robots}: {message}");
    }
    let one_point = SimConfig {
        num_of_robots: 1,
        target_points: Some(vec![[0.0, 0.0]]),
        ..cfg(PatternShape::Star)
    };
    assert!(refusal(&one_point).contains("at least 2 points"));
    // Any frame, any labelling and any multiplicity model is inside the model.
    for frames in [
        Frames::Rotated,
        Frames::Disoriented,
        Frames::OneAxis,
        Frames::Compass,
    ] {
        for ids in [IdModel::Anonymous, IdModel::Homonymous, IdModel::Unique] {
            assert!(simulation(&SimConfig {
                frames,
                ids,
                ..cfg(PatternShape::Star)
            })
            .is_ok());
        }
    }
}

#[test]
fn notes_state_the_model() {
    let inside = lcm_algorithms::notes("PatternFormation", &cfg(PatternShape::Star));
    assert!(
        inside[0].contains("cannot tell one another apart"),
        "{inside:?}"
    );
    assert!(inside[0].contains("reflection"));
    let fat = SimConfig {
        body_model: lcm_core::BodyModel::Fat,
        ..cfg(PatternShape::Star)
    };
    assert!(lcm_algorithms::notes("PatternFormation", &fat)
        .iter()
        .any(|n| n.contains("bodies")));
}

#[test]
fn pattern_formation_is_registered_under_its_ui_key() {
    let entry = lcm_algorithms::REGISTRY
        .iter()
        .find(|e| e.key == "PatternFormation")
        .expect("PatternFormation must be registered");
    assert_eq!(entry.name, "Pattern Formation");
    assert!(simulation(&cfg(PatternShape::Star)).is_ok());
}
