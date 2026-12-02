use lcm_core::{
    geom::dist, Algorithm, BodyModel, Budget, Decision, FaultKind, FaultSelection, Frames, IdModel,
    Look, MemoryModel, OverlayUpdate, Plan, Point, Rng, ScheduleEnd, SchedulerKind, Scratch,
    SimConfig, Simulation, SsyncPolicy, StopReason, TurnGap, ViewModel,
};

struct Rule(fn(&Look<'_>) -> Decision);

impl Algorithm for Rule {
    fn key(&self) -> &'static str {
        "Test"
    }
    fn compute(&self, look: &Look<'_>, _: &mut Rng, _: &mut Scratch) -> Decision {
        self.0(look)
    }
}

fn decision(target: Point, color: Option<u8>) -> Decision {
    Decision {
        target,
        terminate: false,
        overlay: OverlayUpdate::Keep,
        color,
    }
}

fn config(positions: &[[f64; 2]], scheduler: SchedulerKind) -> SimConfig {
    SimConfig {
        num_of_robots: positions.len().try_into().unwrap(),
        initial_positions: Some(positions.to_vec()),
        scheduler,
        turn_gap: TurnGap::None,
        sampling_rate: 1000.0,
        ..SimConfig::default()
    }
}

fn sim(config: &SimConfig, rule: fn(&Look<'_>) -> Decision) -> Simulation {
    Simulation::new(config, Plan::single(Box::new(Rule(rule)))).unwrap()
}

fn run(sim: &mut Simulation) -> StopReason {
    sim.advance(Budget {
        max_events: 500,
        until_time: f64::INFINITY,
    })
}

#[test]
fn disk_cannot_tunnel_through_a_stationary_robot() {
    let mut cfg = config(&[[0., 0.], [6., 0.]], SchedulerKind::Ssync);
    cfg.rounds = Some(vec![vec![0]]);
    cfg.max_rounds = Some(1);
    cfg.body_model = BodyModel::Fat;
    cfg.robot_radius = 1.0;
    let rule = |_: &Look<'_>| decision(Point::new(10., 0.), None);
    let mut fat = sim(&cfg, rule);
    assert_eq!(run(&mut fat), StopReason::MaxRounds);
    let x = fat.robots().pos[0].x;
    assert!(x < 4.0 && x > 3.999_999);
    assert_eq!(fat.robots().target[0], Some(Point::new(10., 0.)));

    cfg.body_model = BodyModel::Point;
    let mut point = sim(&cfg, rule);
    assert_eq!(run(&mut point), StopReason::MaxRounds);
    assert_eq!(point.robots().pos[0], Point::new(10., 0.));
}

#[test]
fn simultaneous_crossing_trajectories_are_disjoint() {
    let mut cfg = config(&[[-5., 0.], [0., -5.]], SchedulerKind::Fsync);
    cfg.body_model = BodyModel::Fat;
    cfg.robot_radius = 1.0;
    cfg.max_rounds = Some(1);
    let mut s = sim(&cfg, |look| {
        decision(
            if look.me == 0 {
                Point::new(5., 0.)
            } else {
                Point::new(0., 5.)
            },
            None,
        )
    });
    s.step_checked().unwrap();
    s.step_checked().unwrap();
    for i in 0..=200 {
        let t = f64::from(i) / 20.0;
        assert!(
            dist(s.position_at(0, t), s.position_at(1, t)) > 2.0,
            "t={t}"
        );
    }
    assert_eq!(run(&mut s), StopReason::MaxRounds);
    assert_eq!(s.robots().pos[0], Point::new(5., 0.));
    assert!(s.robots().pos[1].y < -2.0);
}

#[test]
fn fat_starts_reject_overlap_and_allow_separation_from_contact() {
    let mut cfg = config(&[[0., 0.], [1.9, 0.]], SchedulerKind::Fsync);
    cfg.body_model = BodyModel::Fat;
    cfg.robot_radius = 1.0;
    let rule = |look: &Look<'_>| decision(Point::new(2. * look.position.x - 1., 0.), None);
    let result = Simulation::new(&cfg, Plan::single(Box::new(Rule(rule))));
    assert!(matches!(result, Err(e) if e.to_string().contains("overlap")));
    cfg.initial_positions = Some(vec![[0., 0.], [2., 0.]]);
    cfg.max_rounds = Some(1);
    let mut s = sim(&cfg, rule);
    assert_eq!(run(&mut s), StopReason::MaxRounds);
    assert_eq!(
        s.robots().pos,
        vec![Point::new(-1., 0.), Point::new(3., 0.)]
    );
}

#[test]
fn persistent_colors_obey_visibility_and_are_snapshotted_before_round_updates() {
    let mut cfg = config(&[[0., 0.], [10., 0.]], SchedulerKind::Fsync);
    cfg.max_rounds = Some(2);
    for (memory, expected) in [
        (MemoryModel::Oblivious, vec![0, 0]),
        (MemoryModel::Fsta, vec![2, 1]),
        (MemoryModel::Fcom, vec![2, 2]),
        (MemoryModel::Lights, vec![2, 2]),
    ] {
        cfg.memory_model = memory;
        let mut s = sim(&cfg, |look| {
            if look.light_palette_size == 0 {
                assert!(look.view.colors.is_empty());
                return decision(look.position, Some(2));
            }
            let own = look.own_color();
            let other = look.view.colors[1 - look.me_index];
            assert!(own.is_some() || other.is_some());
            let color = if look.me == 0 {
                [own, other].iter().flatten().copied().max().unwrap() + 1
            } else {
                // In round 2, observing 2 would mean reading robot 0's new colour.
                assert_ne!(other, Some(2));
                other.unwrap_or(0) + 1
            };
            decision(look.position, Some(color))
        });
        assert_eq!(
            run(&mut s),
            if memory == MemoryModel::Oblivious {
                StopReason::Stalled
            } else {
                StopReason::MaxRounds
            }
        );
        assert_eq!(s.robots().color, expected, "{memory:?}");
    }
}

#[test]
fn palette_bounds_leave_the_color_unchanged() {
    let mut cfg = config(&[[0., 0.]], SchedulerKind::Fsync);
    cfg.memory_model = MemoryModel::Fsta;
    cfg.light_palette_size = 2;
    cfg.max_rounds = Some(2);
    let mut s = sim(&cfg, |look| {
        decision(look.position, look.own_color().map(|c| c + 1))
    });
    assert_eq!(run(&mut s), StopReason::MaxRounds);
    assert_eq!(s.robots().color, vec![1]);
}

#[test]
fn one_axis_keeps_east_and_draws_private_handedness_and_scale() {
    let mut cfg = config(&[[0., 0.], [10., 0.], [0., 10.]], SchedulerKind::Ssync);
    cfg.frames = Frames::OneAxis;
    cfg.rounds = Some(vec![vec![0, 1, 2]]);
    cfg.schedule_end = ScheduleEnd::Repeat;
    cfg.max_rounds = Some(16);
    let mut s = sim(&cfg, |look| {
        assert_eq!(look.position, Point::default());
        let dx = look.view.pos[1].x - look.view.pos[0].x;
        assert!((5.0..=20.0).contains(&dx));
        assert_eq!(look.view.pos[1].y, look.view.pos[0].y);
        decision(look.position, None)
    });
    let mut scales = Vec::new();
    let mut handedness = [false; 2];
    while s.step_checked().is_ok() {
        if let Some(frame) = s.last_frames()[0] {
            scales.push(frame.scale);
            handedness[usize::from(frame.reflect)] = true;
        }
    }
    assert_eq!(handedness, [true, true]);
    assert!(scales.iter().any(|&scale| scale != scales[0]));
}

#[test]
fn defects_drop_in_order_after_occlusion_and_keep_self() {
    let mut cfg = config(
        &[[0., 0.], [1., 0.], [2., 0.], [0., 4.]],
        SchedulerKind::Fsync,
    );
    cfg.obstructed_visibility = true;
    let rule = |look: &Look<'_>| decision(look.position, None);
    for (view, sight) in [
        (ViewModel::Full, [1, 1, 2, 1]),
        (ViewModel::PointsDefected { max_dropped: 1 }, [1, 3, 2, 1]),
        (ViewModel::DistanceDefected { max_dropped: 1 }, [1, 1, 2, 3]),
        (ViewModel::PointsDefected { max_dropped: 100 }, [1, 3, 2, 3]),
    ] {
        cfg.view_model = view;
        let mut s = sim(&cfg, rule);
        assert_eq!(s.inspect_sight(0, 0.), sight);
    }
    cfg.view_model = ViewModel::AdversarialDefected { max_dropped: 1 };
    let mut a = sim(&cfg, rule);
    let mut b = sim(&cfg, rule);
    for _ in 0..24 {
        assert_eq!(a.inspect_sight(0, 0.), b.inspect_sight(0, 0.));
        let _ = a.preview_target(0);
        assert_eq!(a.inspect_sight(0, 0.), b.inspect_sight(0, 0.));
        a.step_checked().unwrap();
        b.step_checked().unwrap();
    }
}

#[test]
fn labels_and_colors_stay_aligned_with_defected_view() {
    let mut cfg = config(&[[0., 0.], [1., 0.], [3., 0.]], SchedulerKind::Ssync);
    cfg.view_model = ViewModel::PointsDefected { max_dropped: 1 };
    cfg.rounds = Some(vec![vec![2]]);
    cfg.max_rounds = Some(1);
    cfg.memory_model = MemoryModel::Lights;
    for ids in [IdModel::Anonymous, IdModel::Homonymous, IdModel::Unique] {
        cfg.ids = ids;
        let mut s = sim(&cfg, |look| {
            assert_eq!(look.view.id, [0, 2]);
            assert_eq!(look.me_index, 1);
            assert_eq!(look.view.colors, [Some(0), Some(0)]);
            decision(
                look.position,
                look.own_label().map(|label| label.try_into().unwrap()),
            )
        });
        let _ = s.step_checked().unwrap();
        match ids {
            IdModel::Anonymous => assert_eq!(s.robots().label, vec![None; 3]),
            IdModel::Homonymous => assert_eq!(s.robots().label, vec![Some(0), Some(1), Some(0)]),
            IdModel::Unique => assert_eq!(s.robots().color[2], 2),
        }
    }
}

#[test]
fn mobility_fault_computes_and_signals_before_recovery() {
    let mut cfg = config(&[[0., 0.]], SchedulerKind::Fsync);
    cfg.turn_gap = TurnGap::Random;
    cfg.fault_type = FaultSelection::Mobility;
    cfg.num_of_faults = 1;
    cfg.memory_model = MemoryModel::Fsta;
    cfg.max_rounds = Some(3);
    let rule = |look: &Look<'_>| decision(Point::new(look.position.x + 2., 0.), Some(1));
    let mut permanent = sim(&cfg, rule);
    assert_eq!(run(&mut permanent), StopReason::MaxRounds);
    assert_eq!(permanent.robots().color[0], 1);
    assert_eq!(permanent.robots().travelled[0], 0.);
    assert_eq!(permanent.robots().fault[0], FaultKind::Mobility);
    assert!(!permanent.robots().terminated[0]);

    cfg.mobility_fault_until = Some(permanent.time());
    cfg.max_rounds = Some(8);
    let mut transient = sim(&cfg, rule);
    transient.step_checked().unwrap();
    assert_eq!(transient.robots().color[0], 1);
    assert_eq!(transient.robots().travelled[0], 0.);
    assert_eq!(run(&mut transient), StopReason::MaxRounds);
    assert!(transient.robots().travelled[0] > 0.);
    assert!(!transient.mobility_blocked(0, transient.time()));
}

#[test]
fn round_robin_matches_sequential_and_adversarial_defers_to_bound() {
    let mut cfg = config(&[[0., 0.], [5., 0.], [10., 0.]], SchedulerKind::Sequential);
    cfg.max_turns = Some(6);
    let rule = |look: &Look<'_>| decision(Point::new(look.position.x + 1., 0.), None);
    let mut sequential = sim(&cfg, rule);
    cfg.scheduler = SchedulerKind::Ssync;
    cfg.max_turns = None;
    cfg.max_rounds = Some(6);
    cfg.ssync_policy = SsyncPolicy::RoundRobin;
    let mut rr = sim(&cfg, rule);
    for _ in 0..12 {
        let a = sequential.step_checked().unwrap();
        let b = rr.step_checked().unwrap();
        assert_eq!(
            (a.time, a.robot, a.kind, a.outcome),
            (b.time, b.robot, b.kind, b.outcome)
        );
    }
    assert_eq!(rr.robots().pos, sequential.robots().pos);
    assert_eq!(run(&mut rr), StopReason::MaxRounds);

    cfg.ssync_policy = SsyncPolicy::Adversarial;
    cfg.ssync_fairness = 2;
    let mut adversarial = sim(&cfg, rule);
    let mut seen = Vec::new();
    while !adversarial.round_members().is_empty() {
        if seen.len() < adversarial.round_count() as usize {
            seen.push(adversarial.round_members().to_vec());
        }
        adversarial.step_checked().unwrap();
    }
    assert_eq!(
        seen,
        [vec![0], vec![0], vec![1, 2], vec![0], vec![0], vec![1, 2]]
    );
}

#[test]
fn explicit_await_round_limit_takes_precedence_over_waiting() {
    let mut cfg = config(&[[0., 0.], [5., 0.]], SchedulerKind::Ssync);
    cfg.rounds = Some(vec![vec![1, 0, 1]]);
    cfg.schedule_end = ScheduleEnd::Await;
    cfg.max_rounds = Some(1);
    let mut s = sim(&cfg, |look| decision(look.position, None));
    assert_eq!(s.round_members(), [0, 1]);
    assert_eq!(run(&mut s), StopReason::MaxRounds);
    assert_eq!(s.epochs_completed(), 1);
}
