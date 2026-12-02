use lcm_core::{
    geom::dist, Algorithm, BodyModel, Budget, Decision, FaultKind, FaultSelection, Frames, IdModel,
    Look, MemoryModel, MultiplicityModel, OverlayUpdate, Plan, Point, Rng, ScheduleEnd,
    SchedulerKind, Scratch, SimConfig, Simulation, SsyncPolicy, StopReason, TurnGap, ViewModel,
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
    cfg.ids = IdModel::Unique;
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
    cfg.ids = IdModel::Unique;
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
fn one_axis_frames_are_static_by_default_and_can_be_redrawn() {
    let mut cfg = config(&[[0., 0.], [10., 0.], [0., 10.]], SchedulerKind::Ssync);
    cfg.frames = Frames::OneAxis;
    cfg.rounds = Some(vec![vec![0, 1, 2]]);
    cfg.schedule_end = ScheduleEnd::Repeat;
    cfg.memory_model = MemoryModel::Fsta;
    cfg.max_rounds = Some(16);
    assert!(cfg.one_axis_static);
    for is_static in [true, false] {
        cfg.one_axis_static = is_static;
        let mut s = sim(&cfg, |look| {
            assert_eq!(look.position, Point::default());
            assert!(look.view.pos.iter().any(|a| look
                .view
                .pos
                .iter()
                .any(|b| (5.0..=20.0).contains(&(a.x - b.x)) && a.y == b.y)));
            decision(look.position, None)
        });
        let mut frames = Vec::new();
        while let Ok(step) = s.step_checked() {
            if step.robot == 0 {
                let frame = s.last_frames()[0].unwrap();
                frames.push((frame.scale, frame.reflect));
            }
        }
        assert_eq!(frames.len(), 16);
        assert_eq!(frames.iter().all(|frame| *frame == frames[0]), is_static);
        if !is_static {
            assert!(frames.iter().any(|frame| frame.1 != frames[0].1));
        }
    }
}

#[test]
fn defects_drop_in_order_after_occlusion_and_keep_self() {
    let mut cfg = config(
        &[[0., 0.], [1., 0.], [2., 0.], [0., 4.]],
        SchedulerKind::Fsync,
    );
    cfg.obstructed_visibility = true;
    cfg.multiplicity = MultiplicityModel::None;
    let rule = |look: &Look<'_>| decision(look.position, None);
    for (view, sight) in [
        (ViewModel::Full, [1, 1, 2, 1]),
        (
            ViewModel::PointsDefected {
                max_dropped: 1,
                k_seen: 1,
            },
            [1, 3, 2, 1],
        ),
        (
            ViewModel::DistanceDefected {
                max_dropped: 1,
                k_seen: 1,
            },
            [1, 1, 2, 3],
        ),
        (
            ViewModel::PointsDefected {
                max_dropped: 100,
                k_seen: 1,
            },
            [1, 3, 2, 1],
        ),
    ] {
        cfg.view_model = view;
        let mut s = sim(&cfg, rule);
        assert_eq!(s.inspect_sight(0, 0.), sight);
    }
    cfg.view_model = ViewModel::AdversarialDefected {
        max_dropped: 1,
        k_seen: 1,
    };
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
    cfg.view_model = ViewModel::PointsDefected {
        max_dropped: 1,
        k_seen: 1,
    };
    cfg.multiplicity = MultiplicityModel::None;
    cfg.rounds = Some(vec![vec![2]]);
    cfg.max_rounds = Some(1);
    cfg.memory_model = MemoryModel::Lights;
    for ids in [IdModel::Anonymous, IdModel::Homonymous, IdModel::Unique] {
        cfg.ids = ids;
        let mut s = sim(&cfg, |look| {
            assert_eq!(look.view.id[0], 0);
            assert_eq!(
                look.view.id[1],
                look.own_label().filter(|&id| id == 2).unwrap_or(1)
            );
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
            IdModel::Legacy => unreachable!(),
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

#[test]
fn defected_views_keep_the_observers_stack_and_a_neighbour() {
    let mut cfg = config(
        &[[0., 0.], [0., 0.], [5., 0.], [5., 0.], [8., 0.]],
        SchedulerKind::Async,
    );
    cfg.view_model = ViewModel::PointsDefected {
        max_dropped: 100,
        k_seen: 2,
    };
    assert!(cfg
        .validate()
        .unwrap_err()
        .to_string()
        .contains("multiplicity"));
    cfg.multiplicity = MultiplicityModel::None;
    let rule = |look: &Look<'_>| decision(look.position, None);
    let mut s = sim(&cfg, rule);
    assert_eq!(s.inspect_sight(0, 0.), [1, 1, 1, 3, 1]);

    for view in [
        ViewModel::PointsDefected {
            max_dropped: 100,
            k_seen: 1,
        },
        ViewModel::DistanceDefected {
            max_dropped: 100,
            k_seen: 1,
        },
        ViewModel::AdversarialDefected {
            max_dropped: 100,
            k_seen: 1,
        },
    ] {
        cfg.view_model = view;
        cfg.num_of_robots = 4;
        cfg.initial_positions = Some(vec![[0., 0.], [0., 0.], [5., 0.], [5., 0.]]);
        let mut s = sim(&cfg, rule);
        let sight = s.inspect_sight(0, 0.);
        assert_eq!(&sight[..2], [1, 1]);
        assert_eq!(sight[2..].iter().filter(|&&code| code == 1).count(), 1);

        cfg.num_of_robots = 2;
        cfg.initial_positions = Some(vec![[0., 0.], [5., 0.]]);
        assert_eq!(sim(&cfg, rule).inspect_sight(0, 0.), [1, 1]);
    }
}

#[test]
fn anonymous_and_homonymous_views_have_local_order_and_opaque_indices() {
    let mut cfg = config(&[[9., 0.], [0., 0.], [3., 0.]], SchedulerKind::Ssync);
    cfg.rounds = Some(vec![vec![0]]);
    cfg.max_rounds = Some(1);
    cfg.frames = Frames::OneAxis;
    for ids in [IdModel::Anonymous, IdModel::Homonymous] {
        cfg.ids = ids;
        let mut s = sim(&cfg, |look| {
            assert_eq!(look.me, 2);
            assert_eq!(look.me_index, 2);
            assert_eq!(look.view.id, [0, 1, 2]);
            assert!(look.view.pos[0].x < look.view.pos[1].x);
            assert!(look.view.pos[1].x < look.position.x);
            assert_eq!(look.view.pos[look.me_index], look.position);
            if !look.view.labels.is_empty() {
                assert_eq!(look.view.labels, [Some(1), Some(0), Some(0)]);
            }
            decision(look.position, None)
        });
        s.step_checked().unwrap();
    }
}

#[test]
fn disk_occlusion_is_automatic_and_last_look_records_filtered_ids() {
    let mut cfg = config(
        &[[0., 0.], [5., 0.], [10., 0.], [0., 12.], [0., -5.]],
        SchedulerKind::Ssync,
    );
    cfg.body_model = BodyModel::Fat;
    cfg.robot_radius = 1.0;
    cfg.view_model = ViewModel::DistanceDefected {
        max_dropped: 1,
        k_seen: 1,
    };
    cfg.rounds = Some(vec![vec![0]]);
    let rule = |look: &Look<'_>| decision(look.position, None);
    let mut s = sim(&cfg, rule);
    s.record_look_visibility();
    assert_eq!(s.inspect_sight(0, 0.), [1, 1, 2, 3, 1]);
    assert!(s.last_look_visible(0).is_empty());
    s.step_checked().unwrap();
    assert_eq!(s.last_look_visible(0), [1, 4]);
    assert!(s.last_look_visible(1).is_empty());

    cfg.initial_positions.as_mut().unwrap()[1][1] = 0.5;
    cfg.view_model = ViewModel::Full;
    assert_eq!(sim(&cfg, rule).inspect_sight(0, 0.), [1, 1, 1, 1, 1]);
}

#[test]
fn byzantine_colors_are_seeded_and_can_change_at_each_look() {
    let mut cfg = config(&[[0., 0.], [100., 0.]], SchedulerKind::Fsync);
    cfg.fault_type = FaultSelection::Byzantine;
    cfg.num_of_faults = 1;
    cfg.memory_model = MemoryModel::Lights;
    cfg.light_palette_size = 5;
    let rule = |look: &Look<'_>| decision(look.position, None);
    let mut a = sim(&cfg, rule);
    let mut b = sim(&cfg, rule);
    let fault = a
        .robots()
        .fault
        .iter()
        .position(|&f| f == FaultKind::Byzantine)
        .unwrap();
    let mut seen = [false; 5];
    for _ in 0..80 {
        a.step_checked().unwrap();
        b.step_checked().unwrap();
        assert_eq!(a.robots().color, b.robots().color);
        seen[usize::from(a.robots().color[fault])] = true;
    }
    assert!(seen.into_iter().all(|seen| seen));
}

#[test]
fn ssync_fairness_rejects_zero_and_excessive_starvation() {
    let mut cfg = SimConfig::default();
    for fairness in [0, 10_001, u32::MAX] {
        cfg.ssync_fairness = fairness;
        assert!(cfg
            .validate()
            .unwrap_err()
            .to_string()
            .contains("ssync_fairness"));
    }
    for fairness in [1, 10_000] {
        cfg.ssync_fairness = fairness;
        assert!(cfg.validate().is_ok());
    }
}

#[test]
fn explicit_repeat_ssync_stalls_after_a_silent_epoch() {
    let mut cfg = config(&[[0., 0.], [5., 0.]], SchedulerKind::Ssync);
    cfg.rounds = Some(vec![vec![0], vec![1]]);
    cfg.schedule_end = ScheduleEnd::Repeat;
    cfg.max_events = Some(20);
    let mut s = sim(&cfg, |look| decision(look.position, None));
    assert_eq!(run(&mut s), StopReason::Stalled);
    assert_eq!(s.round_count(), 2);
    assert_eq!(s.epochs_completed(), 1);
}

#[test]
fn transient_mobility_fault_restores_the_alone_termination_rule() {
    let mut cfg = config(&[[0., 0.]], SchedulerKind::Fsync);
    cfg.turn_gap = TurnGap::Random;
    cfg.fault_type = FaultSelection::Mobility;
    cfg.num_of_faults = 1;
    cfg.mobility_fault_until = Some(1.0);
    cfg.max_rounds = Some(40);
    let mut s = sim(&cfg, |look| decision(look.position, None));
    assert_eq!(run(&mut s), StopReason::Ended);
    assert!(s.time() >= 1.0);
    assert!(s.robots().terminated[0]);
    assert_eq!(s.robots().fault[0], FaultKind::Mobility);
}

#[test]
fn fat_async_freezes_clipped_steps_shorter_than_epsilon() {
    let positions = [[0., 0.], [2.000_005, 0.]];
    for scheduler in [SchedulerKind::Async, SchedulerKind::KAsync] {
        let mut cfg = config(&positions, scheduler);
        cfg.body_model = BodyModel::Fat;
        cfg.robot_radius = 1.0;
        let mut s = sim(&cfg, |look| {
            decision(look.view.pos[1 - look.me_index], None)
        });
        assert_eq!(run(&mut s), StopReason::Stalled);
        assert_eq!(s.robots().travelled, [0., 0.]);
        assert!(s.robots().frozen.iter().all(|&frozen| frozen));
    }
}
