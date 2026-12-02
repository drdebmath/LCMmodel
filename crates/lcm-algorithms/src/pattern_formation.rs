//! Anonymous pattern formation for asymmetric swarms: any scheduler, any private
//! frame, no identities. Preset shapes and custom point sets.
//!
//! The recipe is the one of the original simulator's star formation (centroid
//! and RMS radius as the common frame, a matching of the robots to the pattern's
//! points, a move to the matched point), after Suzuki & Yamashita, "Distributed
//! anonymous mobile robots: formation of geometric patterns" (SIAM J. Comput.
//! 1999), whose matching rule it keeps in spirit. **It is not Sequential Pattern
//! Formation** (arXiv:2412.10733, [`crate::sq_pattern_formation`]): that
//! algorithm forms any pattern from any start but only under the sequential
//! scheduler; this one runs under any scheduler but forms the pattern only from
//! configurations that give it a canonical placement (see "Symmetry").
//!
//! # What a robot uses
//!
//! Only the occupied points of its own Look, in its own coordinate system:
//! never the world's axes, a robot's identity, the order the simulator lists
//! the robots in, or a count the multiplicity model does not give it. Robots
//! share no direction, no unit and (under `disoriented`) no handedness, and the
//! decision, read back in global coordinates, is the same from every frame
//! (`tests/local_frames.rs`, `tests/pattern_formation.rs`). The robots also do
//! not need to be told apart: the run gives the same result under
//! `ids: anonymous`, `homonymous` and `unique`, and under any permutation of the
//! robots (`tests/pattern_formation.rs`).
//!
//! # The rule
//!
//! Let `P` be the occupied points, `c` their centroid and `r` their RMS distance
//! from `c`; the pattern `F` has `|F| = |P|` points and is normalised the same way.
//! Sort the points of `P` and of `F` (and of the mirror image of `F`) by their
//! angle about their centroid, ties by distance. For each cyclic shift `s` the
//! `i`-th point of `P` is paired with the `(i + s)`-th of `F`, and the rotation
//! that fits the pairs best has a closed form (the angle of `Σ q̄·p`); the
//! shift (and, for robots without a common handedness, the mirror) with the least
//! squared misfit give the placement of `F` in the robots' own frame: centre `c`, scale `r`, the fitted rotation. Each
//! robot moves to the point of the placement its point was paired with. A
//! robot stops only when every robot is within a millionth of `r` of its point, which
//! it sees itself, so nothing is assumed about where the others are going. The
//! pattern is formed up to translation, rotation and scale, and up to reflection
//! when the robots have no common handedness (`disoriented`, `one_axis`).
//!
//! # Symmetry (honest limits)
//!
//! A deterministic oblivious anonymous robot cannot break a symmetry of the
//! swarm that the pattern does not have (Suzuki & Yamashita). When several
//! placements fit equally well and a robot's point would differ between them it
//! stays where it is, and the run ends as *stalled*. Two robots on one point
//! (or fewer points than the pattern has) are indistinguishable, so they choose
//! the same point and the run stalls as well: the algorithm needs `|P| = |F|`
//! distinct points, one robot each. Crashed robots cannot be told from waiting
//! ones, so the plan refuses faulty robots, and it refuses a robot that cannot
//! see all the others.
//!
//! # Credit
//!
//! Adapted from Shiva498689's `sqpf-clean` branch of `Shiva498689/LCMmodel`
//! (commit `5f01985`, November 2026), which generalised the original simulator's
//! star formation to preset shapes and custom point sets (preset shapes and
//! the custom-pattern setting are theirs). That branch read the world's axes,
//! the robots' IDs and the robot count; this version, re-based on the audited
//! plane model, derives its placement from the robot's own view instead.

use lcm_core::geom::{dist, Point};
use lcm_core::{
    Algorithm, ConfigError, Decision, Frames, Look, OverlayUpdate, Plan, Rng, Scratch, SimConfig,
    ViewModel,
};

use crate::sq_pattern_formation::shape_points;

/// The registry key.
pub const KEY: &str = "PatternFormation";

/// Placements this close in squared misfit (the pattern and the swarm both have
/// unit RMS radius, so the misfit of a perfect fit is 0 and a poor one is of
/// the order of the number of points) are the same fit.
const TIE: f64 = 1e-9;
/// Targets this close (in units of the swarm's RMS radius) are the same target.
const SAME: f64 = 1e-6;
/// A robot stops once every robot is this close (in the same units) to its point.
const DONE: f64 = 1e-6;

#[derive(Clone, Debug)]
pub struct PatternFormation {
    /// The pattern: centroid at the origin, unit RMS radius.
    pattern: Vec<Point>,
    /// The robots share a handedness (`global`, `rotated`, `compass`), so a mirror image
    /// of the swarm is a different swarm and the pattern is turned but never flipped.
    /// Without it (`disoriented`, `one_axis`) the pattern may also be placed flipped.
    chiral: bool,
}

/// One placement of the pattern: how well it fits, the pattern's points where
/// it puts them (in the order the pattern was given) and the point each of the
/// swarm's points is paired with (as an index into `placed`).
#[derive(Clone, Debug)]
pub struct Fit {
    pub misfit: f64,
    pub placed: Vec<Point>,
    pub pair: Vec<usize>,
}

/// The fits of the pattern to a swarm that fit equally well, best first.
#[derive(Clone, Debug)]
pub struct Placement {
    pub centre: Point,
    pub radius: f64,
    pub fits: Vec<Fit>,
}

impl PatternFormation {
    /// # Errors
    /// Fewer than two points, a point that is not finite, or two equal points.
    pub fn new(given: &[Point], chiral: bool) -> Result<Self, String> {
        if given.len() < 2 {
            return Err(format!(
                "Pattern Formation forms patterns of at least 2 points; got {}",
                given.len()
            ));
        }
        if given.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
            return Err("pattern points must be finite numbers".to_owned());
        }
        let (pattern, _) = normalise(given);
        let mut least = f64::INFINITY;
        for (i, a) in pattern.iter().enumerate() {
            for b in &pattern[i + 1..] {
                least = least.min(dist(*a, *b));
            }
        }
        if least.is_nan() || least <= 1e-9 {
            return Err("pattern points must be distinct".to_owned());
        }
        Ok(Self { pattern, chiral })
    }

    /// The pattern a config asks for: `target_points` if given, else the
    /// corners of `target_pattern` (the same points Sequential Pattern
    /// Formation forms).
    ///
    /// # Errors
    /// A pattern that cannot be formed (see [`PatternFormation::new`]).
    pub fn of(config: &SimConfig) -> Result<Self, String> {
        let given: Vec<Point> = match &config.target_points {
            Some(p) => p.iter().map(|p| Point::new(p[0], p[1])).collect(),
            None => shape_points(config.target_pattern),
        };
        let chiral = matches!(
            config.frames,
            Frames::Global | Frames::Rotated | Frames::Compass
        );
        Self::new(&given, chiral)
    }

    /// The number of points of the pattern, and so of robots.
    #[must_use]
    pub fn len(&self) -> usize {
        self.pattern.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pattern.is_empty()
    }

    /// The placements of the pattern that fit the occupied points `points` best,
    /// or `None` unless there are exactly as many points as the pattern has
    /// (and they are not all one point).
    #[must_use]
    #[allow(clippy::cast_precision_loss)]
    pub fn place(&self, points: &[Point]) -> Option<Placement> {
        let m = self.pattern.len();
        if points.len() != m {
            return None;
        }
        let (unit, centre_radius) = normalise(points);
        let (centre, radius) = centre_radius?;
        let robots = angular_order(&unit);
        let mut fits: Vec<Fit> = Vec::new();
        for mirror in [false, true]
            .into_iter()
            .take(if self.chiral { 1 } else { 2 })
        {
            let template: Vec<Point> = self
                .pattern
                .iter()
                .map(|q| Point::new(if mirror { -q.x } else { q.x }, q.y))
                .collect();
            let slots = angular_order(&template);
            for shift in 0..m {
                let (mut dot, mut cross) = (0.0, 0.0);
                for (i, &ri) in robots.iter().enumerate() {
                    let (p, q) = (unit[ri], template[slots[(i + shift) % m]]);
                    dot += p.x * q.x + p.y * q.y;
                    cross += q.x * p.y - q.y * p.x;
                }
                // The squared misfit of the best rotation: |p|² and |q|² sum to m each.
                let misfit = 2.0 * (m as f64) - 2.0 * libm::hypot(dot, cross);
                let turn = libm::atan2(cross, dot);
                let (sin, cos) = (libm::sin(turn), libm::cos(turn));
                let placed: Vec<Point> = template
                    .iter()
                    .map(|q| {
                        Point::new(
                            centre.x + radius * (q.x * cos - q.y * sin),
                            centre.y + radius * (q.x * sin + q.y * cos),
                        )
                    })
                    .collect();
                let mut pair = vec![0; m];
                for (i, &ri) in robots.iter().enumerate() {
                    pair[ri] = slots[(i + shift) % m];
                }
                fits.push(Fit {
                    misfit,
                    placed,
                    pair,
                });
            }
        }
        let best = fits.iter().map(|f| f.misfit).fold(f64::INFINITY, f64::min);
        fits.retain(|f| f.misfit <= best + TIE);
        fits.sort_by(|a, b| a.misfit.total_cmp(&b.misfit));
        Some(Placement {
            centre,
            radius,
            fits,
        })
    }
}

impl Placement {
    /// How far robot `i` of `points` is from the point `fit` pairs it with.
    fn error(&self, fit: &Fit, points: &[Point]) -> f64 {
        points
            .iter()
            .enumerate()
            .map(|(i, p)| dist(*p, fit.placed[fit.pair[i]]))
            .fold(0.0, f64::max)
    }
}

/// `points` as seen from their centroid in units of their RMS radius, with the
/// centroid and the radius (`None` when the points are all one point).
#[allow(clippy::cast_precision_loss)]
fn normalise(points: &[Point]) -> (Vec<Point>, Option<(Point, f64)>) {
    let inv = 1.0 / points.len().max(1) as f64;
    let cx = points.iter().map(|p| p.x).sum::<f64>() * inv;
    let cy = points.iter().map(|p| p.y).sum::<f64>() * inv;
    let rms = libm::sqrt(
        points
            .iter()
            .map(|p| (p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy))
            .sum::<f64>()
            * inv,
    );
    if rms.is_nan() || rms <= 0.0 {
        return (points.to_vec(), None);
    }
    let unit = points
        .iter()
        .map(|p| Point::new((p.x - cx) / rms, (p.y - cy) / rms))
        .collect();
    (unit, Some((Point::new(cx, cy), rms)))
}

/// The indices of `unit` sorted by angle about the origin, then by distance. Only
/// the cyclic order matters to the matching, so where the angles are cut does not.
fn angular_order(unit: &[Point]) -> Vec<usize> {
    let key = |p: &Point| (libm::atan2(p.y, p.x), libm::hypot(p.x, p.y));
    let mut order: Vec<usize> = (0..unit.len()).collect();
    order.sort_by(|&a, &b| {
        let (ka, kb) = (key(&unit[a]), key(&unit[b]));
        ka.0.total_cmp(&kb.0).then(ka.1.total_cmp(&kb.1))
    });
    order
}

impl Algorithm for PatternFormation {
    fn key(&self) -> &'static str {
        KEY
    }

    fn compute(&self, look: &Look<'_>, _: &mut Rng, _: &mut Scratch) -> Decision {
        let (occupied, mine) = look.occupied();
        let points: Vec<Point> = occupied.iter().map(|o| o.at).collect();
        let stay = Decision {
            target: look.position,
            terminate: false,
            overlay: OverlayUpdate::Keep,
            color: None,
        };
        let Some(placement) = self.place(&points) else {
            return stay; // a stack, or a swarm that is not the pattern's size: nothing to do
        };
        let first = &placement.fits[0];
        let target = first.placed[first.pair[mine]];
        let near = SAME * placement.radius;
        if placement
            .fits
            .iter()
            .any(|f| dist(f.placed[f.pair[mine]], target) > near)
        {
            return stay; // a symmetric swarm: equally good placements send this robot elsewhere
        }
        let tolerance = (DONE * placement.radius).max(look.model.eps);
        let formed = placement
            .fits
            .iter()
            .all(|f| placement.error(f, &points) < tolerance);
        Decision {
            target,
            terminate: formed,
            overlay: OverlayUpdate::Keep,
            color: None,
        }
    }

    fn explain(&self, look: &Look<'_>, _: &mut Scratch) -> Option<String> {
        let (occupied, mine) = look.occupied();
        let points: Vec<Point> = occupied.iter().map(|o| o.at).collect();
        if points.len() != self.pattern.len() {
            return Some(format!(
                "It sees {} occupied points and the pattern has {}: robots on one point cannot tell themselves apart, so it waits.",
                points.len(),
                self.pattern.len()
            ));
        }
        let placement = self.place(&points)?;
        let fit = &placement.fits[0];
        let target = fit.placed[fit.pair[mine]];
        let tie = placement.fits.len() > 1;
        Some(format!(
            "It places the pattern with its centre on the swarm's centre of gravity and its size on the swarm's spread, turned as the angular order of the robots fits best{}. It goes to {}, {} away.",
            if tie { " (several turns fit equally: it goes only if they agree for it)" } else { "" },
            fmt_point(target),
            crate::num(dist(look.position, target)),
        ))
    }
}

fn fmt_point(p: Point) -> String {
    format!("({}, {})", crate::num(p.x), crate::num(p.y))
}

/// The plan of Pattern Formation for a run with this `config`.
///
/// # Errors
/// A robot that cannot see all the others, faulty robots, a pattern that cannot
/// be formed, or a robot count that differs from the number of pattern points.
pub fn plan(config: &SimConfig) -> Result<Plan, ConfigError> {
    let refuse = |message: String| Err(ConfigError::Unsupported(message));
    if config.visibility_radius.is_some()
        || config.obstructed_visibility
        || config.view_model != ViewModel::Full
    {
        return refuse(
            "Pattern Formation needs every robot to see all the others (its centre and scale weigh \
             every robot): turn on Unlimited visibility, unobstructed, with the full view"
                .to_owned(),
        );
    }
    if config.num_of_faults > 0 {
        return refuse(
            "Pattern Formation assumes no faulty robots (a crashed robot looks like a waiting one): \
             set Faulty robots to 0"
                .to_owned(),
        );
    }
    let algorithm = PatternFormation::of(config).map_err(ConfigError::Unsupported)?;
    let n = config.num_of_robots as usize;
    if n != algorithm.len() {
        return refuse(format!(
            "a pattern of {} points needs exactly {} robots, one on each point; got {n}",
            algorithm.len(),
            algorithm.len()
        ));
    }
    Ok(Plan::single(Box::new(algorithm)))
}

/// Where a run's settings leave the model of Pattern Formation, as sentences for
/// the page. The first always applies; the others name settings outside the model.
#[must_use]
pub fn notes(config: &SimConfig) -> Vec<String> {
    let mut notes = vec![
        "Robots use only what they see in their own axes and cannot tell one another apart. Where several turns of the pattern fit the swarm equally well (a symmetric swarm the pattern does not share) a robot would have to guess, so it waits and the run ends stalled; so do robots that start on one point. The pattern is formed up to translation, rotation and scale (and reflection when the robots have no common handedness), and the run ends when every robot is within a millionth of the swarm's spread of its point.".to_owned(),
    ];
    if config.body_model == lcm_core::BodyModel::Fat {
        notes.push("Outside the model: the robots are points here. With bodies, pattern points closer together than a robot is wide cannot all be occupied, and the run may never settle.".to_owned());
    }
    if config.multiplicity != lcm_core::MultiplicityModel::None {
        notes.push("Robots never use multiplicity detection: a point several robots share counts as one point, and that run waits.".to_owned());
    }
    notes
}

#[cfg(test)]
mod tests {
    use super::*;
    use lcm_core::{Model, MultiplicityModel, RobotState, View};

    fn pt(x: f64, y: f64) -> Point {
        Point::new(x, y)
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

    fn view_of(pts: &[Point]) -> View {
        let mut v = View::default();
        for (i, p) in pts.iter().enumerate() {
            v.id.push(u32::try_from(i).unwrap());
            v.pos.push(*p);
            v.state.push(RobotState::Wait);
            v.terminated.push(false);
            v.frozen.push(false);
        }
        v
    }

    fn decide(algorithm: &PatternFormation, pts: &[Point], me_index: usize) -> Decision {
        let view = view_of(pts);
        let m = model();
        let look = Look {
            me: u32::try_from(me_index).unwrap(),
            me_index,
            position: pts[me_index],
            view: &view,
            model: &m,
            memory_model: Default::default(),
            light_palette_size: 0,
        };
        algorithm.compute(&look, &mut Rng::new(1), &mut Scratch::default())
    }

    fn square() -> PatternFormation {
        PatternFormation::new(
            &[pt(1.0, 1.0), pt(-1.0, 1.0), pt(-1.0, -1.0), pt(1.0, -1.0)],
            false,
        )
        .unwrap()
    }

    #[test]
    fn the_pattern_is_normalised() {
        let star = PatternFormation::of(&SimConfig::default()).unwrap();
        assert_eq!(star.len(), 10);
        let n = 10.0;
        let (cx, cy) = (
            star.pattern.iter().map(|p| p.x).sum::<f64>() / n,
            star.pattern.iter().map(|p| p.y).sum::<f64>() / n,
        );
        let rms = (star
            .pattern
            .iter()
            .map(|p| p.x * p.x + p.y * p.y)
            .sum::<f64>()
            / n)
            .sqrt();
        assert!(cx.abs() < 1e-12 && cy.abs() < 1e-12 && (rms - 1.0).abs() < 1e-12);
    }

    #[test]
    fn an_unusable_pattern_is_refused() {
        assert!(PatternFormation::new(&[pt(0.0, 0.0)], false).is_err());
        assert!(PatternFormation::new(&[pt(0.0, 0.0), pt(0.0, 0.0), pt(1.0, 0.0)], false).is_err());
        assert!(PatternFormation::new(&[pt(0.0, 0.0), pt(f64::NAN, 0.0)], false).is_err());
    }

    #[test]
    fn a_swarm_of_the_wrong_size_or_on_one_point_has_no_placement() {
        let sq = square();
        assert!(sq
            .place(&[pt(0.0, 0.0), pt(5.0, 1.0), pt(2.0, 7.0)])
            .is_none());
        assert!(sq.place(&[pt(1.0, 1.0); 4]).is_none());
    }

    #[test]
    fn robots_already_on_the_pattern_stop_wherever_it_is() {
        // The star, turned, moved, scaled and mirrored: still formed.
        let star = PatternFormation::of(&SimConfig::default()).unwrap();
        for mirror in [1.0, -1.0] {
            let pts: Vec<Point> = star
                .pattern
                .iter()
                .map(|q| {
                    let (x, y) = (mirror * q.x, q.y);
                    let (c, s) = (0.7_f64.cos(), 0.7_f64.sin());
                    pt(30.0 + 40.0 * (x * c - y * s), -5.0 + 40.0 * (x * s + y * c))
                })
                .collect();
            for me in 0..pts.len() {
                let d = decide(&star, &pts, me);
                assert!(d.terminate, "robot {me} (mirror {mirror})");
                assert!(
                    dist(d.target, pts[me]) < 1e-6,
                    "robot {me} moves {:?}",
                    d.target
                );
            }
        }
    }

    #[test]
    fn scattered_robots_move_and_do_not_stop() {
        let sq = square();
        let pts = [
            pt(0.0, 0.0),
            pt(100.0, 10.0),
            pt(30.0, 90.0),
            pt(70.0, 60.0),
        ];
        for me in 0..4 {
            assert!(!decide(&sq, &pts, me).terminate);
        }
        // The targets are four distinct points, one for each robot, on a square.
        let targets: Vec<Point> = (0..4).map(|me| decide(&sq, &pts, me).target).collect();
        for i in 0..4 {
            for j in i + 1..4 {
                assert!(dist(targets[i], targets[j]) > 1.0);
            }
        }
        let side = dist(targets[0], targets[1])
            .min(dist(targets[0], targets[2]))
            .min(dist(targets[0], targets[3]));
        let diag = dist(targets[0], targets[1])
            .max(dist(targets[0], targets[2]))
            .max(dist(targets[0], targets[3]));
        assert!(
            (diag / side - 2.0_f64.sqrt()).abs() < 1e-9,
            "not a square: {side} {diag}"
        );
    }

    #[test]
    fn a_symmetric_swarm_the_pattern_lacks_waits() {
        // Four robots on a square cannot form a (chiral) arrow: a turn by 90° fits as well.
        let arrow = PatternFormation::new(
            &[pt(0.0, 0.0), pt(4.0, 0.0), pt(1.0, 2.0), pt(1.0, -1.0)],
            true,
        )
        .unwrap();
        let pts = [pt(1.0, 1.0), pt(-1.0, 1.0), pt(-1.0, -1.0), pt(1.0, -1.0)];
        for me in 0..4 {
            let d = decide(&arrow, &pts, me);
            assert!(
                !d.terminate && dist(d.target, pts[me]) < 1e-12,
                "robot {me} moved"
            );
        }
    }

    #[test]
    fn two_robots_on_one_point_wait() {
        let sq = square();
        let pts = [pt(0.0, 0.0), pt(0.0, 0.0), pt(5.0, 1.0), pt(2.0, 7.0)];
        let d = decide(&sq, &pts, 2);
        assert!(!d.terminate && dist(d.target, pts[2]) < 1e-12);
    }
}
