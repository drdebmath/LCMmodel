//! Swept disks. A move reserves its remaining segment until the robot arrives.

use crate::geom::{dist, Point};
use crate::{ConfigError, Robots};

pub(crate) fn check_start(positions: &[Point], diameter: f64) -> Result<(), ConfigError> {
    let mut order: Vec<_> = (0..positions.len()).collect();
    order.sort_unstable_by(|&i, &j| positions[i].x.total_cmp(&positions[j].x));
    for (k, &i) in order.iter().enumerate() {
        let p = positions[i];
        for &j in &order[k + 1..] {
            let q = positions[j];
            if q.x - p.x >= diameter {
                break;
            }
            if dist(p, q) < diameter {
                return Err(ConfigError::Start(format!(
                    "fat bodies overlap at the start (robots {i} and {j}); reduce the robot radius or spread out the start"
                )));
            }
        }
    }
    Ok(())
}

pub(crate) fn safe_goal(
    robots: &Robots,
    i: usize,
    t: f64,
    eps: f64,
    diameter: f64,
    goal: Point,
) -> Point {
    let from = robots.pos[i];
    let length = dist(from, goal);
    if !length.is_finite() || length == 0.0 {
        return from;
    }
    let direction = Point::new((goal.x - from.x) / length, (goal.y - from.y) / length);
    let mut limit = length;
    let mut blocked = false;
    for j in (0..robots.len()).filter(|&j| j != i) {
        let p = robots.position_at(j, t, eps);
        let q = if robots.start_time[j].is_some() {
            robots.goal(j).unwrap_or(p)
        } else {
            p
        };
        let relative = |a: Point| Point::new(a.x - from.x, a.y - from.y);
        if let Some(entry) = capsule_entry(direction, relative(p), relative(q), diameter) {
            if entry <= limit {
                blocked = true;
                limit = entry;
            }
        }
    }
    if !blocked {
        return goal;
    }
    // Leave clearance so interpolation and rounding cannot introduce contact.
    let margin =
        (diameter * 1e-9).max(8.0 * f64::EPSILON * from.x.abs().max(from.y.abs()).max(limit));
    let step = (limit - margin).max(0.0);
    Point::new(from.x + direction.x * step, from.y + direction.y * step)
}

/// The capsule is the union of two end circles and the strip between them.
fn capsule_entry(direction: Point, p: Point, q: Point, radius: f64) -> Option<f64> {
    let disk = |center: Point| {
        let along = dot(center, direction);
        let side = cross(center, direction).abs();
        if side > radius {
            return None;
        }
        let half = radius * libm::sqrt((1.0 - side / radius) * (1.0 + side / radius));
        (along + half > 0.0).then_some((along - half).max(0.0))
    };
    let mut entry = disk(p).into_iter().chain(disk(q)).min_by(f64::total_cmp);
    let length = dist(p, q);
    if length > 0.0 && length.is_finite() {
        let axis = Point::new((q.x - p.x) / length, (q.y - p.y) / length);
        let start = Point::new(-p.x, -p.y);
        if let (Some((a, b)), Some((c, d))) = (
            slab(dot(start, axis), dot(direction, axis), 0.0, length),
            slab(cross(start, axis), cross(direction, axis), -radius, radius),
        ) {
            let near = a.max(c).max(0.0);
            let far = b.min(d);
            if near <= far && far > 0.0 {
                entry = Some(entry.map_or(near, |end| end.min(near)));
            }
        }
    }
    entry
}

fn slab(at: f64, speed: f64, low: f64, high: f64) -> Option<(f64, f64)> {
    if speed == 0.0 {
        return (low..=high)
            .contains(&at)
            .then_some((f64::NEG_INFINITY, f64::INFINITY));
    }
    let a = (low - at) / speed;
    let b = (high - at) / speed;
    Some((a.min(b), a.max(b)))
}

fn dot(p: Point, q: Point) -> f64 {
    p.x * q.x + p.y * q.y
}

fn cross(p: Point, q: Point) -> f64 {
    p.x * q.y - p.y * q.x
}

/// Whether the two disks have no clear boundary-to-boundary segment. For a
/// fixed direction, each disk projects to an interval of line offsets along
/// the normal. The common interval of the two endpoints must contain a line
/// outside the union of the intervening blockers' intervals.
pub(crate) fn disks_hidden(
    from: Point,
    to: Point,
    radius: f64,
    blockers: impl Iterator<Item = Point>,
) -> bool {
    use std::f64::consts::{FRAC_PI_2, PI};

    let length = dist(from, to);
    let diameter = 2.0 * radius;
    // Touching disks can see each other at their shared boundary point.
    if length <= diameter {
        return false;
    }
    let axis = Point::new((to.x - from.x) / length, (to.y - from.y) / length);
    let points: Vec<_> = blockers
        .map(|p| {
            let p = Point::new(p.x - from.x, p.y - from.y);
            Point::new(dot(p, axis), cross(axis, p))
        })
        // Every connecting segment is inside the capsule of the two disks.
        .filter(|p| {
            let nearest = Point::new(p.x.clamp(0.0, length), 0.0);
            dist(*p, nearest) <= diameter
        })
        .collect();

    let mut intervals = Vec::with_capacity(points.len());
    let mut clear = |angle| {
        let axis = Point::new(libm::cos(angle), libm::sin(angle));
        let end = -length * axis.y;
        let low = (-radius).max(end - radius);
        let high = radius.min(end + radius);
        intervals.clear();
        for &p in &points {
            // Disk interiors are disjoint, so chords on a common line are
            // ordered by their centres' projections along that line.
            let along = dot(p, axis);
            if along > 0.0 && along < length * axis.x {
                let offset = cross(axis, p);
                intervals.push((offset - radius, offset + radius));
            }
        }
        intervals.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut covered = low;
        for &(start, end) in &intervals {
            if start > covered {
                break;
            }
            covered = covered.max(end);
        }
        covered < high
    };

    if clear(0.0) {
        return false;
    }
    let limit = libm::asin(diameter / length);
    let mut angles = vec![-limit, limit];
    let centers = [Point::default(), Point::new(length, 0.0)]
        .into_iter()
        .chain(points.iter().copied());
    for (i, a) in centers.clone().enumerate() {
        for b in centers.clone().skip(i + 1) {
            let bearing = libm::atan2(b.y - a.y, b.x - a.x);
            let tangent = libm::asin((diameter / dist(a, b)).min(1.0));
            for angle in [
                bearing,
                bearing - tangent,
                bearing + tangent,
                bearing + FRAC_PI_2,
            ] {
                let angle = (angle + FRAC_PI_2).rem_euclid(PI) - FRAC_PI_2;
                if angle.abs() < limit {
                    angles.push(angle);
                }
            }
        }
    }
    // Interval endpoints can change order only at common tangents. The
    // longitudinal order changes only at the perpendicular bearings above.
    // One sample per open cell suffices: a clear segment has positive
    // clearance from all blockers and persists under small perturbations.
    angles.sort_unstable_by(f64::total_cmp);
    !angles
        .windows(2)
        .any(|pair| pair[0] < pair[1] && clear(f64::midpoint(pair[0], pair[1])))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn disk_visibility_uses_more_than_the_center_ray() {
        let from = Point::new(0., 0.);
        let to = Point::new(10., 0.);
        // Both blockers cut the centre ray. Only the centred one blocks all segments.
        assert!(disks_hidden(from, to, 1., [Point::new(5., 0.)].into_iter()));
        assert!(!disks_hidden(
            from,
            to,
            1.,
            [Point::new(5., 0.5)].into_iter()
        ));
        // Parallel lines are all blocked, yet a slanted segment fits between the disks.
        let blockers = [Point::new(3., 0.7), Point::new(7., -0.7)];
        assert!(!disks_hidden(from, to, 1., blockers.into_iter()));
        assert!(!disks_hidden(to, from, 1., blockers.into_iter()));
        // A narrower stagger closes the slanted gap too.
        let blockers = [Point::new(3., 0.1), Point::new(7., -0.1)];
        assert!(disks_hidden(from, to, 1., blockers.into_iter()));
    }
}
