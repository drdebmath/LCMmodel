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
