//! What an algorithm sees and returns (docs/core-schema.md §7).

use crate::config::{MemoryModel, MultiplicityModel};
use crate::geom::{Circle, Point};
use crate::occupancy::{perceive, Occupied};
use crate::rng::Rng;
use crate::robots::RobotState;

/// Model constants every algorithm may read.
#[derive(Clone, Copy, Debug)]
pub struct Model {
    /// `threshold_precision`.
    pub precision: u8,
    /// `10 ** -precision`.
    pub eps: f64,
    /// `f64::INFINITY` when unlimited.
    pub visibility: f64,
    pub width_bound: Option<f64>,
    pub height_bound: Option<f64>,
    /// What a robot can tell about points several robots share.
    pub multiplicity: MultiplicityModel,
}

/// The robots one robot sees at the instant of its look, in ID order,
/// including itself. Structure of arrays in a buffer reused across looks.
#[derive(Clone, Debug, Default)]
pub struct View {
    pub id: Vec<u32>,
    pub pos: Vec<Point>,
    pub state: Vec<RobotState>,
    pub terminated: Vec<bool>,
    pub frozen: Vec<bool>,
    /// Observable labels, independent of the simulator indices in `id`.
    pub labels: Vec<Option<u32>>,
    /// Persistent colours permitted by the memory model; phase lights are display-only.
    pub colors: Vec<Option<u8>>,
}

impl View {
    #[must_use]
    pub fn len(&self) -> usize {
        self.id.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.id.is_empty()
    }

    pub(crate) fn clear(&mut self) {
        self.id.clear();
        self.pos.clear();
        self.state.clear();
        self.terminated.clear();
        self.frozen.clear();
        self.labels.clear();
        self.colors.clear();
    }

    pub(crate) fn push(
        &mut self,
        id: u32,
        pos: Point,
        state: RobotState,
        terminated: bool,
        frozen: bool,
    ) {
        self.id.push(id);
        self.pos.push(pos);
        self.state.push(state);
        self.terminated.push(terminated);
        self.frozen.push(frozen);
    }

    pub(crate) fn retain(&mut self, keep: &[bool]) {
        fn filter<T>(values: &mut Vec<T>, keep: &[bool]) {
            let mut i = 0;
            values.retain(|_| {
                let retained = keep[i];
                i += 1;
                retained
            });
        }
        filter(&mut self.id, keep);
        filter(&mut self.pos, keep);
        filter(&mut self.state, keep);
        filter(&mut self.terminated, keep);
        filter(&mut self.frozen, keep);
        filter(&mut self.labels, keep);
        filter(&mut self.colors, keep);
    }

    /// Positions of robots that have not crashed, in view order.
    pub fn live_positions(&self) -> impl Iterator<Item = Point> + '_ {
        self.pos
            .iter()
            .zip(&self.state)
            .filter(|(_, s)| **s != RobotState::Crash)
            .map(|(p, _)| *p)
    }
}

/// One robot's look: its identity and position, what it sees, and the model.
pub struct Look<'a> {
    pub me: u32,
    pub me_index: usize,
    pub position: Point,
    pub view: &'a View,
    pub model: &'a Model,
    pub memory_model: MemoryModel,
    /// Zero for oblivious robots. Otherwise colours are numbered 0..light_palette_size.
    pub light_palette_size: u8,
}

impl Look<'_> {
    /// The robot's persistent colour, if the memory model exposes it to itself.
    #[must_use]
    pub fn own_color(&self) -> Option<u8> {
        self.view.colors.get(self.me_index).copied().flatten()
    }

    /// The robot's visible label.
    #[must_use]
    pub fn own_label(&self) -> Option<u32> {
        self.view.labels.get(self.me_index).copied().flatten()
    }

    /// The occupied points this robot sees, as its multiplicity detection
    /// lets it perceive them, and the index of the one it stands on.
    #[must_use]
    pub fn occupied(&self) -> (Vec<Occupied>, usize) {
        perceive(
            &self.view.pos,
            self.me_index,
            self.model.eps,
            self.model.multiplicity,
        )
    }
}

/// Change to the circle a robot displays (Python `robot.sec`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OverlayUpdate {
    Keep,
    Set(Circle),
    Clear,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Decision {
    pub target: Point,
    pub terminate: bool,
    pub overlay: OverlayUpdate,
    /// Set a persistent colour; None keeps the current colour.
    pub color: Option<u8>,
}

/// Reusable memory for `compute`. Nothing here may
/// carry meaning from one look to the next.
#[derive(Debug, Default)]
pub struct Scratch {
    pub points: Vec<Point>,
    pub points_b: Vec<Point>,
    pub floats: Vec<f64>,
    pub indices: Vec<usize>,
    pub indices_b: Vec<usize>,
}

pub trait Algorithm {
    /// Registry key, e.g. `"Gathering"`.
    fn key(&self) -> &'static str;

    fn compute(&self, look: &Look<'_>, rng: &mut Rng, scratch: &mut Scratch) -> Decision;

    /// The algorithm draws random numbers to decide. A randomized run can
    /// stand still for an epoch and still move later, so the core's stall
    /// check (an epoch without progress means nothing will ever change) is
    /// not applied to it.
    fn randomized(&self) -> bool {
        false
    }

    /// The core terminates a robot that sees no other robot still active
    /// (the original simulator's rule). An algorithm for which terminated or
    /// crashed robots are still where the others must go returns false and
    /// decides termination itself.
    fn stops_when_alone(&self) -> bool {
        true
    }

    /// What the robot sees and the rule it applies to `look`, as sentences
    /// for the page's inspector. `None`: the algorithm gives no explanation.
    fn explain(&self, _look: &Look<'_>, _scratch: &mut Scratch) -> Option<String> {
        None
    }
}

/// Colour marking which task a robot was given (TwoTask).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TaskColor {
    Red,
    Blue,
}

/// How robots are assigned algorithms.
pub enum Assignment {
    /// Every robot runs `algorithms[0]`.
    Single,
    /// Per robot, in ID order, draw `u = random()` and take the first entry
    /// with `u < cumulative`: `(cumulative, algorithm index, colour)`.
    Random(Vec<(f64, usize, Option<TaskColor>)>),
}

/// The algorithms of one simulation and how robots get them.
pub struct Plan {
    pub algorithms: Vec<Box<dyn Algorithm>>,
    pub assignment: Assignment,
}

impl Plan {
    #[must_use]
    pub fn single(algorithm: Box<dyn Algorithm>) -> Self {
        Self {
            algorithms: vec![algorithm],
            assignment: Assignment::Single,
        }
    }
}
