//! Headless OHT / swarm-robotics simulation core.
//!
//! No rendering dependencies anywhere in this crate, and no dependencies at
//! all. It builds two ways:
//!   - native: the headless runner and the policy sweeps in `src/bin/`
//!   - wasm:   the same core behind `crates/ohtsim-wasm`, a raw C ABI shim
//!
//! The browser never receives serialised state. `Snapshot` is a set of flat
//! arrays, and the shim hands JS pointers into them to read as typed arrays.

pub mod config;
pub mod dispatch;
pub mod geom;
pub mod json;
pub mod metrics;
pub mod model;
pub mod movement;
pub mod policy;
pub mod routing;
pub mod validate;
pub mod vehicles;
pub mod world;

pub use config::{load_map, load_policy, load_scenario, MapConfig, RecipeSpec, ScenarioConfig};
pub use geom::{CellId, Dir, Grid};
pub use metrics::Metrics;
pub use policy::{DispatchWeights, IdleMode, Policy, RouteWeights};
pub use validate::{validate, Problem};
pub use world::{Snapshot, World};
