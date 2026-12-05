// The global grid is in the world frame. Pose and the goal are in that frame.
pub const COSTMAP_KEY: &str = "cev/sensors/lidar/occupancy_grid/global";
pub const TRAJECTORY_KEY: &str = "cev/planning/local_path";
pub const POSE_KEY: &str = "cev/vehicle/state";
pub const GOAL_KEY: &str = "cev/planning/goal";
/// Speed on every path point except the last, which is a stop.
pub const CRUISE_MPS: f64 = 0.8;

/// Half of the merceves width (0.31 m) plus 0.14 m of margin. Pose centers inside
/// this square of an obstacle are lethal. Above ~0.6 m a 2 m hallway seals shut.
pub const INSCRIBED_RADIUS_M: f64 = 0.45;
/// Past the lethal square, cell cost falls from 252 to 1 over this distance.
pub const DECAY_M: f64 = 0.8;

// Must match pure_pursuit/src/config.rs (WHEELBASE, MAX_STEERING_ANGLE).
pub const WHEELBASE_M: f64 = 0.66;
pub const MAX_STEER_RAD: f64 = 11.0_f64.to_radians();

fn hardware() -> Option<&'static cev_config::Hardware> {
    use std::sync::OnceLock;
    static HW: OnceLock<Option<cev_config::Hardware>> = OnceLock::new();
    HW.get_or_init(cev_config::Hardware::from_env).as_ref()
}

pub fn inscribed_radius_m() -> f64 {
    hardware().map(|h| h.footprint_radius_m).unwrap_or(INSCRIBED_RADIUS_M)
}

pub fn wheelbase_m() -> f64 {
    hardware().map(|h| h.wheelbase_m).unwrap_or(WHEELBASE_M)
}

pub fn max_steer_rad() -> f64 {
    hardware().map(|h| h.max_steering_rad()).unwrap_or(MAX_STEER_RAD)
}
