"""Rotor thrust model of the Isaac Sim drone (data_collection_ur5_gripper isaacsim/scripts/drone_flight.py DroneFlight._step,
from Pegasus Simulator QuadraticThrustCurve + LinearDrag + PX4 Gazebo motor_model lag). Same order and equations:

  1. the omega command of the PREVIOUS step is applied now (one step delay), through the first-order motor lag
         omega += (omega_cmd - omega) (1 - exp(-dt / tau)),  tau = tau_up if omega_cmd > omega else tau_down
  2. thrust F_i = k omega_i^2 along the rotor axis at the rotor position
     reaction torque sum(c omega_i^2 dir_i) about the body z axis, linear drag -R D R^T (v - w) at the body origin
     (w = wind velocity, world; 0 = still air as in Isaac Sim. Gazebo: the vrx::USVWind wind of the boat, gusts included)
  3. the new command (from PX4) is stored for the next step

Values come from isaac_flight.yaml (exported from Isaac Sim: rotor positions / axes / directions, k, c, drag, PX4
motor mapping omega = scaling u + zero_position_armed). Gazebo applies the result as one wrench at the body origin
(world frame) = the same forces as Isaac Sim's per-rotor forces + body torque.
"""
import numpy as np
import yaml

# Prop spin (visual only, Isaac Sim drone_flight.py VISUAL_FORCE / flight.prop_visual_speed / prop_idle_speed of
# drone_iris.yaml, from Pegasus handle_propeller_visual): joint speed = visual speed x direction if the rotor thrust
# >= 0.1 N, idle speed x direction if 0 < thrust < 0.1 N, 0 if no thrust. Overwritten every physics step.
PROP_VISUAL_FORCE = 0.1     # N
PROP_VISUAL_SPEED = 100.0   # rad/s
PROP_IDLE_SPEED = 5.0       # rad/s


def prop_speeds(forces, directions):
    """Isaac Sim prop joint speeds [rad/s] from the rotor thrusts F = k omega^2 applied in this step."""
    f = np.asarray(forces, dtype=float)
    spd = np.where(f >= PROP_VISUAL_FORCE, PROP_VISUAL_SPEED, np.where(f > 0, PROP_IDLE_SPEED, 0.0))
    return spd * np.asarray(directions, dtype=float)


def quat_wxyz_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def load_flight(path):
    with open(path) as f:
        return yaml.safe_load(f)


class ThrustModel:
    def __init__(self, fl):
        self.pos = np.array([r['position'] for r in fl['rotors']], dtype=float)       # body frame [m]
        self.axis = np.array([r['thrust_axis'] for r in fl['rotors']], dtype=float)   # body frame
        self.dir = np.array([r['direction'] for r in fl['rotors']], dtype=float)
        self.k = float(fl['rotor_constant'])
        self.c = float(fl['rolling_moment_coefficient'])
        self.w_max = float(fl['max_rotor_velocity'])
        self.drag = np.array(fl['linear_drag'], dtype=float)
        md = (fl.get('px4') or {}).get('motor_dynamics') or {}
        self.tau = (float(md['tau_up']), float(md['tau_down'])) if md.get('enabled') else None
        self.omega = np.zeros(len(self.dir))
        self.omega_cmd = np.zeros(len(self.dir))
        self.forces = np.zeros(len(self.dir))       # rotor thrusts of the last step() [N]

    def reset(self):
        self.omega[:] = 0.0
        self.omega_cmd[:] = 0.0
        self.forces = np.zeros(len(self.dir))

    def step(self, dt, R, v, wind=None):
        """Apply the stored command (lag) and return the wrench (force, torque about the body origin), world frame.
        wind: wind velocity (world) [m/s]; the drag acts on the air-relative velocity v - wind (None = still air)."""
        if self.tau is None:
            self.omega = self.omega_cmd.copy()
        else:
            tau = np.where(self.omega_cmd > self.omega, self.tau[0], self.tau[1])
            self.omega = self.omega + (self.omega_cmd - self.omega) * (1.0 - np.exp(-dt / tau))
        F = self.forces = self.k * self.omega ** 2
        f_rot = (R @ self.axis.T).T * F[:, None]                     # world, per rotor
        r_rot = (R @ self.pos.T).T                                   # world offset from the body origin
        v_air = v if wind is None else v - wind
        force = f_rot.sum(axis=0) + R @ (-self.drag * (R.T @ v_air))
        torque = np.cross(r_rot, f_rot).sum(axis=0) + float((self.c * self.omega ** 2 * self.dir).sum()) * R[:, 2]
        return force, torque

    def set_command(self, omega_cmd):
        self.omega_cmd = np.clip(np.asarray(omega_cmd, dtype=float), 0.0, self.w_max)

    def hover_omega(self, mass, g=9.81):
        return float(np.sqrt(mass * g / (len(self.dir) * self.k)))
