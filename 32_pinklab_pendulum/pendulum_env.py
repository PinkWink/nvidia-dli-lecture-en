"""Lesson 32: reinforcement learning environment of the PinkLAB rotary inverted pendulum (Isaac Lab, Direct style).

A motor turns the arm (base_to_arm) horizontally, and the pendulum at the end of the arm (arm_to_pendulum) rotates freely without a motor.
The policy sets only the angular acceleration of the arm. The task is to swing the hanging pendulum up and keep it upright.

Matched to the real device
    Action            a ∈ [-1, 1] → arm angular acceleration 150·a rad/s² (same convention as the real firmware). Integrated to a speed and clipped at ±5 rad/s
    Arm limit         beyond ±125°, maximum acceleration to the opposite side instead of the policy command (the brake of the real firmware)
    Pendulum friction friction proportional to speed + friction that follows only the direction. Values measured by swinging the real device
    Control period    physics 700 Hz, policy 58.33 Hz (once every 12 physics steps)

Imperfections of the real device (Lesson 33, turned on by settings)
    delay_range     delay until the command reaches the arm
    friction_range  scale of the pendulum friction
    sensor_noise    resolution and noise of the angle sensor, pendulum speed from angle differences, arm angle counted in steps
"""
import math
import os

import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg, ViewerCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, "model", "model_v3_nodisc.usd")

MAX_ACCEL = 150.0                 # arm angular acceleration for action 1 [rad/s²]
MAX_ARM_SPEED = 5.0               # arm speed limit [rad/s]
ARM_RAIL = math.radians(125.0)    # arm angle limit [rad]
PENDULUM_INERTIA = 3.258e-05      # inertia of the pendulum about the axis [kg·m²]
VISCOUS = 0.60 * PENDULUM_INERTIA     # friction proportional to speed [N·m·s]. Measured on the real device: 0.60 /s
ENCODER_STEP = 2.0 * math.pi / 4096       # resolution of the pendulum angle sensor (12 bit) [rad]
MOTOR_STEP = 2.0 * math.pi / 1600         # one step of the stepper motor [rad]
ENCODER_NOISE = 0.002                     # noise of the pendulum angle sensor [rad]
MAX_DELAY_STEPS = 32                      # number of physics steps kept for the delay (up to 32 / 700 = 46 ms)
COULOMB = 2.50 * PENDULUM_INERTIA     # friction that follows only the direction [N·m]. Measured on the real device: 2.50 rad/s²
GRAVITY_TORQUE = 0.00694 * 9.81 * 0.05585     # pendulum mass x gravity x distance to the center of mass [N·m]

ROBOT_CFG = ArticulationCfg(
    prim_path="/World/envs/env_.*/Robot",
    spawn=sim_utils.UsdFileCfg(usd_path=MODEL),
    init_state=ArticulationCfg.InitialStateCfg(joint_pos={"base_to_arm": 0.0, "arm_to_pendulum": 0.0}),
    actuators={
        # Arm: a drive that follows the given speed exactly (stepper motor). The force limit is the holding torque of the motor
        "motor": ImplicitActuatorCfg(joint_names_expr=["base_to_arm"], stiffness=0.0, damping=16414.0,
                                     effort_limit_sim=0.14, velocity_limit_sim=50.0),
        # Pendulum: no drive. Friction is applied as a torque in _apply_action below
        "pendulum": ImplicitActuatorCfg(joint_names_expr=["arm_to_pendulum"], stiffness=0.0, damping=0.0),
    },
)


@configclass
class PendulumEnvCfg(DirectRLEnvCfg):
    sim: SimulationCfg = SimulationCfg(dt=1.0 / 700.0, render_interval=12)
    decimation = 12                       # 700 / 12 = 58.33 Hz
    episode_length_s = 8.0
    action_space = 1
    observation_space = 6
    state_space = 0
    scene: InteractiveSceneCfg = InteractiveSceneCfg(num_envs=4096, env_spacing=0.5, replicate_physics=True)
    robot: ArticulationCfg = ROBOT_CFG

    viewer = ViewerCfg(eye=(1.5, 1.5, 0.9), lookat=(0.0, 0.0, 0.1))

    # Imperfections of the real device (Lesson 33). All off by default = ideal simulation
    delay_range = (0.0, 0.0)              # delay until the command reaches the arm [s]. One value is drawn from this range per environment
    friction_range = (1.0, 1.0)           # scale multiplied to the pendulum friction. One value is drawn per environment
    sensor_noise = False                  # True: adds resolution · noise like the real sensor, and computes the pendulum speed from angle differences

    start_hanging = False                 # True: always start hanging down (for playback)
    # Reward weights
    energy_weight = 0.5                   # how far the pendulum energy is from "standing still upright"
    arm_center_weight = 0.02              # how far the arm is from the center [1/rad²]
    arm_speed_weight = 0.001              # how fast the arm is
    action_rate_weight = 0.01             # how abruptly the action changed


class PendulumEnv(DirectRLEnv):
    cfg: PendulumEnvCfg

    def __init__(self, cfg: PendulumEnvCfg, render_mode: str | None = None, **kwargs):
        super().__init__(cfg, render_mode, **kwargs)
        self.arm = self.robot.find_joints("base_to_arm")[0][0]
        self.pendulum = self.robot.find_joints("arm_to_pendulum")[0][0]
        self.action = torch.zeros(self.num_envs, device=self.device)
        self.previous_action = torch.zeros_like(self.action)
        self.arm_speed_command = torch.zeros_like(self.action)
        self.arm_angle_command = torch.zeros_like(self.action)              # arm angle counted in steps (the value the real device reports)
        self.accel_history = torch.zeros(self.num_envs, MAX_DELAY_STEPS, device=self.device)   # recent commands
        self.delay_steps = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.friction_scale = torch.ones(self.num_envs, device=self.device)
        self.measured_angle = torch.zeros_like(self.action)                 # pendulum angle read by the sensor (previous one)
        self.rows = torch.arange(self.num_envs, device=self.device)

    def _setup_scene(self):
        self.robot = Articulation(self.cfg.robot)
        self.scene.clone_environments(copy_from_source=False)
        self.scene.articulations["robot"] = self.robot
        ground = sim_utils.GroundPlaneCfg(color=(0.12, 0.12, 0.14))
        ground.func("/World/Ground", ground)
        light = sim_utils.DomeLightCfg(intensity=700.0)
        light.func("/World/Light", light)

    # ---- Action ----
    def _pre_physics_step(self, actions: torch.Tensor):
        self.previous_action = self.action
        self.action = actions.squeeze(-1).clamp(-1.0, 1.0)

    def _apply_action(self):
        """Called on every physics step (1/700 s)."""
        self.accel_history = torch.roll(self.accel_history, 1, dims=1)      # shift the commands back by one slot
        self.accel_history[:, 0] = self.action * MAX_ACCEL                  # write the current command at the front
        accel = self.accel_history[self.rows, self.delay_steps]             # use the command from delay_steps ago
        arm_angle = self.robot.data.joint_pos[:, self.arm]
        accel = torch.where(arm_angle >= ARM_RAIL, torch.full_like(accel, -MAX_ACCEL), accel)     # beyond the limit: brake
        accel = torch.where(arm_angle <= -ARM_RAIL, torch.full_like(accel, MAX_ACCEL), accel)
        self.arm_speed_command = (self.arm_speed_command + accel * self.physics_dt).clamp(-MAX_ARM_SPEED, MAX_ARM_SPEED)
        self.arm_angle_command = self.arm_angle_command + self.arm_speed_command * self.physics_dt
        self.robot.set_joint_velocity_target(self.arm_speed_command.unsqueeze(-1), joint_ids=[self.arm])
        speed = self.robot.data.joint_vel[:, self.pendulum]
        friction = self.friction_scale * (-VISCOUS * speed - COULOMB * torch.tanh(speed / 0.05))
        self.robot.set_joint_effort_target(friction.unsqueeze(-1), joint_ids=[self.pendulum])

    # ---- Observation ----
    def upright_angle(self) -> torch.Tensor:
        """Pendulum angle. 0 = upright, ±π = hanging down."""
        angle = self.robot.data.joint_pos[:, self.pendulum] - math.pi      # joint value 0 is the hanging pose
        return torch.atan2(torch.sin(angle), torch.cos(angle))

    def _get_observations(self) -> dict:
        theta = self.upright_angle()
        arm_angle = self.robot.data.joint_pos[:, self.arm]
        arm_speed = self.robot.data.joint_vel[:, self.arm]
        pendulum_speed = self.robot.data.joint_vel[:, self.pendulum]
        if self.cfg.sensor_noise:
            # Pendulum: 12-bit resolution + noise. There is no speed sensor, so the angle difference is divided by time
            theta = torch.round(theta / ENCODER_STEP) * ENCODER_STEP + ENCODER_NOISE * torch.randn_like(theta)
            difference = theta - self.measured_angle
            difference = torch.atan2(torch.sin(difference), torch.cos(difference))
            pendulum_speed = difference / self.step_dt
            self.measured_angle = theta
            # Arm: the real device does not measure the arm. The count of steps sent to the motor is used
            arm_angle = torch.floor(self.arm_angle_command / MOTOR_STEP) * MOTOR_STEP
            arm_speed = self.arm_speed_command
        observation = torch.stack([
            arm_angle,                                       # arm angle [rad]
            torch.sin(theta), torch.cos(theta),              # pendulum angle (as sin, cos so the value is continuous over a full turn)
            arm_speed,                                       # arm speed [rad/s]
            pendulum_speed,                                  # pendulum speed [rad/s]
            self.action,                                     # previous action
        ], dim=-1)
        return {"policy": observation}

    # ---- Reward ----
    def _get_rewards(self) -> torch.Tensor:
        theta = self.upright_angle()
        speed = self.robot.data.joint_vel[:, self.pendulum]
        upright = (1.0 + torch.cos(theta)) / 2.0                                # 1 when upright, 0 when hanging
        # Energy of the pendulum. Scaled so that standing still upright is 0 and hanging still is -1
        energy = (0.5 * PENDULUM_INERTIA * speed ** 2 + GRAVITY_TORQUE * (torch.cos(theta) - 1.0)) / (2.0 * GRAVITY_TORQUE)
        arm_angle = self.robot.data.joint_pos[:, self.arm]
        arm_speed = self.robot.data.joint_vel[:, self.arm]
        self.extras["log"] = {"upright": upright.mean(), "energy_error": energy.abs().mean()}
        return (upright
                - self.cfg.energy_weight * energy.abs().clamp(max=2.0)
                - self.cfg.arm_center_weight * arm_angle ** 2
                - self.cfg.arm_speed_weight * arm_speed ** 2
                - self.cfg.action_rate_weight * (self.action - self.previous_action) ** 2)

    # ---- Termination ----
    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return torch.zeros_like(time_out), time_out        # ends only when the time runs out. The brake handles the arm limit

    # ---- Reset ----
    def _reset_idx(self, env_ids):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        super()._reset_idx(env_ids)
        count = len(env_ids)
        position = torch.zeros(count, 2, device=self.device)
        velocity = torch.zeros(count, 2, device=self.device)
        if self.cfg.start_hanging:
            position[:, self.pendulum] = torch.empty(count, device=self.device).uniform_(-0.05, 0.05)
        else:                                             # the pendulum starts anywhere in a full turn, the arm within ±57°
            position[:, self.pendulum] = torch.empty(count, device=self.device).uniform_(-math.pi, math.pi)
            position[:, self.arm] = torch.empty(count, device=self.device).uniform_(-1.0, 1.0)
            velocity[:, self.pendulum] = torch.empty(count, device=self.device).uniform_(-1.0, 1.0)
        self.robot.write_joint_state_to_sim(position, velocity, env_ids=env_ids)
        self.action[env_ids] = 0.0
        self.previous_action[env_ids] = 0.0
        self.arm_speed_command[env_ids] = 0.0
        self.arm_angle_command[env_ids] = position[:, self.arm]
        self.accel_history[env_ids] = 0.0
        self.measured_angle[env_ids] = torch.atan2(torch.sin(position[:, self.pendulum] - math.pi),
                                                   torch.cos(position[:, self.pendulum] - math.pi))
        low, high = self.cfg.delay_range                 # draw a new delay and friction for each environment
        delay = torch.empty(count, device=self.device).uniform_(low, high)
        self.delay_steps[env_ids] = (delay / self.physics_dt).round().long().clamp(0, MAX_DELAY_STEPS - 1)
        low, high = self.cfg.friction_range
        self.friction_scale[env_ids] = torch.empty(count, device=self.device).uniform_(low, high)
