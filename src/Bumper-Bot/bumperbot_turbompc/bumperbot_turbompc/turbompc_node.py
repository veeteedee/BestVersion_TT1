import math
import numpy as np
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist

import jax
import jax.numpy as jnp
from jax import config

from turbompc.problems.optimal_control_problem import OptimalControlProblem
from turbompc.solvers import TurboMPCSolver

from bumperbot_turbompc.diffdrive_dynamics import DiffDriveDynamics


config.update("jax_enable_x64", False)


def yaw_from_quaternion(q):
    """
    Convert quaternion to yaw.
    """
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(angle):
    """
    Wrap angle to [-pi, pi].
    """
    return math.atan2(math.sin(angle), math.cos(angle))


class TurboMPCNode(Node):
    def __init__(self):
        super().__init__("turbompc_node")

        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("path_topic", "/plan")
        self.declare_parameter("cmd_topic", "/cmd_vel_turbompc")
        self.declare_parameter("controller_frequency", 15.0)

        self.declare_parameter("horizon", 25)
        self.declare_parameter("dt", 0.08)

        self.declare_parameter("vx_min", 0.0)
        self.declare_parameter("vx_max", 0.15)
        self.declare_parameter("wz_min", -0.40)
        self.declare_parameter("wz_max", 0.40)

        self.declare_parameter("weight_x", 8.0)
        self.declare_parameter("weight_y", 8.0)
        self.declare_parameter("weight_theta", 1.5)
        self.declare_parameter("weight_v", 0.05)
        self.declare_parameter("weight_w", 0.05)
        self.declare_parameter("weight_control_rate_v", 0.3)
        self.declare_parameter("weight_control_rate_w", 0.3)

        self.odom_topic = self.get_parameter("odom_topic").value
        self.path_topic = self.get_parameter("path_topic").value
        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.controller_frequency = float(self.get_parameter("controller_frequency").value)

        self.N = int(self.get_parameter("horizon").value)
        self.dt = float(self.get_parameter("dt").value)

        self.vx_min = float(self.get_parameter("vx_min").value)
        self.vx_max = float(self.get_parameter("vx_max").value)
        self.wz_min = float(self.get_parameter("wz_min").value)
        self.wz_max = float(self.get_parameter("wz_max").value)

        self.current_state = None
        self.latest_path = None
        self.previous_solution = None

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            20
        )

        self.path_sub = self.create_subscription(
            Path,
            self.path_topic,
            self.path_callback,
            10
        )

        self.dynamics = DiffDriveDynamics()

        self.problem_params = self.create_default_problem_params()
        self.problem = OptimalControlProblem(
            dynamics=self.dynamics,
            params=self.problem_params
        )

        solver_params = {
            "num_sqp_iteration_max": 1,
            "tol_convergence": 1.0e-2,
            "convergence_criterion": "step",
            "linesearch": False,
            "admm": {
                "rho": 1.0,
                "sigma": 1.0e-6,
                "max_iter": 5,
                "eps_abs": 1.0e-2,
                "eps_rel": 1.0e-2,
                "relaxation_parameter": 1.6,
                "pcg": {
                    "max_iter": 20,
                    "tol_epsilon": 1.0e-3
                }
            }
        }

        self.solver = TurboMPCSolver(
            self.problem,
            params=solver_params,
            forward_backend="admm_jax_loop_pcg",
            backward_backend="admm_jax_loop_pcg",
            use_full_hessian=False
        )

        timer_period = 1.0 / self.controller_frequency
        self.timer = self.create_timer(timer_period, self.control_loop)

        self.get_logger().info("TurboMPC parallel node started.")
        self.get_logger().info(f"Sub odom: {self.odom_topic}")
        self.get_logger().info(f"Sub path: {self.path_topic}")
        self.get_logger().info(f"Pub cmd: {self.cmd_topic}")

    def create_default_problem_params(self):
        nx = self.dynamics.num_states
        nu = self.dynamics.num_controls

        q = jnp.array([
            float(self.get_parameter("weight_x").value),
            float(self.get_parameter("weight_y").value),
            float(self.get_parameter("weight_theta").value),
        ])

        r = jnp.array([
            float(self.get_parameter("weight_v").value),
            float(self.get_parameter("weight_w").value),
        ])

        dr = jnp.array([
            float(self.get_parameter("weight_control_rate_v").value),
            float(self.get_parameter("weight_control_rate_w").value),
        ])

        params = {
            # Dynamics / discretization
            "horizon": self.N,
            "discretization_resolution": self.dt,
            "discretization_scheme": 0,  # 0 = Euler

            # Initial condition
            "initial_state": jnp.zeros(nx),
            "initial_guess_final_state": jnp.zeros(nx),

            # Field bắt buộc trong TurboMPC hiện tại
            # False nghĩa là không ép u0 phải bằng initial_control
            "constrain_initial_control": False,
            "initial_control": jnp.zeros(nu),

            # Reference trajectories
            "reference_state_trajectory": jnp.zeros((self.N + 1, nx)),
            "reference_control_trajectory": jnp.zeros((self.N + 1, nu)),

            # Cost parameters
            "penalize_control_reference": False,
            "weights_penalization_reference_state_trajectory": q,
            "weights_penalization_final_state": q,
            "weights_penalization_control_squared": r,
            "weights_penalization_control_rate": dr,

            # Control bounds cho robot diff-drive
            "control_min_bounds": jnp.array([self.vx_min, self.wz_min]),
            "control_max_bounds": jnp.array([self.vx_max, self.wz_max]),

            # State bounds: để rất rộng, xem như không giới hạn
            "state_min_bounds": -1.0e7 * jnp.ones(nx),
            "state_max_bounds": 1.0e7 * jnp.ones(nx),

            # Không dùng slack variables ở bước đầu
            "use_slack_variables": False,
            "slack_penalization_weight": 0.0,

            # Rescaling: bắt buộc phải có key, dù đang tắt
            "rescale_optimization_variables": False,
            "state_rescaling_min": -jnp.ones(nx),
            "state_rescaling_max": jnp.ones(nx),
            "control_rescaling_min": jnp.array([self.vx_min, self.wz_min]),
            "control_rescaling_max": jnp.array([self.vx_max, self.wz_max]),

            # Dynamics parameters
            "dynamics_state_dot_params": {},
        }

        return params

    def odom_callback(self, msg):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        theta = yaw_from_quaternion(msg.pose.pose.orientation)

        self.current_state = np.array([px, py, theta], dtype=np.float64)

    def path_callback(self, msg):
        if len(msg.poses) == 0:
            return

        self.latest_path = msg

    def build_reference_trajectory(self):
        """
        Tạo reference trajectory từ path.
        Bản đơn giản: lấy đều các điểm trên path.
        """
        nx = self.dynamics.num_states

        if self.latest_path is None or len(self.latest_path.poses) == 0:
            if self.current_state is None:
                return jnp.zeros((self.N + 1, nx))

            # Nếu chưa có path, giữ nguyên vị trí hiện tại.
            ref = np.tile(self.current_state, (self.N + 1, 1))
            return jnp.array(ref)

        poses = self.latest_path.poses
        n_path = len(poses)

        ref = np.zeros((self.N + 1, nx), dtype=np.float64)

        for k in range(self.N + 1):
            idx = min(k, n_path - 1)

            p = poses[idx].pose.position
            q = poses[idx].pose.orientation

            ref[k, 0] = p.x
            ref[k, 1] = p.y
            ref[k, 2] = yaw_from_quaternion(q)

        # Nếu orientation path không đáng tin, dùng heading giữa 2 điểm gần nhau.
        for k in range(self.N):
            dx = ref[k + 1, 0] - ref[k, 0]
            dy = ref[k + 1, 1] - ref[k, 1]
            if math.hypot(dx, dy) > 1.0e-3:
                ref[k, 2] = math.atan2(dy, dx)

        ref[-1, 2] = ref[-2, 2]

        return jnp.array(ref)

    def make_warm_start(self, params):
        if self.previous_solution is None:
            return self.solver.initial_guess(params)

        sol = self.previous_solution

        return sol._replace(
            states=jnp.concatenate([sol.states[1:], sol.states[-1:]], axis=0),
            controls=jnp.concatenate([sol.controls[1:], sol.controls[-1:]], axis=0),
            slack=jnp.concatenate([sol.slack[1:], sol.slack[-1:]], axis=0),
        )

    def publish_stop(self):
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            "TurboMPC publish stop: v=0.0000, w=0.0000",
            throttle_duration_sec=1.0
        )

    def control_loop(self):
        if self.current_state is None:
            self.publish_stop()
            return

        x0 = jnp.array(self.current_state)
        x_ref = self.build_reference_trajectory()

        params = dict(self.problem_params)
        params["initial_state"] = x0
        params["initial_guess_final_state"] = x_ref[-1]
        params["reference_state_trajectory"] = x_ref
        params["reference_control_trajectory"] = jnp.zeros((self.N + 1, 2))

        try:
            guess = self.make_warm_start(params)
            t0 = time.perf_counter()

            solution = self.solver.solve(guess, problem_params=params)

            solve_time = time.perf_counter() - t0

            self.get_logger().info(
                f"TurboMPC solve_time={solve_time:.3f}s",
                throttle_duration_sec=1.0
            )

            self.previous_solution = solution

            u0 = np.array(solution.controls[0])

            v = float(np.clip(u0[0], self.vx_min, self.vx_max))
            w = float(np.clip(u0[1], self.wz_min, self.wz_max))

            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                f"TurboMPC publish: v={v:.4f}, w={w:.4f}",
                throttle_duration_sec=1.0
            )

        except Exception as e:
            self.get_logger().warn(f"TurboMPC failed: {e}")
            self.publish_stop()


def main(args=None):
    rclpy.init(args=args)
    node = TurboMPCNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()