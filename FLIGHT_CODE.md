```python
from std_msgs.msg import Empty
import os
import time
import csv
from datetime import datetime
os.environ['ACADOS_SOURCE_DIR'] = os.path.expanduser('~/acados')

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import numpy as np
import casadi as ca
from acados_template import AcadosOcp, AcadosOcpSolver, AcadosModel
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleAttitude,
    BatteryStatus
)

FAN_PERCENT      = 100.0
FAN_DELAY_BEFORE = 3.0
WIND_DURATION    = 20.0
USE_WIND_PREVIEW = True
USE_INTEGRAL     = True
YAW_SETPOINT_DEG = 0.0

PREVIEW_GAIN     = 1.0
PREVIEW_SHIFT    = 0.0
PREVIEW_NOISE    = 0.0
PREVIEW_LEAD     = None
NOISE_SEED       = None

CD_SCALE         = 1.0

Q_INT            = 10.0
Q_INT_Z          = 10.0
INT_LIM          = 3.0
INT_LIM_Z        = 1.0
ANGLE_LIM        = 45.0
THRUST_MIN       = 0.35
THRUST_MAX       = 0.92
Q_POS            = 60.0
WIND_MAX      = 16.0 * (FAN_PERCENT / 100.0)
ANGLE_LIM_RAD = np.radians(ANGLE_LIM)
YAW_SP_RAD    = float(np.radians(YAW_SETPOINT_DEG))
Q_INT_EFF     = Q_INT if USE_INTEGRAL else 0.0
Q_INT_Z_EFF   = Q_INT_Z
HOVER_THRUST  = 0.639
TAKEOFF_ALT   = 1.0
if NOISE_SEED is None:
    NOISE_SEED = int(time.time()) % 100000
RNG = np.random.default_rng(NOISE_SEED)

m   = 1.9
g   = 9.81
Cd  = 1.1
A_f = 0.0755
rho = 1.225
tau = 0.25
dt  = 0.1
N   = 20
CTRL_HZ = 50
CTRL_DT = 1.0 / CTRL_HZ

THRUST_MIN_N = (THRUST_MIN / HOVER_THRUST) * m * g
THRUST_MAX_N = (THRUST_MAX / HOVER_THRUST) * m * g

px    = ca.MX.sym('px');    py    = ca.MX.sym('py');    pz    = ca.MX.sym('pz')
vx    = ca.MX.sym('vx');    vy    = ca.MX.sym('vy');    vz    = ca.MX.sym('vz')
phi   = ca.MX.sym('phi');   theta = ca.MX.sym('theta'); psi   = ca.MX.sym('psi')
ix    = ca.MX.sym('ix');    iy    = ca.MX.sym('iy');    iz    = ca.MX.sym('iz')
x_sym = ca.vertcat(px, py, pz, vx, vy, vz, phi, theta, psi, ix, iy, iz)

T         = ca.MX.sym('T')
phi_cmd   = ca.MX.sym('phi_cmd')
theta_cmd = ca.MX.sym('theta_cmd')
psi_cmd_delta = ca.MX.sym('psi_cmd_delta')
u_sym = ca.vertcat(T, phi_cmd, theta_cmd, psi_cmd_delta)

wx = ca.MX.sym('wx'); wy = ca.MX.sym('wy'); wz = ca.MX.sym('wz')
psi_ref = ca.MX.sym('psi_ref')
p_sym = ca.vertcat(wx, wy, wz, psi_ref)

vrel_x = vx - wx;  vrel_y = vy - wy;  vrel_z = vz - wz
drag_coeff = 0.5 * rho * (Cd * A_f * CD_SCALE) / m
v_rel_norm = ca.sqrt(vrel_x**2 + vrel_y**2 + vrel_z**2 + 0.01)

ax = -(T/m)*(ca.cos(phi)*ca.sin(theta)*ca.cos(psi) + ca.sin(phi)*ca.sin(psi)) - drag_coeff*v_rel_norm*vrel_x
ay = -(T/m)*(ca.cos(phi)*ca.sin(theta)*ca.sin(psi) - ca.sin(phi)*ca.cos(psi)) - drag_coeff*v_rel_norm*vrel_y
az =  (T/m)*ca.cos(phi)*ca.cos(theta) - g - drag_coeff*v_rel_norm*vrel_z

f_expr = ca.vertcat(vx, vy, vz, ax, ay, az,
                    (phi_cmd - phi)/tau, (theta_cmd - theta)/tau, (psi_ref + psi_cmd_delta - psi)/tau,
                    px, py, pz - TAKEOFF_ALT)

model = AcadosModel()
model.name = f'quadrotor_nmpc_int3_cd{round(CD_SCALE*100):03d}'
model.x = x_sym
model.u = u_sym
model.p = p_sym
model.f_expl_expr = f_expr

ocp = AcadosOcp()
ocp.model = model
ocp.dims.N = N
ocp.cost.cost_type   = 'LINEAR_LS'
ocp.cost.cost_type_e = 'LINEAR_LS'

nx, nu = 12, 4
ny = nx + nu
ocp.cost.Vx   = np.zeros((ny, nx));  ocp.cost.Vx[:nx, :] = np.eye(nx)
ocp.cost.Vu   = np.zeros((ny, nu));  ocp.cost.Vu[nx:, :] = np.eye(nu)
ocp.cost.Vx_e = np.eye(nx)

Q_diag = np.array([Q_POS, Q_POS, 80, 1, 1, 1,  0.1, 0.1,  0.1, Q_INT_EFF, Q_INT_EFF, Q_INT_Z_EFF])
R_diag = np.array([0.01, 10, 10, 10])
ocp.cost.W   = np.diag(np.concatenate([Q_diag, R_diag]))
ocp.cost.W_e = 3.0 * np.diag(Q_diag)

u_hover = np.array([m*g, 0, 0, 0])
ocp.cost.yref   = np.concatenate([np.zeros(nx), u_hover])
ocp.cost.yref_e = np.zeros(nx)

ocp.constraints.lbu = np.array([THRUST_MIN_N, -ANGLE_LIM_RAD, -ANGLE_LIM_RAD, 0.0])
ocp.constraints.ubu = np.array([THRUST_MAX_N,  ANGLE_LIM_RAD,  ANGLE_LIM_RAD, 0.0])
ocp.constraints.idxbu = np.array([0, 1, 2, 3])
ocp.constraints.x0 = np.zeros(nx)
ocp.parameter_values = np.zeros(4)

ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
ocp.solver_options.integrator_type = 'ERK'
ocp.solver_options.sim_method_num_stages = 4
ocp.solver_options.nlp_solver_type = 'SQP_RTI'
ocp.solver_options.tf = N * dt

print("ACADOS solver generating...")
solver = AcadosOcpSolver(ocp, json_file=f'acados_ocp_int3_cd{round(CD_SCALE*100):03d}.json')
print("ACADOS solver ready")

FAN_CMD_ON    = FAN_DELAY_BEFORE
FAN_CMD_OFF   = FAN_DELAY_BEFORE + WIND_DURATION
FAN_DELAY_ON  = 2.4
FAN_DELAY_OFF = 0.41
WIND_ACCEL    = {40.0: 3.8, 60.0: 4.9, 80.0: 4.9}.get(FAN_PERCENT, 4.6)
WIND_DECEL    = 2.0

def get_wind(t):
    rise_start = FAN_CMD_ON + FAN_DELAY_ON
    fall_start = FAN_CMD_OFF + FAN_DELAY_OFF
    if t < rise_start:
        w = 0.0
    elif t < fall_start:
        w = min(WIND_MAX, WIND_ACCEL * (t - rise_start))
    else:
        w_at_fall = min(WIND_MAX, WIND_ACCEL * (fall_start - rise_start))
        w = max(0.0, w_at_fall - WIND_DECEL * (t - fall_start))
    return np.array([-w, 0.0, 0.0])

def get_wind_preview(t_now, k):
    if not USE_WIND_PREVIEW:
        return np.zeros(3)
    t_ahead = k * dt
    if PREVIEW_LEAD is not None and t_ahead > PREVIEW_LEAD + 1e-9:
        t_ahead = PREVIEW_LEAD
    w = get_wind(t_now + t_ahead - PREVIEW_SHIFT) * PREVIEW_GAIN
    if PREVIEW_NOISE > 0.0:
        w = w + np.array([RNG.normal(0.0, PREVIEW_NOISE), 0.0, 0.0])
    return w

NMPC_END = FAN_CMD_OFF + 12.0

def euler_to_quat(roll, pitch, yaw):
    cr, sr = np.cos(roll/2), np.sin(roll/2)
    cp, sp = np.cos(pitch/2), np.sin(pitch/2)
    cy, sy = np.cos(yaw/2), np.sin(yaw/2)
    return [float(cr*cp*cy + sr*sp*sy),
            float(sr*cp*cy - cr*sp*sy),
            float(cr*sp*cy + sr*cp*sy),
            float(cr*cp*sy - sr*sp*cy)]

def quat_to_euler(q):
    w, x, y, z = q
    roll  = np.arctan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = np.arcsin(np.clip(2*(w*y - z*x), -1, 1))
    yaw   = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return roll, pitch, yaw


class NMPCController(Node):
    def __init__(self):
        super().__init__('nmpc_controller')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=1)

        self.pos_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.pos_callback, qos)
        self.att_sub = self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self.att_callback, qos)
        self.batt_sub = self.create_subscription(
            BatteryStatus, '/fmu/out/battery_status',
            self.batt_callback, qos)
        self.batt_sub_v1 = self.create_subscription(
            BatteryStatus, '/fmu/out/battery_status_v1',
            self.batt_callback, qos)

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.traj_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.att_pub = self.create_publisher(
            VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint_v1', 10)
        self.cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.wind_start_pub = self.create_publisher(Empty, '/wind_start', 10)

        self.pos_ned = [0.0, 0.0, 0.0]
        self.vel_ned = [0.0, 0.0, 0.0]
        self.euler = [0.0, 0.0, 0.0]
        self.pos_received = False
        self.att_received = False
        self.batt_v = float('nan')
        self.batt_a = float('nan')
        self.batt_rem = float('nan')

        self.phase = 'TAKEOFF'
        self.counter = 0
        self.stable_count = 0
        self.ref_yaw = 0.0
        self.ref_x = 0.0
        self.ref_y = 0.0
        self.takeoff_x = 0.0
        self.takeoff_y = 0.0
        self.takeoff_set = False
        self.land_sent = False
        self.nmpc_start_monotonic = None

        self.int_x = 0.0
        self.int_y = 0.0
        self.int_z = 0.0

        logdir = os.path.expanduser('~/nmpc_logs')
        os.makedirs(logdir, exist_ok=True)
        tag = (f"fan{FAN_PERCENT:.0f}_prev{'ON' if USE_WIND_PREVIEW else 'OFF'}"
               f"_int{'ON' if USE_INTEGRAL else 'OFF'}")
        if PREVIEW_GAIN != 1.0:    tag += f"_g{PREVIEW_GAIN:g}"
        if PREVIEW_SHIFT != 0.0:   tag += f"_s{PREVIEW_SHIFT:+g}"
        if PREVIEW_NOISE != 0.0:   tag += f"_n{PREVIEW_NOISE:g}"
        if PREVIEW_LEAD is not None: tag += f"_L{PREVIEW_LEAD:g}"
        if CD_SCALE != 1.0:        tag += f"_cd{CD_SCALE:g}"
        if YAW_SETPOINT_DEG != 0.0: tag += f"_yaw{YAW_SETPOINT_DEG:g}"
        if WIND_DURATION != 20.0:  tag += f"_dur{WIND_DURATION:g}"
        run = 1 + len([f for f in os.listdir(logdir) if f.startswith(f'nmpc_{tag}_run')])
        fname = os.path.join(logdir,
            f"nmpc_{tag}_run{run:02d}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
        self.log_file = open(fname, 'w', newline='')
        self.log_file.write(
            f"# FAN_PERCENT={FAN_PERCENT} WIND_MAX={WIND_MAX} USE_WIND_PREVIEW={USE_WIND_PREVIEW} "
            f"USE_INTEGRAL={USE_INTEGRAL} Q_INT={Q_INT_EFF} Q_INT_Z={Q_INT_Z_EFF} INT_LIM={INT_LIM} INT_LIM_Z={INT_LIM_Z} "
            f"tau={tau} Cd={Cd} A_f={A_f} CD_SCALE={CD_SCALE} m={m} HOVER_THRUST={HOVER_THRUST} "
            f"ANGLE_LIM={ANGLE_LIM} THRUST_MAX={THRUST_MAX} Q_POS={Q_POS} N={N} dt={dt} "
            f"PREVIEW_GAIN={PREVIEW_GAIN} PREVIEW_SHIFT={PREVIEW_SHIFT} PREVIEW_NOISE={PREVIEW_NOISE} "
            f"PREVIEW_LEAD={PREVIEW_LEAD} NOISE_SEED={NOISE_SEED} YAW_SETPOINT_DEG={YAW_SETPOINT_DEG} "
            f"WIND_DURATION={WIND_DURATION} FAN_DELAY_ON={FAN_DELAY_ON} WIND_ACCEL={WIND_ACCEL}\n")
        self.log_writer = csv.writer(self.log_file)
        self.log_writer.writerow([
            't', 'wind_true', 'wind_prev0',
            'err_x', 'err_y', 'z', 'vx', 'vy', 'vz', 'roll', 'pitch', 'yaw',
            'int_x', 'int_y', 'int_z',
            'T_raw', 'roll_raw', 'pitch_raw', 'dpsi_raw',
            'roll_cmd', 'pitch_cmd', 'thrust',
            'solve_ms', 'status', 'fallback',
            'batt_v', 'batt_a', 'batt_rem'])
        self.get_logger().info(f'CSV log -> {fname}')

        self.timer = self.create_timer(CTRL_DT, self.timer_callback)
        self.get_logger().info(
            f'NMPC started | fan {FAN_PERCENT:.0f}% -> {WIND_MAX:.1f} m/s | '
            f'preview={USE_WIND_PREVIEW} | integral={USE_INTEGRAL} (Q_INT={Q_INT_EFF}, Q_INT_Z={Q_INT_Z_EFF}) | '
            f'hover_thrust={HOVER_THRUST} | angle {ANGLE_LIM:.0f}deg | thrust<= {THRUST_MAX} | '
            f'gain={PREVIEW_GAIN} shift={PREVIEW_SHIFT} noise={PREVIEW_NOISE} lead={PREVIEW_LEAD} cd_scale={CD_SCALE} yaw={YAW_SETPOINT_DEG}')

    def pos_callback(self, msg):
        self.pos_ned = [msg.x, msg.y, msg.z]
        self.vel_ned = [msg.vx, msg.vy, msg.vz]
        self.pos_received = True

    def att_callback(self, msg):
        self.euler = list(quat_to_euler(msg.q))
        self.att_received = True

    def batt_callback(self, msg):
        self.batt_v = float(msg.voltage_v)
        self.batt_a = float(msg.current_a)
        self.batt_rem = float(msg.remaining)

    def timer_callback(self):
        self.counter += 1
        ts = int(self.get_clock().now().nanoseconds / 1000)

        if self.phase == 'TAKEOFF':
            self.do_takeoff(ts)
        elif self.phase == 'NMPC':
            self.do_nmpc(ts)
        elif self.phase == 'LAND':
            self.do_land(ts)

    def do_takeoff(self, ts):
        mode_msg = OffboardControlMode()
        mode_msg.position = True
        mode_msg.velocity = False
        mode_msg.acceleration = False
        mode_msg.attitude = False
        mode_msg.body_rate = False
        mode_msg.timestamp = ts
        self.offboard_pub.publish(mode_msg)

        if self.pos_received and not self.takeoff_set:
            self.takeoff_x = self.pos_ned[0]
            self.takeoff_y = self.pos_ned[1]
            self.takeoff_set = True

        sp = TrajectorySetpoint()
        sp.position = [self.takeoff_x, self.takeoff_y, -TAKEOFF_ALT]
        sp.yaw = YAW_SP_RAD
        sp.timestamp = ts
        self.traj_pub.publish(sp)

        if self.counter == int(4.0 * CTRL_HZ):
            self.set_offboard_mode()
            self.get_logger().info('Offboard mode requested')
        if self.counter == int(5.0 * CTRL_HZ):
            self.arm()
            self.get_logger().info('Arm requested - Taking off in POSITION mode')

        if self.counter > int(6.0 * CTRL_HZ) and self.pos_received:
            z_alt = -self.pos_ned[2]
            vz = -self.vel_ned[2]
            alt_ok = abs(z_alt - TAKEOFF_ALT) < 0.15
            vz_ok = abs(vz) < 0.15
            yaw_err = (self.euler[2] - YAW_SP_RAD + np.pi) % (2*np.pi) - np.pi
            yaw_ok = abs(yaw_err) < np.radians(5.0)

            if alt_ok and vz_ok and yaw_ok:
                self.stable_count += 1
            else:
                self.stable_count = 0

            if self.counter % CTRL_HZ == 0:
                print(f"[TAKEOFF] z={z_alt:.2f}m | vz={vz:.2f}m/s | yaw={np.degrees(self.euler[2]):+.1f} (sp {YAW_SETPOINT_DEG:+.0f}) | stable={self.stable_count} | V={self.batt_v:.2f}")

            if self.stable_count >= int(3.0 * CTRL_HZ) and self.att_received:
                self.ref_yaw = self.euler[2]
                self.stable_count = 0
                self.ref_x = self.pos_ned[0]
                self.ref_y = self.pos_ned[1]

                self.int_x = 0.0
                self.int_y = 0.0
                self.int_z = 0.0

                init_state = np.array([
                    0.0, 0.0, -self.pos_ned[2],
                    self.vel_ned[0], self.vel_ned[1], -self.vel_ned[2],
                    self.euler[0], self.euler[1], self.euler[2],
                    0.0, 0.0, 0.0
                ])
                u_init = np.array([m*g, 0.0, 0.0, 0.0])
                for k in range(N + 1):
                    solver.set(k, 'x', init_state)
                for k in range(N):
                    solver.set(k, 'u', u_init)

                self.nmpc_start_monotonic = time.monotonic()
                self.wind_start_pub.publish(Empty())

                self.phase = 'NMPC'
                self.get_logger().info(f'Takeoff complete at {z_alt:.2f}m -> NMPC')

    def do_nmpc(self, ts):
        if not (self.pos_received and self.att_received):
            return

        t = time.monotonic() - self.nmpc_start_monotonic
        if t > NMPC_END:
            self.phase = 'LAND'
            self.get_logger().info('NMPC 종료 -> 자동 착륙')
            return

        mode_msg = OffboardControlMode()
        mode_msg.position = False
        mode_msg.velocity = False
        mode_msg.acceleration = False
        mode_msg.attitude = True
        mode_msg.body_rate = False
        mode_msg.timestamp = ts
        self.offboard_pub.publish(mode_msg)

        err_x = self.pos_ned[0] - self.ref_x
        err_y = self.pos_ned[1] - self.ref_y
        z_alt = -self.pos_ned[2]
        err_z = z_alt - TAKEOFF_ALT

        if USE_INTEGRAL:
            self.int_x = float(np.clip(self.int_x + err_x * CTRL_DT, -INT_LIM, INT_LIM))
            self.int_y = float(np.clip(self.int_y + err_y * CTRL_DT, -INT_LIM, INT_LIM))
        self.int_z = float(np.clip(self.int_z + err_z * CTRL_DT, -INT_LIM_Z, INT_LIM_Z))

        state = np.array([
            err_x,
            err_y,
            z_alt,
            self.vel_ned[0],
            self.vel_ned[1],
            -self.vel_ned[2],
            self.euler[0],
            self.euler[1],
            self.euler[2],
            self.int_x,
            self.int_y,
            self.int_z
        ])

        ref = np.zeros(nx)
        ref[2] = TAKEOFF_ALT
        ref[8] = self.ref_yaw

        solver.set(0, 'lbx', state)
        solver.set(0, 'ubx', state)

        wind_prev0 = get_wind_preview(t, 0)
        yref_k = np.concatenate([ref, u_hover])
        for k in range(N):
            solver.set(k, 'yref', yref_k)
            wind_k = wind_prev0 if k == 0 else get_wind_preview(t, k)
            solver.set(k, 'p', np.concatenate([wind_k, [self.ref_yaw]]))
        solver.set(N, 'yref', ref)
        solver.set(N, 'p', np.concatenate([get_wind_preview(t, N), [self.ref_yaw]]))

        t0 = time.perf_counter()
        status = solver.solve()
        solve_ms = (time.perf_counter() - t0) * 1000.0
        if status != 0:
            self.get_logger().warn(f'Solver failed: status={status}, using hover')
            u_opt = u_hover
            fallback = 1
        else:
            u_opt = solver.get(0, 'u')
            fallback = 0

        roll_cmd  = float(np.clip(u_opt[1], -ANGLE_LIM_RAD, ANGLE_LIM_RAD))
        pitch_cmd = float(np.clip(u_opt[2], -ANGLE_LIM_RAD, ANGLE_LIM_RAD))

        thrust = float(np.clip(
            (u_opt[0] / (m * g)) * HOVER_THRUST,
            THRUST_MIN, THRUST_MAX
        ))

        yaw_cmd = float((self.ref_yaw + u_opt[3] + np.pi) % (2*np.pi) - np.pi)

        att_msg = VehicleAttitudeSetpoint()
        att_msg.q_d = euler_to_quat(roll_cmd, pitch_cmd, yaw_cmd)
        att_msg.thrust_body = [0.0, 0.0, -thrust]
        att_msg.timestamp = ts
        self.att_pub.publish(att_msg)

        self.log_writer.writerow([
            f"{t:.3f}", f"{get_wind(t)[0]:.3f}", f"{wind_prev0[0]:.3f}",
            *[f"{v:.4f}" for v in state[:6]],
            *[f"{np.degrees(v):.3f}" for v in state[6:9]],
            f"{state[9]:.4f}", f"{state[10]:.4f}", f"{state[11]:.4f}",
            f"{u_opt[0]:.3f}", f"{np.degrees(u_opt[1]):.3f}", f"{np.degrees(u_opt[2]):.3f}", f"{np.degrees(u_opt[3]):.3f}",
            f"{np.degrees(roll_cmd):.3f}", f"{np.degrees(pitch_cmd):.3f}", f"{thrust:.4f}",
            f"{solve_ms:.3f}", status, fallback,
            f"{self.batt_v:.3f}", f"{self.batt_a:.3f}", f"{self.batt_rem:.3f}"])
        if self.counter % CTRL_HZ == 0:
            self.log_file.flush()

        if self.counter % int(0.1 * CTRL_HZ) == 0:
            wnt = get_wind(t)[0]
            print(f"[DEBUG] t={t:5.2f} wnt={wnt:5.1f} | x={state[0]:+.3f} y={state[1]:+.3f} z={state[2]:.3f} | "
                  f"vx={state[3]:+.3f} vy={state[4]:+.3f} | "
                  f"roll={np.degrees(state[6]):+.1f} pitch={np.degrees(state[7]):+.1f} yaw={np.degrees(state[8]):+.1f} | "
                  f"ix={self.int_x:+.2f} iz={self.int_z:+.2f} | thr={thrust:.3f} T={u_opt[0]:5.1f}N | V={self.batt_v:.2f}")

    def set_offboard_mode(self):
        msg = VehicleCommand()
        msg.command = 176;  msg.param1 = 1.0;  msg.param2 = 6.0
        msg.target_system = 1;  msg.target_component = 1
        msg.source_system = 1;  msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def arm(self):
        msg = VehicleCommand()
        msg.command = 400;  msg.param1 = 1.0
        msg.target_system = 1;  msg.target_component = 1
        msg.source_system = 1;  msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def land(self):
        msg = VehicleCommand()
        msg.command = 21
        msg.target_system = 1;  msg.target_component = 1
        msg.source_system = 1;  msg.source_component = 1
        msg.from_external = True
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.cmd_pub.publish(msg)

    def do_land(self, ts):
        if not self.land_sent:
            self.land()
            self.land_sent = True
            self.get_logger().info('NAV_LAND sent - PX4 auto landing')

def main():
    rclpy.init()
    node = NMPCController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nNMPC stopped")
    node.log_file.close()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```
