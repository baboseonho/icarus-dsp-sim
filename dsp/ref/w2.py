"""2회차 기준 구현: 드론 칩의 제어기 전체 (Onboard).

위치 PID가 원하는 가속도를 정하고, 기울기 제한을 거쳐 추력과 목표 자세로 바꾼 뒤,
자세 제어기가 토크를 낸다. 3회차부터 모든 드론의 칩이 이 Onboard를 돌린다.
Week-2 reference: the whole on-chip controller that every drone runs from week 3 on.
"""
import numpy as np


from . import w1 as W1
from ..onboard import AttitudeController
PID = W1.PID
G = W1.G


class PositionController:
    """위치 오차 → 목표 가속도 [m/s^2], 3축.

    Position error → desired acceleration [m/s^2] on all three axes.
    """

    def __init__(self, kp=6.0, kd=4.0, ki=2.0, i_limit=0.4, i_band=0.3):
        self.pid = PID(kp, ki, 0.0, i_limit, i_band)   # 위치 오차에 대한 P + I
        self.kd = kd                                    # D 는 속도 오차에 곱한다
        # D를 PID 안에서 위치 오차의 미분으로 하지 않는 이유: 목표가 갑자기 바뀌면 미분이 튄다.

    def reset(self):
        self.pid.reset()

    def acceleration(self, st, sp, dt):
        """st는 상태 {p, v, ...}, sp는 목표 {p, v, a, yaw}. 벡터는 모두 numpy (3,).

        st is the state {p, v, ...}; sp is the setpoint {p, v, a, yaw}. Vectors are numpy (3,).
        """
        # a = PID(p_sp − p) + kd·(v_sp − v) + a_sp. 마지막 항은 궤적이 미리 알려 주는 가속도(앞먹임)예요.
        # a = PID(p_sp − p) + kd·(v_sp − v) + a_sp. The last term is the trajectory's feed-forward acceleration.
        e_p = sp["p"] - st["p"]
        e_v = sp["v"] - st["v"]
        return self.pid.update(e_p, dt) + self.kd * e_v + sp["a"]


def limit_tilt(acc, max_tilt):
    """기울기가 max_tilt [rad]를 넘지 않도록 수평 가속도를 줄인다.

    기울기 θ에서 낼 수 있는 수평 가속도는 (a_z + g)·tan θ 까지다.

    Shrinks the horizontal acceleration so the tilt stays below max_tilt [rad].
    At tilt θ the horizontal acceleration can be at most (a_z + g)·tan θ.
    """
    acc = np.array(acc, float)
    # |a_xy| 가 (a_z + g)·tan(max_tilt) 를 넘으면 방향은 두고 크기만 줄여요. a_z 는 그대로 두고,
    # a_z + g 는 0.1g 보다 작아지지 않게 해요.
    # If |a_xy| exceeds (a_z + g)·tan(max_tilt), keep its direction and shrink its size.
    # Leave a_z alone, and do not let a_z + g drop below 0.1g.
    a_up = max(acc[2] + G, 0.1 * G)          # 급히 내려갈 때도 추력이 0 이 되지 않게
    h_max = a_up * np.tan(max_tilt)
    h = np.hypot(acc[0], acc[1])
    if h > h_max:
        acc[:2] *= h_max / h
    return acc


def acc_to_thrust_attitude(acc, yaw, mass):
    """목표 가속도 → (총추력 [N], [roll, pitch, yaw] [rad]).

    필요한 힘은 f = m·(a + g·ẑ)이고, 기체의 z축(추력 방향)을 f 쪽으로 돌린다.
    yaw만큼 돌린 좌표계에서 pitch = atan2(f_x', f_z), roll = atan2(−f_y', √(f_x'² + f_z²)),
    총추력 T = |f|.

    Desired acceleration → (thrust [N], [roll, pitch, yaw] [rad]). The needed force is
    f = m(a + g ẑ); the body z-axis (thrust direction) is turned toward f. In the yaw-rotated
    frame pitch = atan2(f_x', f_z), roll = atan2(−f_y', √(f_x'² + f_z²)) and T = |f|.
    """
    # f 를 구하고, −yaw 만큼 돌려 기체가 바라보는 방향 기준으로 바꾼 뒤 roll, pitch, thrust 를 계산해요.
    # Compute f, rotate it by −yaw into the heading frame, then compute roll, pitch and thrust.
    f = mass * (np.asarray(acc, float) + np.array([0.0, 0.0, G]))
    c, s = np.cos(yaw), np.sin(yaw)
    fx = c * f[0] + s * f[1]
    fy = -s * f[0] + c * f[1]
    pitch = np.arctan2(fx, f[2])
    roll = np.arctan2(-fy, np.hypot(fx, f[2]))
    thrust = np.linalg.norm(f)
    return thrust, np.array([roll, pitch, yaw])


class WaypointFollower:
    """웨이포인트를 차례로 돈다. update(p)는 지금 목표를 돌려주고, 다 돌면 마지막 점을 계속 준다.

    Visits waypoints in order. update(p) returns the current target, and keeps returning the
    last point once all of them are done.
    """

    def __init__(self, waypoints, radius=0.15):
        self.wps = np.asarray(waypoints, float)
        self.radius = radius
        self.i = 0                    # 지금 향하는 웨이포인트 번호

    @property
    def done(self):
        return self.i >= len(self.wps)

    def update(self, p):
        # 지금 목표까지의 거리가 radius 보다 작으면 다음 웨이포인트로 넘어가요.
        # When the current target is closer than `radius`, move on to the next waypoint.
        if not self.done and np.linalg.norm(np.asarray(p) - self.wps[self.i]) < self.radius:
            self.i += 1
        return self.wps[min(self.i, len(self.wps) - 1)]


# 자세 제어기(AttitudeController)는 미리 짜 둔 부품이라 dsp/onboard.py에 있다.
# The attitude controller is a provided part and lives in dsp/onboard.py.

class Onboard:
    """드론 칩에서 도는 제어기 전체.

    dsp.onboard.Chip이 두 메서드를 부른다.
      position_update(st, sp, dt)   100 Hz, (총추력, 목표 자세)를 돌려준다
      attitude_update(st, att_d, dt) 500 Hz, 토크를 돌려준다

    The whole on-chip controller. dsp.onboard.Chip calls position_update at 100 Hz
    (returns thrust and attitude setpoint) and attitude_update at 500 Hz (returns torque).
    """

    def __init__(self, mass, inertia, max_tilt=np.radians(30), **pos_gains):
        self.mass = mass
        self.max_tilt = max_tilt
        self.pos = PositionController(**pos_gains)
        self.att = AttitudeController(inertia)

    def reset(self):
        self.pos.reset(); self.att.reset()

    def position_update(self, st, sp, dt):
        acc = self.pos.acceleration(st, sp, dt)
        acc = limit_tilt(acc, self.max_tilt)
        return acc_to_thrust_attitude(acc, sp["yaw"], self.mass)

    def attitude_update(self, st, att_d, dt):
        return self.att.update(st, att_d, dt)


# ---------------------------------------------------------------------------
# 심화: 상태 추정
#
# 지금까지 칩은 엔진의 참값을 받았다. 실제 칩이 가진 것은 빠르지만 조금씩 틀어지는 IMU(가속도계)와
# 정확하지만 느리고 잡음이 섞인 천장 카메라뿐이다. 둘을 섞어 고도를 추정하는 1차원 칼만 필터를 만든다.
#   ⑤ predict: IMU 가속도로 다음 상태 예측   ⑥ 칼만 이득   ⑦ 카메라 고도로 보정
#
# Advanced: state estimation. A real chip only has a drifting IMU and a slow, noisy camera.
# Build a 1-D Kalman filter that fuses them: ⑤ predict, ⑥ Kalman gain, ⑦ correction.
# ---------------------------------------------------------------------------
class AltitudeKF:
    """고도 칼만 필터. 상태 x = [고도 z, 수직 속도 vz], 불확실성은 공분산 P (2×2).

    Altitude Kalman filter with state x = [z, vz] and covariance P (2x2).
    """

    def __init__(self, z0=0.0, accel_noise=0.2, cam_noise=0.005):
        self.x = np.array([z0, 0.0])
        self.P = np.diag([1e-3, 1e-2])
        self.q = accel_noise ** 2        # 가속도계 잡음의 분산 [(m/s^2)^2]
        self.r = cam_noise ** 2          # 카메라 잡음의 분산 [m^2]

    @property
    def z(self):
        return float(self.x[0])

    @property
    def vz(self):
        return float(self.x[1])

    def predict(self, a, dt):
        """IMU가 준 수직 가속도 a [m/s^2](중력은 이미 뺀 값)로 dt초 뒤를 예측한다.

        Predict dt seconds ahead with the IMU's vertical acceleration a (gravity already removed).
        """
        F = np.array([[1.0, dt],
                      [0.0, 1.0]])
        B = np.array([0.5 * dt * dt, dt])
        # 상태: x ← F·x + B·a.  불확실성: P ← F·P·Fᵀ + q·B·Bᵀ (가속도 잡음이 B를 거쳐 들어와요)
        # State: x <- F x + B a.  Covariance: P <- F P F^T + q B B^T (accel noise enters through B)
        self.x = F @ self.x + B * a
        self.P = F @ self.P @ F.T + self.q * np.outer(B, B)

    def update(self, z_meas):
        """카메라가 잰 고도 z_meas [m]로 상태를 보정한다. 카메라는 고도만 재므로 H = [1, 0].

        Correct the state with the camera altitude z_meas. The camera measures z only, so H = [1, 0].
        """
        H = np.array([1.0, 0.0])
        # 칼만 이득 K = P·Hᵀ / (H·P·Hᵀ + r).  K는 길이 2인 벡터예요.
        # Kalman gain K = P H^T / (H P H^T + r); K is a length-2 vector.
        S = H @ self.P @ H + self.r
        K = self.P @ H / S

        # 보정: x ← x + K·(z_meas − H·x),  P ← (I − K·H)·P
        # Correction: x <- x + K (z_meas - H x),  P <- (I - K H) P
        self.x = self.x + K * (z_meas - H @ self.x)
        self.P = (np.eye(2) - np.outer(K, H)) @ self.P
