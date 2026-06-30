"""cmd_vel (ROS Twist) -> ESP32 steer_norm, bicycle-model Ackermann inverse kinematics.

Calibration constants below MUST stay in sync with the ESP32 firmware's
STEER_CENTER / STEER_MIN / STEER_MAX (see firmware header [2] Vehicle and
command configuration). The steering linkage is mechanically asymmetric, so
the servo-degree -> wheel-angle slope is measured separately on each side:

  RIGHT (servo_deg < CENTER): servo_deg=70  -> measured wheel_deg=-15  (right)
  LEFT  (servo_deg > CENTER): servo_deg=150 -> measured wheel_deg=+11  (left)

Sign convention (ROS REP-103, +z up): +wheel_deg = LEFT, matching
+steer_norm = LEFT as verified on the vehicle.
"""

import math

WHEELBASE_M = 0.240

STEER_CENTER_DEG = 110.0
STEER_MIN_DEG    = 5.0
STEER_MAX_DEG    = 175.0

_CAL_RIGHT_SERVO_DEG  = 70.0
_CAL_RIGHT_WHEEL_DEG  = -15.0
WHEEL_DEG_PER_SERVO_DEG_RIGHT = _CAL_RIGHT_WHEEL_DEG / (_CAL_RIGHT_SERVO_DEG - STEER_CENTER_DEG)  # 0.375

_CAL_LEFT_SERVO_DEG   = 150.0
_CAL_LEFT_WHEEL_DEG   = 11.0
WHEEL_DEG_PER_SERVO_DEG_LEFT  = _CAL_LEFT_WHEEL_DEG / (_CAL_LEFT_SERVO_DEG - STEER_CENTER_DEG)    # 0.275

MAX_LEFT_WHEEL_DEG  = (STEER_MAX_DEG - STEER_CENTER_DEG) * WHEEL_DEG_PER_SERVO_DEG_LEFT   # +17.875
MAX_RIGHT_WHEEL_DEG = -23.625   # 기계적 안전 한계 (실측값)

# bicycle model이 의미 없어지는 속도 임계값
MIN_SPEED_FOR_BICYCLE_MPS = 0.05   # (구 1e-3 → 0.05) 이 미만이면 정지 모드로 처리

# 정지 중 angular.z -> steer_norm 직접 매핑 스케일
# angular.z = ANGULAR_MAX (0.70 rad/s) 일 때 steer_norm = 1.0 이 되도록 설정
# safepatrol_ws/custom_teleop/teleop.py의 ANGULAR_MAX_LEFT = 0.70 와 맞춤
# (teleop 회전 체감 속도를 낮추며 1.05 -> 0.70 으로 같이 내림)
STEER_NORM_PER_ANGULAR_Z = 1.0 / 0.70   # ≈ 1.429

# angular.z가 이 값보다 작으면 "직진 의도"로 간주. serial_bridge_node가 Nav2의
# BackUp/DriveOnHeading(항상 angular.z=0으로 순수 후진만 명령) 패턴을 감지해서
# 방금 전진 중 꺾었던 방향과 반대로 후진시키는 로직에도 동일 기준으로 사용됨.
ANGULAR_Z_STRAIGHT_EPS = 1e-3


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wheel_angle_rad_to_norm(wheel_angle_rad: float) -> float:
    """Physical front-wheel angle (rad, ROS convention +left) -> ESP32 steer_norm."""
    wheel_deg = math.degrees(wheel_angle_rad)
    wheel_deg = _clamp(wheel_deg, MAX_RIGHT_WHEEL_DEG, MAX_LEFT_WHEEL_DEG)

    if wheel_deg >= 0.0:
        servo_deg = STEER_CENTER_DEG + wheel_deg / WHEEL_DEG_PER_SERVO_DEG_LEFT
        servo_deg = _clamp(servo_deg, STEER_CENTER_DEG, STEER_MAX_DEG)
        return (servo_deg - STEER_CENTER_DEG) / (STEER_MAX_DEG - STEER_CENTER_DEG)

    servo_deg = STEER_CENTER_DEG + wheel_deg / WHEEL_DEG_PER_SERVO_DEG_RIGHT
    servo_deg = _clamp(servo_deg, STEER_MIN_DEG, STEER_CENTER_DEG)
    return (servo_deg - STEER_CENTER_DEG) / (STEER_CENTER_DEG - STEER_MIN_DEG)


def cmd_vel_to_steer_norm(linear_x_mps: float, angular_z_radps: float,
                           wheelbase_m: float = WHEELBASE_M) -> float:
    """Bicycle-model inverse kinematics: delta = atan2(omega * L, v).

    ── 정지 모드 (|linear_x| < MIN_SPEED_FOR_BICYCLE_MPS) ──────────────────
    Ackermann 차량은 제자리 회전이 불가능하지만, 서보는 선행 조향(pre-steer)이
    가능하다. 이 구간에서는 bicycle model 대신 angular.z 를 steer_norm 으로
    직접 선형 매핑하여 정지 중에도 서보가 즉시 꺾이게 한다.

    ── 주행 모드 (|linear_x| >= MIN_SPEED_FOR_BICYCLE_MPS) ─────────────────
    delta = atan2(omega * L, v) 로 실제 조향각을 구하고 캘리브레이션 기반
    steer_norm 으로 변환한다.
    """
    if abs(linear_x_mps) < MIN_SPEED_FOR_BICYCLE_MPS:
        # 정지 중: angular.z 를 steer_norm 으로 직접 매핑
        # +angular_z → +steer_norm (LEFT) 부호 일치
        steer_norm = angular_z_radps * STEER_NORM_PER_ANGULAR_Z
        return _clamp(steer_norm, -1.0, 1.0)

    # angular.z가 거의 0이면 직진(전진/후진 모두) 의도 -> 중앙 조향.
    # atan2(0, linear_x)는 linear_x<0(후진)일 때 정확히 180도가 나오는 수학적
    # 특이점이 있음 (atan2의 분기 절단, x<0 & y=0). Nav2의 BackUp/DriveOnHeading
    # 복구 동작은 항상 angular.z=0으로 순수 후진만 명령하므로, 이 특이점을 거치면
    # 매번 풀락(최대 좌측)으로 꺾인 채 후진하는 버그가 됨 -> 동일 경로 반복의 원인.
    if abs(angular_z_radps) < ANGULAR_Z_STRAIGHT_EPS:
        return 0.0

    # 주행 중: bicycle model
    wheel_angle_rad = math.atan2(angular_z_radps * wheelbase_m, linear_x_mps)
    return wheel_angle_rad_to_norm(wheel_angle_rad)
