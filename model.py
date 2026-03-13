from __future__ import annotations

from dataclasses import dataclass, field
import math


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _approach(value: float, target: float, delta: float) -> float:
    if value < target:
        return min(value + delta, target)
    return max(value - delta, target)


@dataclass
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __add__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other: "Vec3") -> "Vec3":
        return Vec3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar: float) -> "Vec3":
        return Vec3(self.x * scalar, self.y * scalar, self.z * scalar)

    def length(self) -> float:
        return math.sqrt(self.x ** 2 + self.y ** 2 + self.z ** 2)

    def normalized(self) -> "Vec3":
        length = self.length()
        if length < 1e-9:
            return Vec3(0.0, 0.0, 0.0)
        return Vec3(self.x / length, self.y / length, self.z / length)
    
Direction = Vec3

@dataclass
class Pose:
    position: Vec3 = field(default_factory=Vec3)
    yaw: float = 0.0


@dataclass
class Drone:
    pose: Pose = field(default_factory=lambda: Pose(position=Vec3(0.0, 0.0, 10.0)))

    def update(self, dt: float) -> None:
        _ = dt


@dataclass
class ObservedObject:
    pose: Pose = field(default_factory=lambda: Pose(position=Vec3(20.0, 0.0, 0.0)))
    _time: float = 0.0

    def update(self, dt: float) -> None:
        self._time += dt
        radius = 20.0
        omega = 0.3
        self.pose.position.x = radius * math.cos(self._time * omega)
        self.pose.position.y = radius * math.sin(self._time * omega)
        self.pose.position.z = 0.0

@dataclass
class VCam:
    is_active: bool = False
    mode: str = "idle"
    aim_direction_cmd: Vec3 = field(default_factory=lambda: Vec3(1.0, 0.0, 0.0))

    # High-level camera state
    gimbal_mode: int = 0           # 0 lock, 1 follow, 2 fpv
    is_recording: bool = False
    hdr_on: bool = False
    zoom_value: float = 1.0
    zoom_max_value: float = 30.0
    focus_value: int = 0
    auto_focus_enabled: bool = False

    # Current attitude
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0

    # Current angular rates
    yaw_rate_deg_s: float = 0.0
    pitch_rate_deg_s: float = 0.0
    roll_rate_deg_s: float = 0.0

    # Commanded targets
    yaw_rate_target_deg_s: float = 0.0
    pitch_rate_target_deg_s: float = 0.0
    yaw_target_deg: float | None = None
    pitch_target_deg: float | None = None

    # idle | rate | angle
    control_mode: str = "idle"

    # Mechanical limits for ZR10
    yaw_min: float = -135.0
    yaw_max: float = 135.0
    pitch_min: float = -90.0
    pitch_max: float = 25.0

    # Dynamics
    max_yaw_rate_deg_s: float = 120.0
    max_pitch_rate_deg_s: float = 90.0
    max_yaw_accel_deg_s2: float = 300.0
    max_pitch_accel_deg_s2: float = 220.0
    kp_yaw: float = 4.0
    kp_pitch: float = 4.0
    angle_deadband_deg: float = 0.1

    # Config/state responses
    gimbal_mounting_dir: int = 1   # 1 normal, 2 upside down
    video_output_mode: int = 0     # 0 HDMI on/CVBS off; 1 HDMI off/CVBS on
    image_mode: int = 3            # docs: single image main zoom sub thermal
    pseudo_color: int = 0
    raw_thermal_mode: int = 0
    thermal_gain: int = 1
    thermal_calibration_on: bool = True

    thermal_distance_m: float = 10.0
    thermal_emissivity_pct: float = 95.0
    thermal_humidity_pct: float = 50.0
    thermal_ta_c: float = 20.0
    thermal_tu_c: float = 20.0

    # Laser
    laser_state: bool = False
    laser_range_m: float = 12.3
    laser_lon_degE7: int = int(37.6173 * 1e7)
    laser_lat_degE7: int = int(55.7558 * 1e7)

    # Firmware / hardware / codec
    code_board_ver_raw: int = 0x6E030203
    gimbal_firmware_ver_raw: int = 0x6E030203
    zoom_firmware_ver_raw: int = 0x6E030203
    hardware_id_ascii: str = "6B0000000000"

    recording_stream_codec: int = 1   # 1 H264, 2 H265
    main_stream_codec: int = 1
    sub_stream_codec: int = 1
    recording_stream_resolution: tuple[int, int] = (1920, 1080)
    main_stream_resolution: tuple[int, int] = (1920, 1080)
    sub_stream_resolution: tuple[int, int] = (1280, 720)
    recording_stream_bitrate_kbps: int = 4000
    main_stream_bitrate_kbps: int = 4000
    sub_stream_bitrate_kbps: int = 2000
    recording_stream_fps: int = 30
    main_stream_fps: int = 30
    sub_stream_fps: int = 30

    # FC data received by gimbal
    fc_roll_rad: float = 0.0
    fc_pitch_rad: float = 0.0
    fc_yaw_rad: float = 0.0
    fc_rollspeed_rad_s: float = 0.0
    fc_pitchspeed_rad_s: float = 0.0
    fc_yawspeed_rad_s: float = 0.0

    fc_time_boot_ms: int = 0
    fc_lat_degE7: int = 0
    fc_lon_degE7: int = 0
    fc_alt_cm: int = 0
    fc_alt_ellipsoid_cm: int = 0
    fc_vn_m_s: float = 0.0
    fc_ve_m_s: float = 0.0
    fc_vd_m_s: float = 0.0

    # Requests from gimbal to FC
    fc_stream_data_type: int = 0
    fc_stream_freq_code: int = 0

    # Time / service flags
    utc_timestamp_us: int = 0
    format_success: bool = True

    # Temperature measurement state
    temp_point_x: int = 320
    temp_point_y: int = 256
    temp_point_c: float = 36.5
    temp_box: tuple[int, int, int, int] = (100, 100, 200, 200)
    temp_box_max_c: float = 40.25
    temp_box_min_c: float = 22.75
    temp_full_max_c: float = 41.0
    temp_full_min_c: float = 18.5

    def start(self) -> None:
        self.is_active = True

    def stop(self) -> None:
        self.is_active = False
        self.control_mode = "idle"
        self.yaw_rate_target_deg_s = 0.0
        self.pitch_rate_target_deg_s = 0.0

    def set_mode(self, mode: str) -> None:
        self.mode = mode

    def set_aim_direction(self, direction: Vec3) -> None:
        self.aim_direction_cmd = direction.normalized()

    def set_gimbal_mode(self, mode: int) -> None:
        if mode in (0, 1, 2):
            self.gimbal_mode = mode

    def set_rates_from_cmd(self, yaw_cmd: int, pitch_cmd: int) -> None:
        yaw_cmd = max(-100, min(100, yaw_cmd))
        pitch_cmd = max(-100, min(100, pitch_cmd))
        self.control_mode = "rate"
        self.yaw_target_deg = None
        self.pitch_target_deg = None
        self.yaw_rate_target_deg_s = (yaw_cmd / 100.0) * self.max_yaw_rate_deg_s
        self.pitch_rate_target_deg_s = (pitch_cmd / 100.0) * self.max_pitch_rate_deg_s

    def set_angles(self, yaw_deg: float, pitch_deg: float) -> None:
        self.control_mode = "angle"
        self.yaw_target_deg = max(self.yaw_min, min(self.yaw_max, yaw_deg))
        self.pitch_target_deg = max(self.pitch_min, min(self.pitch_max, pitch_deg))

    def center(self) -> None:
        self.set_angles(0.0, 0.0)

    def set_zoom_absolute(self, value: float) -> None:
        self.zoom_value = max(1.0, min(self.zoom_max_value, round(value, 1)))

    def step_zoom(self, direction: int) -> None:
        if direction > 0:
            self.set_zoom_absolute(self.zoom_value + 0.1)
        elif direction < 0:
            self.set_zoom_absolute(self.zoom_value - 0.1)

    def set_focus_step(self, direction: int) -> None:
        if direction > 0:
            self.focus_value += 1
        elif direction < 0:
            self.focus_value -= 1

    def update(self, dt: float) -> None:
        if not self.is_active:
            self.yaw_rate_target_deg_s = 0.0
            self.pitch_rate_target_deg_s = 0.0

        if self.control_mode == "angle":
            self._update_angle_targets()

        self.yaw_rate_deg_s = _approach(
            self.yaw_rate_deg_s,
            self.yaw_rate_target_deg_s,
            self.max_yaw_accel_deg_s2 * dt,
        )
        self.pitch_rate_deg_s = _approach(
            self.pitch_rate_deg_s,
            self.pitch_rate_target_deg_s,
            self.max_pitch_accel_deg_s2 * dt,
        )

        self.yaw_deg += self.yaw_rate_deg_s * dt
        self.pitch_deg += self.pitch_rate_deg_s * dt

        self._apply_limits()

    def _update_angle_targets(self) -> None:
        if self.yaw_target_deg is None or self.pitch_target_deg is None:
            self.yaw_rate_target_deg_s = 0.0
            self.pitch_rate_target_deg_s = 0.0
            return

        yaw_error = self.yaw_target_deg - self.yaw_deg
        pitch_error = self.pitch_target_deg - self.pitch_deg

        if abs(yaw_error) <= self.angle_deadband_deg:
            self.yaw_rate_target_deg_s = 0.0
        else:
            self.yaw_rate_target_deg_s = max(
                -self.max_yaw_rate_deg_s,
                min(self.max_yaw_rate_deg_s, self.kp_yaw * yaw_error),
            )

        if abs(pitch_error) <= self.angle_deadband_deg:
            self.pitch_rate_target_deg_s = 0.0
        else:
            self.pitch_rate_target_deg_s = max(
                -self.max_pitch_rate_deg_s,
                min(self.max_pitch_rate_deg_s, self.kp_pitch * pitch_error),
            )

    def _apply_limits(self) -> None:
        if self.yaw_deg < self.yaw_min:
            self.yaw_deg = self.yaw_min
            if self.yaw_rate_deg_s < 0.0:
                self.yaw_rate_deg_s = 0.0

        if self.yaw_deg > self.yaw_max:
            self.yaw_deg = self.yaw_max
            if self.yaw_rate_deg_s > 0.0:
                self.yaw_rate_deg_s = 0.0

        if self.pitch_deg < self.pitch_min:
            self.pitch_deg = self.pitch_min
            if self.pitch_rate_deg_s < 0.0:
                self.pitch_rate_deg_s = 0.0

        if self.pitch_deg > self.pitch_max:
            self.pitch_deg = self.pitch_max
            if self.pitch_rate_deg_s > 0.0:
                self.pitch_rate_deg_s = 0.0

    def debug_state(self) -> str:
        return (
            f"VCam(active={self.is_active}, mode={self.control_mode}, "
            f"yaw={self.yaw_deg:.2f}, pitch={self.pitch_deg:.2f}, "
            f"yaw_rate={self.yaw_rate_deg_s:.2f}, pitch_rate={self.pitch_rate_deg_s:.2f}, "
            f"zoom={self.zoom_value:.1f}, record={self.is_recording}, "
            f"gmode={self.gimbal_mode})"
        )


def _approach(value: float, target: float, delta: float) -> float:
    if value < target:
        return min(value + delta, target)
    return max(value - delta, target)