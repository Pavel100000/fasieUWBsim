from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Optional

from model import VCam
from siyi_protocol import SiyiPacket


@dataclass
class TelemetryConfig:
    enabled: bool = False
    data_type: int = 0
    freq_hz: float = 0.0


class SiyiCameraAdapter:
    _FREQ_MAP = {
        0: 0.0,
        1: 2.0,
        2: 4.0,
        3: 5.0,
        4: 10.0,
        5: 20.0,
        6: 50.0,
        7: 100.0,
    }

    def __init__(self, vcam: VCam) -> None:
        self.vcam = vcam
        self.telemetry = TelemetryConfig()

    def handle_packet(self, packet: SiyiPacket) -> Optional[bytes]:
        cmd_id = packet.cmd_id
        data = packet.data

        # 0x00 - TCP heartbeat: no ack, ignore for UDP simulator
        if cmd_id == 0x00:
            return None

        # 0x01 - Request firmware version
        if cmd_id == 0x01:
            payload = struct.pack(
                "<III",
                self.vcam.code_board_ver_raw,
                self.vcam.gimbal_firmware_ver_raw,
                self.vcam.zoom_firmware_ver_raw,
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x02 - Request hardware ID
        if cmd_id == 0x02:
            raw = self.vcam.hardware_id_ascii.encode("ascii", errors="ignore")[:12]
            raw = raw.ljust(12, b"\x00")
            return self._ack(packet.seq, cmd_id, raw)

        # 0x04 - Auto focus
        if cmd_id == 0x04:
            if len(data) != 5:
                return self._ack_fail(packet.seq, cmd_id)
            auto_focus, touch_x, touch_y = struct.unpack("<BHH", data)
            self.vcam.auto_focus_enabled = bool(auto_focus)
            self.vcam.temp_point_x = touch_x
            self.vcam.temp_point_y = touch_y
            return self._ack_status(packet.seq, cmd_id, 1)

        # 0x05 - Manual Zoom and Auto Focus
        if cmd_id == 0x05:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (zoom_cmd,) = struct.unpack("<b", data)
            self.vcam.step_zoom(zoom_cmd)
            zoom_multiple = int(round(self.vcam.zoom_value * 10.0))
            return self._ack(packet.seq, cmd_id, struct.pack("<H", zoom_multiple))

        # 0x06 - Manual Focus
        if cmd_id == 0x06:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (focus_cmd,) = struct.unpack("<b", data)
            self.vcam.set_focus_step(focus_cmd)
            return self._ack_status(packet.seq, cmd_id, 1)

        # 0x07 - Gimbal Rotation
        if cmd_id == 0x07:
            if len(data) != 2:
                return self._ack_fail(packet.seq, cmd_id)
            turn_yaw, turn_pitch = struct.unpack("<bb", data)
            self.vcam.start()
            self.vcam.set_rates_from_cmd(turn_yaw, turn_pitch)
            return self._ack_status(packet.seq, cmd_id, 1)

        # 0x08 - Center
        if cmd_id == 0x08:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (center_pos,) = struct.unpack("<B", data)
            if center_pos == 1:
                self.vcam.start()
                self.vcam.center()
                return self._ack_status(packet.seq, cmd_id, 1)
            return self._ack_status(packet.seq, cmd_id, 0)

        # 0x0A - Request Gimbal Configuration Information
        if cmd_id == 0x0A:
            payload = struct.pack(
                "<BBBBBBB",
                0,                                  # reserved
                1 if self.vcam.hdr_on else 0,      # hdr_sta
                0,                                  # reserved
                1 if self.vcam.is_recording else 0, # record_sta
                self.vcam.gimbal_mode,              # gimbal_motion_mode
                self.vcam.gimbal_mounting_dir,      # mounting dir
                self.vcam.video_output_mode,        # hdmi/cvbs
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x0B - Function Feedback Information
        if cmd_id == 0x0B:
            # For simulator: success
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 0))

        # 0x0C - Photo and Record (no ack)
        if cmd_id == 0x0C:
            if len(data) != 1:
                return None
            (func_type,) = struct.unpack("<B", data)

            if func_type == 0:
                pass
            elif func_type == 1:
                self.vcam.hdr_on = not self.vcam.hdr_on
            elif func_type == 2:
                self.vcam.is_recording = not self.vcam.is_recording
            elif func_type == 3:
                self.vcam.set_gimbal_mode(0)
            elif func_type == 4:
                self.vcam.set_gimbal_mode(1)
            elif func_type == 5:
                self.vcam.set_gimbal_mode(2)
            elif func_type == 6:
                self.vcam.video_output_mode = 0
            elif func_type == 7:
                self.vcam.video_output_mode = 1
            elif func_type == 8:
                self.vcam.video_output_mode = 0
            return None

        # 0x0D - Request Gimbal Attitude
        if cmd_id == 0x0D:
            return self._ack(packet.seq, cmd_id, self.build_attitude_payload())

        # 0x0E - Send Control Angle to Gimbal
        if cmd_id == 0x0E:
            if len(data) != 4:
                return self._ack_fail(packet.seq, cmd_id)
            yaw_raw, pitch_raw = struct.unpack("<hh", data)
            self.vcam.start()
            self.vcam.set_angles(yaw_raw / 10.0, pitch_raw / 10.0)
            payload = struct.pack(
                "<hhh",
                int(round(self.vcam.yaw_deg * 10.0)),
                int(round(self.vcam.pitch_deg * 10.0)),
                int(round(self.vcam.roll_deg * 10.0)),
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x0F - Absolute Zoom and Auto Focus
        if cmd_id == 0x0F:
            if len(data) != 2:
                return self._ack_fail(packet.seq, cmd_id)
            zoom_int, zoom_float = struct.unpack("<BB", data)
            self.vcam.set_zoom_absolute(zoom_int + zoom_float / 10.0)
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 1))

        # 0x10 - Request Gimbal Camera Image Type
        if cmd_id == 0x10:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.image_mode))

        # 0x11 - Send Image Type to Gimbal Camera
        if cmd_id == 0x11:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (vdisp_mode,) = struct.unpack("<B", data)
            self.vcam.image_mode = vdisp_mode
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.image_mode))

        # 0x12 - Request the Temperature of a Point
        if cmd_id == 0x12:
            if len(data) != 5:
                return self._ack_fail(packet.seq, cmd_id)
            x, y, get_temp_flag = struct.unpack("<HHB", data)
            self.vcam.temp_point_x = x
            self.vcam.temp_point_y = y
            temp = int(round(self.vcam.temp_point_c * 100.0))
            payload = struct.pack("<HHH", temp, x, y)
            return self._ack(packet.seq, cmd_id, payload)

        # 0x13 - Request Max/Min Temperature in a Selected Box
        if cmd_id == 0x13:
            if len(data) != 9:
                return self._ack_fail(packet.seq, cmd_id)
            startx, starty, endx, endy, get_temp_flag = struct.unpack("<HHHHB", data)
            self.vcam.temp_box = (startx, starty, endx, endy)

            max_t = int(round(self.vcam.temp_box_max_c * 100.0))
            min_t = int(round(self.vcam.temp_box_min_c * 100.0))

            payload = struct.pack(
                "<HHHHHHHHHH",
                startx,
                starty,
                endx,
                endy,
                max_t,
                min_t,
                endx,
                starty,
                startx,
                endy,
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x14 - Request Max/Min Temperature in the Full Image
        if cmd_id == 0x14:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            max_t = int(round(self.vcam.temp_full_max_c * 100.0))
            min_t = int(round(self.vcam.temp_full_min_c * 100.0))
            payload = struct.pack(
                "<HHHHHH",
                max_t,
                min_t,
                320, 120,
                100, 400,
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x15 - Request Range Value from Laser Rangefinder
        if cmd_id == 0x15:
            range_dm = max(50, int(round(self.vcam.laser_range_m * 10.0)))
            return self._ack(packet.seq, cmd_id, struct.pack("<H", range_dm))

        # 0x16 - Request the Max Zoom Value in Present
        if cmd_id == 0x16:
            zoom_max_int = int(self.vcam.zoom_max_value)
            zoom_max_float = int(round((self.vcam.zoom_max_value - zoom_max_int) * 10.0))
            return self._ack(packet.seq, cmd_id, struct.pack("<BB", zoom_max_int, zoom_max_float))

        # 0x17 - Request Laser Target Lat/Lon
        if cmd_id == 0x17:
            payload = struct.pack("<ii", self.vcam.laser_lon_degE7, self.vcam.laser_lat_degE7)
            return self._ack(packet.seq, cmd_id, payload)

        # 0x18 - Acquire the Zoom Value in Present
        if cmd_id == 0x18:
            zoom_int = int(self.vcam.zoom_value)
            zoom_float = max(0, min(9, int(round((self.vcam.zoom_value - zoom_int) * 10.0))))
            return self._ack(packet.seq, cmd_id, struct.pack("<BB", zoom_int, zoom_float))

        # 0x19 - Request Present Working Mode
        if cmd_id == 0x19:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.gimbal_mode))

        # 0x1A - Request the Thermal Color Palette
        if cmd_id == 0x1A:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.pseudo_color))

        # 0x1B - Send a Thermal Color to Gimbal Camera
        if cmd_id == 0x1B:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (pseudo_color,) = struct.unpack("<B", data)
            self.vcam.pseudo_color = pseudo_color
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.pseudo_color))

        # 0x20 - Request Gimbal Camera Codec Specs
        if cmd_id == 0x20:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (stream_type,) = struct.unpack("<B", data)
            codec, (res_l, res_h), bitrate, fps = self._get_stream_spec(stream_type)
            payload = struct.pack("<BBHHHB", stream_type, codec, res_l, res_h, bitrate, fps)
            return self._ack(packet.seq, cmd_id, payload)

        # 0x21 - Send Codec Specs to Gimbal Camera
        if cmd_id == 0x21:
            if len(data) != 9:
                return self._ack_fail(packet.seq, cmd_id)
            stream_type, codec, res_l, res_h, bitrate, reserve = struct.unpack("<BBHHHB", data)
            self._set_stream_spec(stream_type, codec, res_l, res_h, bitrate)
            payload = struct.pack("<BB", stream_type, 1)
            return self._ack(packet.seq, cmd_id, payload)

        # 0x22 - Send Flight Controller Attitude Data to Gimbal UART Port
        if cmd_id == 0x22:
            if len(data) != 24:
                return None
            (
                self.vcam.fc_roll_rad,
                self.vcam.fc_pitch_rad,
                self.vcam.fc_yaw_rad,
                self.vcam.fc_rollspeed_rad_s,
                self.vcam.fc_pitchspeed_rad_s,
                self.vcam.fc_yawspeed_rad_s,
            ) = struct.unpack("<ffffff", data)
            return None

        # 0x24 - Request the Flight Controller to Send Data Stream to Gimbal
        if cmd_id == 0x24:
            if len(data) != 2:
                return self._ack_fail(packet.seq, cmd_id)
            data_type, data_freq = struct.unpack("<BB", data)
            self.vcam.fc_stream_data_type = data_type
            self.vcam.fc_stream_freq_code = data_freq
            return self._ack(packet.seq, cmd_id, struct.pack("<B", data_type))

        # 0x25 - Request the Gimbal to Send Data Stream
        if cmd_id == 0x25:
            if len(data) != 2:
                return self._ack_fail(packet.seq, cmd_id)
            data_type, data_freq = struct.unpack("<BB", data)
            freq_hz = self._FREQ_MAP.get(data_freq, 0.0)

            if data_type == 1:
                self.telemetry.data_type = 1
                self.telemetry.freq_hz = freq_hz
                self.telemetry.enabled = freq_hz > 0.0
            else:
                self.telemetry.data_type = data_type
                self.telemetry.freq_hz = 0.0
                self.telemetry.enabled = False

            return self._ack(packet.seq, cmd_id, struct.pack("<B", data_type))

        # 0x30 - Set UTC Time
        if cmd_id == 0x30:
            if len(data) != 8:
                return self._ack(packet.seq, cmd_id, struct.pack("<b", 0))
            (timestamp_us,) = struct.unpack("<Q", data)
            self.vcam.utc_timestamp_us = timestamp_us
            return self._ack(packet.seq, cmd_id, struct.pack("<b", 1))

        # 0x31 - Request Laser Rangefinder Status
        if cmd_id == 0x31:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 1 if self.vcam.laser_state else 0))

        # 0x32 - Send Laser Rangefinder Status to Gimbal
        if cmd_id == 0x32:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (laser_state,) = struct.unpack("<B", data)
            self.vcam.laser_state = bool(laser_state)
            return self._ack_status(packet.seq, cmd_id, 1)

        # 0x34 - Send Thermal RAW Data Command to Gimbal
        if cmd_id == 0x34:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (mode,) = struct.unpack("<B", data)
            self.vcam.raw_thermal_mode = mode
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.raw_thermal_mode))

        # 0x35 - Request Temperature from Thermal Imaging Camera Once
        if cmd_id == 0x35:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 1))

        # 0x37 - Request Thermal Gain
        if cmd_id == 0x37:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.thermal_gain))

        # 0x38 - Send Thermal Gain to Gimbal
        if cmd_id == 0x38:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (gain,) = struct.unpack("<B", data)
            self.vcam.thermal_gain = gain
            return self._ack(packet.seq, cmd_id, struct.pack("<B", self.vcam.thermal_gain))

        # 0x39 - Request Thermal Calibration
        if cmd_id == 0x39:
            env_correct = 0 if self.vcam.thermal_calibration_on else 1
            return self._ack(packet.seq, cmd_id, struct.pack("<B", env_correct))

        # 0x3A - Send Thermal Calibration to Gimbal
        if cmd_id == 0x3A:
            if len(data) != 1:
                return self._ack_fail(packet.seq, cmd_id)
            (env_correct,) = struct.unpack("<B", data)
            self.vcam.thermal_calibration_on = (env_correct == 0)
            return self._ack(packet.seq, cmd_id, struct.pack("<B", env_correct))

        # 0x3B - Request Thermal Calibration Parameters
        if cmd_id == 0x3B:
            payload = struct.pack(
                "<HHHHH",
                int(round(self.vcam.thermal_distance_m * 100.0)),
                int(round(self.vcam.thermal_emissivity_pct * 100.0)),
                int(round(self.vcam.thermal_humidity_pct * 100.0)),
                int(round(self.vcam.thermal_ta_c * 100.0)),
                int(round(self.vcam.thermal_tu_c * 100.0)),
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x3C - Send Thermal Calibration Parameters
        if cmd_id == 0x3C:
            if len(data) != 10:
                return self._ack_fail(packet.seq, cmd_id)
            dist, ems, hum, ta, tu = struct.unpack("<HHHHH", data)
            self.vcam.thermal_distance_m = dist / 100.0
            self.vcam.thermal_emissivity_pct = ems / 100.0
            self.vcam.thermal_humidity_pct = hum / 100.0
            self.vcam.thermal_ta_c = ta / 100.0
            self.vcam.thermal_tu_c = tu / 100.0
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 1))

        # 0x3E - Send Flight Controller GPS Data to Gimbal
        if cmd_id == 0x3E:
            if len(data) != 36:
                return None
            (
                self.vcam.fc_time_boot_ms,
                self.vcam.fc_lat_degE7,
                self.vcam.fc_lon_degE7,
                self.vcam.fc_alt_cm,
                self.vcam.fc_alt_ellipsoid_cm,
                self.vcam.fc_vn_m_s,
                self.vcam.fc_ve_m_s,
                self.vcam.fc_vd_m_s,
            ) = struct.unpack("<IIIIIfff", data)
            return None

        # 0x41 - Single Axis Control
        if cmd_id == 0x41:
            if len(data) != 3:
                return self._ack_fail(packet.seq, cmd_id)
            angle_raw, axis_flag = struct.unpack("<hB", data)
            angle_deg = angle_raw / 10.0

            if axis_flag == 0:
                self.vcam.set_angles(angle_deg, self.vcam.pitch_target_deg if self.vcam.pitch_target_deg is not None else self.vcam.pitch_deg)
            elif axis_flag == 1:
                self.vcam.set_angles(self.vcam.yaw_target_deg if self.vcam.yaw_target_deg is not None else self.vcam.yaw_deg, angle_deg)
            else:
                return self._ack_fail(packet.seq, cmd_id)

            payload = struct.pack(
                "<hhh",
                int(round(self.vcam.yaw_deg * 10.0)),
                int(round(self.vcam.pitch_deg * 10.0)),
                int(round(self.vcam.roll_deg * 10.0)),
            )
            return self._ack(packet.seq, cmd_id, payload)

        # 0x48 - Format SD Card
        if cmd_id == 0x48:
            return self._ack(packet.seq, cmd_id, struct.pack("<B", 1 if self.vcam.format_success else 0))

        # 0x80 - Gimbal Camera Soft Restart
        if cmd_id == 0x80:
            if len(data) != 2:
                return self._ack_fail(packet.seq, cmd_id)
            camera_reboot, gimbal_reset = struct.unpack("<BB", data)

            if camera_reboot == 1:
                self.vcam.is_recording = False
                self.vcam.hdr_on = False

            if gimbal_reset == 1:
                self.vcam.center()
                self.vcam.control_mode = "idle"
                self.vcam.yaw_rate_target_deg_s = 0.0
                self.vcam.pitch_rate_target_deg_s = 0.0
                self.vcam.yaw_rate_deg_s = 0.0
                self.vcam.pitch_rate_deg_s = 0.0

            payload = struct.pack(
                "<BB",
                1 if camera_reboot == 1 else 0,
                1 if gimbal_reset == 1 else 0,
            )
            return self._ack(packet.seq, cmd_id, payload)

        return None

    def build_attitude_payload(self) -> bytes:
        return struct.pack(
            "<hhhhhh",
            int(round(self.vcam.yaw_deg * 10.0)),
            int(round(self.vcam.pitch_deg * 10.0)),
            int(round(self.vcam.roll_deg * 10.0)),
            int(round(self.vcam.yaw_rate_deg_s * 10.0)),
            int(round(self.vcam.pitch_rate_deg_s * 10.0)),
            int(round(self.vcam.roll_rate_deg_s * 10.0)),
        )

    def _get_stream_spec(self, stream_type: int) -> tuple[int, tuple[int, int], int, int]:
        if stream_type == 0:
            return (
                self.vcam.recording_stream_codec,
                self.vcam.recording_stream_resolution,
                self.vcam.recording_stream_bitrate_kbps,
                self.vcam.recording_stream_fps,
            )
        if stream_type == 1:
            return (
                self.vcam.main_stream_codec,
                self.vcam.main_stream_resolution,
                self.vcam.main_stream_bitrate_kbps,
                self.vcam.main_stream_fps,
            )
        return (
            self.vcam.sub_stream_codec,
            self.vcam.sub_stream_resolution,
            self.vcam.sub_stream_bitrate_kbps,
            self.vcam.sub_stream_fps,
        )

    def _set_stream_spec(self, stream_type: int, codec: int, res_l: int, res_h: int, bitrate: int) -> None:
        if stream_type == 0:
            self.vcam.recording_stream_codec = codec
            self.vcam.recording_stream_resolution = (res_l, res_h)
            self.vcam.recording_stream_bitrate_kbps = bitrate
        elif stream_type == 1:
            self.vcam.main_stream_codec = codec
            self.vcam.main_stream_resolution = (res_l, res_h)
            self.vcam.main_stream_bitrate_kbps = bitrate
        else:
            self.vcam.sub_stream_codec = codec
            self.vcam.sub_stream_resolution = (res_l, res_h)
            self.vcam.sub_stream_bitrate_kbps = bitrate

    def _ack(self, seq: int, cmd_id: int, data: bytes) -> bytes:
        from siyi_protocol import SiyiProtocol
        return SiyiProtocol.build_ack(seq=seq, cmd_id=cmd_id, data=data)

    def _ack_status(self, seq: int, cmd_id: int, status: int) -> bytes:
        return self._ack(seq, cmd_id, struct.pack("<B", status))

    def _ack_fail(self, seq: int, cmd_id: int) -> bytes:
        return self._ack_status(seq, cmd_id, 0)