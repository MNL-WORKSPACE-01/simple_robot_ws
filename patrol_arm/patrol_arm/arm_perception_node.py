"""ROS2 node owning the camera: Hailo-YOLO detection + ArUco/hand-eye target
resolution.

Ported from robot_pipeline/vision_to_base.py + the per-frame detection loops
embedded in yolo_action.py / auto_button_press_pipeline.py / button_press_
aruco_guided.py. Runs one camera capture loop and publishes plain results
that tasks/button_task.py and tasks/valve_task.py (driven by
arm_task_server.py) consume without ever touching a frame themselves:

  - patrol_arm/detections   (std_msgs/String, JSON): latest Hailo
    DetectionResult.to_dict().
  - patrol_arm/aruco_target (std_msgs/String, JSON): button target board
    pose in base frame, or {"visible": false} if not seen this frame.
  - patrol_arm/valve_target (std_msgs/String, JSON): valve insertion point
    (marker plane + nearest dark hole inside the valve_handle bbox),
    projected to base frame.

Subscribes patrol_arm/joint_states for the live q used in T_base_eef - if no
joint state has arrived yet, ArUco/valve targets can't be resolved into base
frame and are published as not-visible.
"""
from __future__ import annotations

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from patrol_arm import arm_config
from patrol_arm.arm_kinematics import FKModel
from patrol_arm.perception import aruco_detector as aruco
from patrol_arm.perception import handeye_transform as het
from patrol_arm.perception import vision_to_base as vtb
from patrol_arm.perception.hailo_detector import RobotDetector

LOOP_RATE_HZ = 15.0

# Off by default - this is a debugging aid, not something to leave running
# during normal patrol/task operation (the draw+JPEG-encode work it adds to
# every tick was the cause of a reported slowdown). Turn on with
# PATROL_ARM_DEBUG_VIEW=1 when you need to see what the camera/detectors
# actually see; DebugFrameServer also skips all of that work whenever nobody
# is connected to /stream, so an idle debug view costs nothing either.
ENABLE_DEBUG_VIEW = os.environ.get("PATROL_ARM_DEBUG_VIEW", "0") == "1"
DEBUG_HTTP_PORT = int(os.environ.get("PATROL_ARM_DEBUG_HTTP_PORT", "8081"))


def _load_params() -> dict:
    with (arm_config.CONFIG_DIR / "arm_params.yaml").open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class DebugFrameServer:
    """MJPEG (multipart/x-mixed-replace) preview server, gated so it only
    costs CPU while someone is actually watching /stream."""

    def __init__(self, port: int, fps: float):
        self._port = port
        self._frame_interval = 1.0 / fps
        self._lock = threading.Lock()
        self._latest_jpeg: bytes | None = None
        self._viewer_count = 0
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    def has_viewer(self) -> bool:
        with self._lock:
            return self._viewer_count > 0

    def start(self) -> None:
        server_ref = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):  # noqa: N802
                if self.path in ("/", "/index.html"):
                    body = (
                        "<html><body style='background:#111;color:#eee;font-family:sans-serif'>"
                        "<h2>patrol_arm perception</h2>"
                        "<img src='/stream' style='max-width:100%'>"
                        "</body></html>"
                    ).encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if self.path != "/stream":
                    self.send_error(404)
                    return

                with server_ref._lock:
                    server_ref._viewer_count += 1
                try:
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()
                    while True:
                        jpeg = server_ref.get_latest_jpeg()
                        if jpeg is not None:
                            self.wfile.write(b"--frame\r\n")
                            self.wfile.write(b"Content-Type: image/jpeg\r\n")
                            self.wfile.write(f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                            self.wfile.write(jpeg)
                            self.wfile.write(b"\r\n")
                        time.sleep(server_ref._frame_interval)
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with server_ref._lock:
                        server_ref._viewer_count -= 1

            def log_message(self, format, *args):  # noqa: A003
                return

        self._server = ThreadingHTTPServer(("0.0.0.0", self._port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    def update_frame(self, frame: np.ndarray) -> None:
        ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if not ok:
            return
        with self._lock:
            self._latest_jpeg = encoded.tobytes()

    def get_latest_jpeg(self) -> bytes | None:
        with self._lock:
            return self._latest_jpeg

    def close(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None


class ArmPerceptionNode(Node):
    def __init__(self):
        super().__init__("arm_perception_node")
        params = _load_params()
        cam_cfg = params["camera"]
        aruco_cfg = params["aruco"]
        valve_cfg = params["valve"]

        self._K, self._dist = vtb.load_intrinsics(arm_config.CONFIG_DIR / "camera_intrinsics.json")
        self._T_eef_camera = het.load_T_eef_camera(arm_config.CONFIG_DIR / "handeye_solution.json")
        cam_index = cam_cfg["index"]
        if isinstance(cam_index, str) and not os.path.exists(cam_index):
            self.get_logger().warn(
                f"{cam_index} not found (99-patrol-arm.rules not installed?) - "
                f"falling back to camera.fallback_index={cam_cfg['fallback_index']}, "
                "which is NOT guaranteed to be the arm camera on this Pi"
            )
            cam_index = cam_cfg["fallback_index"]
        self._cap = vtb.open_camera(cam_index, cam_cfg["width"], cam_cfg["height"], cam_cfg["fps"])
        self._fk_model = FKModel(arm_config.URDF_PATH)

        self._aruco = aruco.ArucoTargetDetector(
            dict_name=aruco_cfg["dict_name"],
            target_marker_id=aruco_cfg["target_marker_id"],
            target_marker_length_m=aruco_cfg["target_marker_length_m"],
            aux_marker_id=aruco_cfg["aux_marker_id"],
            aux_offset_y_m=aruco_cfg["aux_offset_y_m"],
            right_marker_id=aruco_cfg["right_marker_id"],
            right_offset_x_m=aruco_cfg["right_offset_x_m"],
        )
        self._max_reproj_error_px = aruco_cfg["max_reproj_error_px"]
        self._valve_marker_id = valve_cfg["marker_id"]
        self._valve_marker_length_m = valve_cfg["marker_length_m"]
        self._valve_hough = valve_cfg["hole_hough"]

        self._detector = RobotDetector(str(arm_config.CONFIG_DIR / "robot_detect.hef"))

        self._debug_http = DebugFrameServer(DEBUG_HTTP_PORT, LOOP_RATE_HZ) if ENABLE_DEBUG_VIEW else None
        if self._debug_http is not None:
            self._debug_http.start()
            self.get_logger().info(f"debug view: http://0.0.0.0:{DEBUG_HTTP_PORT}")

        self._latest_joints_rad: dict[str, float] | None = None
        self._joint_state_sub = self.create_subscription(
            JointState, "patrol_arm/joint_states", self._on_joint_state, 10
        )

        self._detections_pub = self.create_publisher(String, "patrol_arm/detections", 10)
        self._aruco_target_pub = self.create_publisher(String, "patrol_arm/aruco_target", 10)
        self._valve_target_pub = self.create_publisher(String, "patrol_arm/valve_target", 10)
        self._timer = self.create_timer(1.0 / LOOP_RATE_HZ, self._on_tick)

    def _on_joint_state(self, msg: JointState) -> None:
        by_name = dict(zip(msg.name, msg.position))
        try:
            self._latest_joints_rad = {
                servo_id: by_name[name] for servo_id, name in arm_config.JOINT_KEY_MAP.items()
            }
        except KeyError:
            pass  # message didn't include all 5 arm joints yet

    def _on_tick(self) -> None:
        ok, frame = self._cap.read()
        if not ok:
            self.get_logger().warn("camera read failed")
            return

        result = self._detector.detect(frame)
        self._detections_pub.publish(String(data=json.dumps(result.to_dict())))

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners_list, ids = self._aruco.detect_markers(gray)

        T_base_eef = None
        if self._latest_joints_rad is not None:
            try:
                T_base_eef = self._fk_model.compute_T_base_eef(self._latest_joints_rad)
            except Exception as exc:
                self.get_logger().warn(f"FK failed: {exc}")

        aruco_payload = self._publish_aruco_target(corners_list, ids, T_base_eef)
        valve_payload = self._publish_valve_target(frame, corners_list, ids, T_base_eef, result)

        if self._debug_http is not None and self._debug_http.has_viewer():
            self._render_debug_view(frame, result, corners_list, ids, aruco_payload, valve_payload)

    def _publish_aruco_target(self, corners_list, ids, T_base_eef: np.ndarray | None) -> dict:
        board_pose = self._aruco.estimate_target_board_pose(corners_list, ids, self._K, self._dist)
        if board_pose is None or T_base_eef is None:
            payload = {"visible": False}
            self._aruco_target_pub.publish(String(data=json.dumps(payload)))
            return payload

        T_camera_target, reproj_error_px, used_marker_ids = board_pose
        if reproj_error_px > self._max_reproj_error_px:
            payload = {"visible": False, "reason": "reproj_error_too_high"}
            self._aruco_target_pub.publish(String(data=json.dumps(payload)))
            return payload

        T_base_target = het.compute_T_base_target(T_base_eef, self._T_eef_camera, T_camera_target)
        payload = {
            "visible": True,
            "marker_ids": used_marker_ids,
            "reproj_error_px": reproj_error_px,
            "T_base_target": T_base_target.tolist(),
            "tilt_deg": het.compute_tilt_deg(T_camera_target),
            "tilt_lr_deg": het.compute_signed_tilt_lr_deg(T_camera_target),
            "tilt_ud_deg": het.compute_signed_tilt_ud_deg(T_camera_target),
        }
        self._aruco_target_pub.publish(String(data=json.dumps(payload)))
        return payload

    def _publish_valve_target(self, frame, corners_list, ids, T_base_eef: np.ndarray | None, detection_result) -> dict:
        not_visible = {"visible": False}
        best_valve = detection_result.best_valve_handle()
        if best_valve is None or T_base_eef is None or ids is None:
            self._valve_target_pub.publish(String(data=json.dumps(not_visible)))
            return not_visible

        marker_poses = [
            m for m in self._aruco.estimate_single_marker_poses(
                corners_list, ids, self._K, self._dist, marker_length_m=self._valve_marker_length_m
            )
            if m[0] == self._valve_marker_id
        ]
        marker_center_px = None
        for corners, marker_id in zip(corners_list, ids.reshape(-1)):
            if int(marker_id) == self._valve_marker_id:
                pts = np.asarray(corners, dtype=np.float32).reshape(4, 2)
                marker_center_px = (float(pts[:, 0].mean()), float(pts[:, 1].mean()))
                break

        if not marker_poses or marker_center_px is None:
            self._valve_target_pub.publish(String(data=json.dumps(not_visible)))
            return not_visible

        _, T_camera_marker, marker_reproj_error_px = marker_poses[0]
        hole_px, found = aruco.detect_nearest_dark_hole_px(
            frame, best_valve.bbox, marker_center_px,
            hough_dp=self._valve_hough["dp"],
            hough_param1=self._valve_hough["param1"],
            hough_param2=self._valve_hough["param2"],
            min_radius_ratio=self._valve_hough["min_radius_ratio"],
            max_radius_ratio=self._valve_hough["max_radius_ratio"],
        )
        if not found:
            self._valve_target_pub.publish(String(data=json.dumps(not_visible)))
            return not_visible

        pos_base, plane_normal_camera = aruco.compute_hole_target_base_xyz(
            hole_px, T_camera_marker, T_base_eef, self._T_eef_camera, self._K, self._dist,
        )
        if pos_base is None:
            self._valve_target_pub.publish(String(data=json.dumps(not_visible)))
            return not_visible

        plane_normal_base = T_base_eef[:3, :3] @ self._T_eef_camera[:3, :3] @ plane_normal_camera
        plane_normal_base = plane_normal_base / np.linalg.norm(plane_normal_base)

        payload = {
            "visible": True,
            "hole_px": list(hole_px),
            "marker_reproj_error_px": marker_reproj_error_px,
            "target_base_xyz": pos_base.tolist(),
            "plane_normal_base_xyz": plane_normal_base.tolist(),
        }
        self._valve_target_pub.publish(String(data=json.dumps(payload)))
        return payload

    def _render_debug_view(self, frame, detection_result, corners_list, ids, aruco_payload: dict, valve_payload: dict) -> None:
        display = self._detector.visualize(frame, detection_result)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(display, corners_list, ids)

        y = 24
        for label, payload in (("aruco", aruco_payload), ("valve", valve_payload)):
            if payload.get("visible"):
                text, color = f"{label}: visible", (0, 220, 100)
            else:
                text, color = f"{label}: {payload.get('reason', 'not visible')}", (0, 165, 255)
            vtb.draw_text(display, text, (10, y), color, 0.55, 1)
            y += 24

        if valve_payload.get("visible"):
            hole_px = valve_payload.get("hole_px", [0, 0])
            cv2.drawMarker(display, (int(hole_px[0]), int(hole_px[1])), (0, 255, 255), cv2.MARKER_CROSS, 20, 2)

        self._debug_http.update_frame(display)

    def destroy_node(self) -> bool:
        try:
            self._cap.release()
        except Exception:
            pass
        if self._debug_http is not None:
            self._debug_http.close()
        self._fk_model.close()
        try:
            self._detector.close()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmPerceptionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
