"""Manual slider control GUI for the SO-101, served over Flask.

Ported from robot_pipeline/gui_control.py - replaces the raw socket call to
robot_server.py (127.0.0.1:9999) with patrol_arm/joint_command and
patrol_arm/joint_states topics, so this talks to the arm exactly the way
arm_task_server.py does (through arm_driver_node, never the serial port
directly).
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from flask import Flask, jsonify, render_template_string, request
from rclpy.node import Node
from sensor_msgs.msg import JointState

from patrol_arm import arm_config

HOME_POSITION_DEG = arm_config.HOME_POSITION_DEG
LIMITS_DEG = arm_config.HARDWARE_LIMITS_DEG
JOINT_NAMES = list(HOME_POSITION_DEG.keys())

# Smooth home move: step count/spacing, mirrors the original gui_control.py.
HOME_STEPS = 60
HOME_DT = 0.04


def ease_in_out(t: float) -> float:
    return 3 * t * t - 2 * t * t * t


class GuiControlNode(Node):
    """Owns no hardware - publishes joint_command, caches joint_states."""

    def __init__(self):
        super().__init__("gui_control")
        self._lock = threading.Lock()
        self._last_state_deg: dict[str, float] = dict(HOME_POSITION_DEG)
        self._command_pub = self.create_publisher(JointState, "patrol_arm/joint_command", 10)
        self.create_subscription(JointState, "patrol_arm/joint_states", self._on_state, 10)

    def _on_state(self, msg: JointState) -> None:
        with self._lock:
            for name, position in zip(msg.name, msg.position):
                if name in self._last_state_deg:
                    self._last_state_deg[name] = math.degrees(position)

    def get_joint_values_deg(self) -> dict[str, float]:
        with self._lock:
            return {k: round(v, 2) for k, v in self._last_state_deg.items()}

    def send_move(self, joint_deg: dict[str, float]) -> None:
        msg = JointState()
        msg.name = list(joint_deg.keys())
        msg.position = [math.radians(v) for v in joint_deg.values()]
        self._command_pub.publish(msg)


def clamp(joint: str, value: float) -> float:
    lo, hi = LIMITS_DEG[joint]
    return max(lo, min(hi, value))


def smooth_move_to(node: GuiControlNode, target_deg: dict[str, float]) -> None:
    start_deg = node.get_joint_values_deg()
    for step in range(1, HOME_STEPS + 1):
        ratio = ease_in_out(step / HOME_STEPS)
        action = {
            joint: clamp(joint, start_deg[joint] + (target - start_deg[joint]) * ratio)
            for joint, target in target_deg.items()
        }
        node.send_move(action)
        time.sleep(HOME_DT)


HTML = """
<!DOCTYPE html>
<html>
<head>
<title>SO101 Controller</title>
<style>
body { background: #111; color: white; font-family: Arial; margin: 30px; }
.joint { background: #222; padding: 20px; border-radius: 10px; margin-bottom: 20px; }
input[type=range] { width: 100%; }
button { padding: 15px; font-size: 18px; width: 300px; margin: 5px; cursor: pointer; }
</style>
</head>
<body>
<h1>SO101 Real-Time Controller</h1>
<button onclick="goHome()">\U0001F3E0 HOME POSITION</button>
<br><br>
{% for joint in joints %}
<div class="joint">
<h2>{{ joint }}</h2>
<div>Current : <span id="{{ joint }}_value">{{ values[joint] }}</span></div>
<br>
<input type="range" min="{{ limits[joint][0] }}" max="{{ limits[joint][1] }}" step="1"
       value="{{ values[joint] }}" oninput="moveJoint('{{ joint }}', this.value)">
</div>
{% endfor %}
<script>
// Dragging a <input type=range> fires oninput dozens of times/sec - sending
// one HTTP+ROS publish per event floods the serial bus with a backlog that
// keeps "catching up" after you stop moving the slider. Throttle to one
// in-flight send per joint, always trailing to the latest value.
const THROTTLE_MS = 50;
const lastSentAt = {};
const pendingTimer = {};
const pendingValue = {};

async function sendMove(joint, value) {
    lastSentAt[joint] = Date.now();
    await fetch("/move", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ joint: joint, value: parseFloat(value) })
    });
}

function moveJoint(joint, value) {
    document.getElementById(joint + "_value").innerText = value;
    pendingValue[joint] = value;

    const elapsed = Date.now() - (lastSentAt[joint] || 0);
    if (elapsed >= THROTTLE_MS) {
        sendMove(joint, value);
        return;
    }
    clearTimeout(pendingTimer[joint]);
    pendingTimer[joint] = setTimeout(() => {
        sendMove(joint, pendingValue[joint]);
    }, THROTTLE_MS - elapsed);
}

async function goHome() {
    await fetch("/home", { method: "POST" });
    location.reload();
}
</script>
</body>
</html>
"""


def create_app(node: GuiControlNode) -> Flask:
    app = Flask(__name__)

    @app.route("/")
    def index():
        values = node.get_joint_values_deg()
        return render_template_string(HTML, joints=JOINT_NAMES, values=values, limits=LIMITS_DEG)

    @app.route("/move", methods=["POST"])
    def move():
        data = request.json
        joint = data["joint"]
        value = clamp(joint, float(data["value"]))
        node.send_move({joint: value})
        return jsonify({"status": "ok"})

    @app.route("/home", methods=["POST"])
    def home():
        smooth_move_to(node, HOME_POSITION_DEG)
        return jsonify({"status": "ok"})

    return app


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GuiControlNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    print("SO101 GUI START")
    print("http://0.0.0.0:5000")
    try:
        create_app(node).run(host="0.0.0.0", port=5000, debug=False)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
