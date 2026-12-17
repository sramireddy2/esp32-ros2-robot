#!/usr/bin/env bash
# End-to-end check over ROS 2 (runs inside the diffbot-ros container):
# topics present, /odom rate, then drive a known command on /cmd_vel and
# confirm the odometry moved the right way.
# (no `set -u`: ROS setup scripts read unset variables)
source /opt/ros/jazzy/setup.bash

echo "== topics"
ros2 topic list | sort

echo "== /odom rate (8 s)"
timeout 8 ros2 topic hz /odom --window 100 2>/dev/null | grep "average rate" | tail -1 || echo "no /odom rate"

echo "== drive: 0.3 m/s forward for exactly 2.0 s over /cmd_vel (after a 1.5 s zero-velocity warm-up)"
python3 - <<'EOF2'
import math, sys, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node("e2e_drive")
pub = node.create_publisher(Twist, "/cmd_vel", 10)
pose = {}
def on_odom(m):
    q = m.pose.pose.orientation
    pose.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y,
                h=2 * math.atan2(q.z, q.w), t=time.monotonic())
node.create_subscription(Odometry, "/odom", on_odom, 10)

def run(seconds, v):
    end = time.monotonic() + seconds
    msg = Twist(); msg.linear.x = v
    while time.monotonic() < end:
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.05)   # ~20 Hz

t0 = time.monotonic()
while pub.get_subscription_count() == 0 or "x" not in pose:
    rclpy.spin_once(node, timeout_sec=0.1)
    if time.monotonic() - t0 > 15:
        print("   FAIL: robot subscription or /odom not found"); sys.exit(1)
run(1.5, 0.0)              # warm-up: lets both sides finish DDS discovery
s = dict(pose)
run(2.0, 0.3)
run(1.0, 0.0)              # stop and let odometry settle
e = dict(pose)
dx, dy = e["x"] - s["x"], e["y"] - s["y"]
fwd = dx * math.cos(s["h"]) + dy * math.sin(s["h"])
side = -dx * math.sin(s["h"]) + dy * math.cos(s["h"])
dh = math.degrees(e["h"] - s["h"])
print(f"   moved {fwd:.3f} m forward, {side:+.3f} m sideways, heading change {dh:+.2f} deg")
# 2.0 s at 0.3 m/s = 0.6 m. Link latency (measured 50-130 ms over Wi-Fi + Docker)
# shifts when the first 0.3 m/s and the first zero command arrive, so the
# effective drive time varies by a few tens of ms each way: 0.55-0.70 m.
ok = 0.55 <= fwd <= 0.70 and abs(side) < 0.02 and abs(dh) < 2
print("   PASS" if ok else "   FAIL (expected 0.55-0.70 m straight)")
sys.exit(0 if ok else 1)
EOF2
rc=$?

echo "== /diagnostics sample"
timeout 8 ros2 topic echo --once /diagnostics 2>/dev/null \
  | grep -A1 -E "key: (state|period_max_us|exec_max_us|missed_periods|wifi_rssi_dbm)" \
  | grep -v -- "--" | paste - - | sed 's/ *key: //; s/ *value: / = /'
exit $rc
