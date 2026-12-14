#!/usr/bin/env bash
# Testfläche für die obere Modulreihe beider Häuser (Seed 42). Löst keinen Flug aus.
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/pv_platform/vendor_ws/install/setup.bash"
source "$HOME/pv_inspection_ws/install/setup.bash"
house=$(ros2 param get /sitl_follow_survey house_id | awk '{print $NF}')
world=${house}_world
if [[ $house == both ]]; then
    house=${1:-house_01}
elif [[ -n ${1:-} && $1 != "$house" ]]; then
    echo 'Dieses Haus ist in der Einzelwelt nicht geladen.' >&2
    exit 1
fi
case "$house" in
    house_01|house_02) ;;
    *) echo 'Unbekannte Hauskennung.' >&2; exit 1 ;;
esac
timeout 5s gz topic -l | grep -Fxq "/world/$world/clock" || {
    echo 'Gazebo-Welt und Missionskennung müssen übereinstimmen.' >&2
    exit 1
}
python3 - "$house" "$world" <<'PY'
import sys
import time
import rclpy
from geometry_msgs.msg import PointStamped
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('pv_sitl_test_area')
pub = node.create_publisher(PointStamped, '/clicked_point', 10)
confirm = node.create_client(Trigger, '/pv/navigation/confirm_survey_area')
if not confirm.wait_for_service(timeout_sec=5.0):
    raise SystemExit('Flächenbestätigung nicht bereit.')
for _ in range(50):
    if pub.get_subscription_count():
        break
    rclpy.spin_once(node, timeout_sec=0.1)
else:
    raise SystemExit('Kein Empfänger auf /clicked_point.')
# Die Einzelwelt verwendet die ursprüngliche Position, die gemeinsame Welt verschiebt Haus 2.
left, right = (6.1, 8.5) if sys.argv[1] == 'house_01' else (12.1, 14.3)
if sys.argv[1:] == ['house_02', 'both_world']:
    left, right = left - 36., right - 36.
for x, y in [(left, 4.), (right, 4.), (right, 5.), (left, 5.)]:
    point = PointStamped()
    point.header.frame_id = 'map'
    point.point.x, point.point.y, point.point.z = x, y, 6.6
    pub.publish(point)
    time.sleep(0.25)
time.sleep(1)
# Erst nach allen vier Klicks die Route erzeugen. Der Flugstart bleibt ein separater Dienst.
future = confirm.call_async(Trigger.Request())
rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
if not future.done() or not future.result().success:
    raise SystemExit(future.result().message if future.done() else 'Zeitüberschreitung')
print(future.result().message)
node.destroy_node()
rclpy.shutdown()
PY
