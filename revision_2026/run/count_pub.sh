# who publishes /cmd_vel, counted over the whole run (LfH and e2e); rewrites /h/cmd.json every second
for i in $(seq 120); do rosnode list 2>/dev/null | grep -q "^/move_base$" && break; sleep 0.5; done
exec python3 - <<P
import collections, json, os, re, time, rospy
from geometry_msgs.msg import Twist
rospy.init_node("count_pub", anonymous=True, disable_signals=True); c=collections.Counter()
rospy.Subscriber("/cmd_vel", Twist, lambda m: c.update([re.sub(r"(_\d+)+$", "", m._connection_header["callerid"])]))
while True:
    time.sleep(1); open("/h/cmd.part","w").write(json.dumps(c)); os.replace("/h/cmd.part","/h/cmd.json")
P
