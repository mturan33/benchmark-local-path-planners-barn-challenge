# holds the simulator at 0.75 of real time in every run, by the update rate of the physics only (step 1 ms unchanged)
for i in $(seq 200); do rostopic list 2>/dev/null | grep -q "^/clock$" && break; sleep 0.2; done
exec python3 - <<P
import subprocess, time, rospy
from rosgraph_msgs.msg import Clock
rospy.init_node("hold_speed", anonymous=True, disable_signals=True); c=[None, 0.]
def f(m): c[0]=m.clock.to_sec(); c[1]=time.time()
rospy.Subscriber("/clock", Clock, f, queue_size=1); rate=$1; last=None
while True:
    time.sleep(1.5)
    if c[0] is None: continue
    s, w = c[0], c[1]
    if last and w - last[1] > 1 and s > last[0]:
        v=(s-last[0])/(w-last[1]); new=min(1300, max(700, rate*(1+.8*(.75/v-1))))
        if v > .2 and abs(new/rate-1) > .008:
            rate=new; subprocess.run(["gz","physics","-u","%.0f"%rate], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        print("%.2f sim %.2f speed %.3f rate %.0f" % (w, s, v, rate), flush=True)
    last=(s, w)
P
