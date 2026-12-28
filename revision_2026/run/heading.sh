# imu0_config of the run, and the robot's own estimate (/odometry/filtered) against the simulator, compared at the same simulated time. Reads only.
for i in $(seq 200); do rosnode list 2>/dev/null | grep -qE "^/(move_base|hallucination|e2e)" && break; sleep 0.3; done
exec python3 - <<P
import bisect, json, math, os, time, rospy
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import GetModelState
rospy.init_node("heading_check", anonymous=True, disable_signals=True); O=[]; F=open("/h/pose.csv", "w", buffering=1); F.write("sim_time,x,y,yaw_deg,x_est,y_est,yaw_est_deg\n")
yaw=lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2)); wrap=lambda a: (a+math.pi)%(2*math.pi)-math.pi
def f(m): O.append((m.header.stamp.to_sec(), m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation))); del O[:-400]
rospy.Subscriber("/odometry/filtered", Odometry, f, queue_size=50); g=rospy.ServiceProxy("/gazebo/get_model_state", GetModelState)
r=dict(imu0_config=rospy.get_param("/ekf_localization/imu0_config", None), n=0, yaw_max=0., pos_max=0., yaw_over15_s=0.); S=[]; seen=0.; w=time.time()
while True:
    time.sleep(.15)
    try: m=g("jackal", "world")
    except Exception: continue
    p=m.pose.position; S.append((m.header.stamp.to_sec(), p.x, p.y, yaw(m.pose.orientation)))
    while S and O and O[-1][0] >= S[0][0]:
        t, x, y, a=S.pop(0); L=list(O); i=bisect.bisect_left([o[0] for o in L], t)
        if i == 0 or i >= len(L) or L[i][0]-L[i-1][0] > .2: continue
        u=(t-L[i-1][0])/max(1e-9, L[i][0]-L[i-1][0]); ex, ey=(L[i-1][k]+u*(L[i][k]-L[i-1][k]) for k in (1, 2)); ea=L[i-1][3]+u*wrap(L[i][3]-L[i-1][3])
        d=abs(math.degrees(wrap(ea-a))); r["yaw_over15_s"]=round(r["yaw_over15_s"]+(min(t-pt, .5) if d > 15 and r["n"] else 0), 2); pt=t; q=math.hypot(ex-2.25-x, ey+3-y); r["n"]+=1; F.write("%.3f,%.3f,%.3f,%.1f,%.3f,%.3f,%.1f\n" % (t, x, y, math.degrees(a), ex-2.25, ey+3, math.degrees(ea)))
        if r["n"] == 1: r.update(yaw_first=round(d, 2), pos_first=round(q, 3))
        r["yaw_max"]=round(max(r["yaw_max"], d), 2); r["pos_max"]=round(max(r["pos_max"], q), 3); r["yaw_last"]=round(d, 2); r["pos_last"]=round(q, 3); r["true_yaw_last"]=round(math.degrees(a), 1); r["own_yaw_last"]=round(math.degrees(ea), 1)
    if time.time()-w > .4: w=time.time(); open("/h/heading.part", "w").write(json.dumps(r)); os.replace("/h/heading.part", "/h/heading.json")
P
