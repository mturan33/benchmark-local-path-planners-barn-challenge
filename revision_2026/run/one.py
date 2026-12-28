"""One BARN run in its own container, every output line stamped with the wall clock.  one.py PLANNER MAP OUTDIR [TRY] [--probe]"""
import json, os, re, select, shutil, subprocess, sys, tempfile, time
B = os.path.join(os.environ["BARN_HOME"], ""); VENV = {"LfH": "/venv_lfh", "APPLR": "/venv_applr", "e2e": "/venv_applr", "e2eproof": "/venv_applr"}; COUNT = ("LfH", "e2e", "e2eproof")
RATE = 845      # physics steps per second at the start; hold.sh then keeps the simulator at 0.75. A fixed number does not: the sleep of Gazebo overshoots by 0.07 to 0.15 ms per step, depending on the load.
INNER = """source /jackal_ws/devel/setup.bash; export PATH=%s/bin:$PATH PYTHONUNBUFFERED=1 ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311 OMP_NUM_THREADS=1; cd /jackal_ws/src/the-barn-challenge
%s
timeout -k 10 %d python3 run.py --world_idx %d --out /h/out.txt"""
def run(planner, w, outdir, k=1, probe=False, limit=int(os.environ.get("BARN_LIMIT", "300"))):
    os.makedirs(outdir, exist_ok=True); h = tempfile.mkdtemp(prefix="h_", dir=B + "tmp"); name = "%s_w%03d_t%d" % (planner, w, k)
    # the tree is copied for the run, because planners write into it (log.txt, __pycache__); worlds and paths come with it
    tree = h + "/tree"; shutil.copytree(B + "p/" + planner, tree, ignore=lambda d, fs: [f for f in fs if d.endswith("worlds/BARN") and f.endswith(".world") and f != "world_%d.world" % w])
    wf = tree + "/jackal_helper/worlds/BARN/world_%d.world" % w; s = open(wf).read(); a = "<real_time_update_rate>1000</real_time_update_rate>"; assert s.count(a) == 1 and "<max_step_size>0.001<" in s; open(wf, "w").write(s.replace(a, "<real_time_update_rate>%d</real_time_update_rate>" % RATE))
    shutil.copy(B + "hold.sh", h + "/hold.sh")
    shutil.copy(B + "heading.sh", h + "/heading.sh")
    if planner in COUNT: shutil.copy(B + "count_pub.sh", h + "/count_pub.sh")
    if probe: shutil.copy(B + "probe.sh", h + "/probe.sh")
    open(h + "/in.sh", "w").write(INNER % (VENV.get(planner, "/venv"), ("(bash /h/probe.sh > /h/probe.txt 2>&1 &)\n" if probe else "") + "(bash /h/heading.sh > /h/heading.txt 2>&1 &)\n" + ("(bash /h/hold.sh %d > /h/hold.txt 2>&1 &)\n" % RATE) + ("(bash /h/count_pub.sh > /h/count.txt 2>&1 &)" if planner in COUNT else ""), limit, w))
    env = dict(PATH=B + "ct/bin:/usr/sbin:/usr/bin:/sbin:/bin", HOME=os.path.expanduser("~"))
    c = ["apptainer", "exec", "--contain", "--cleanenv", "--home", h + ":/h", "--net", "--network", "none", "-p", "-B", tree + ":/jackal_ws/src/the-barn-challenge", B + "img_all", "/bin/bash", "/h/in.sh"]
    t0 = time.time(); p = subprocess.Popen(c, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env); T = []; buf = b""; out = dict(planner=planner, map=w, attempt=k, outcome="none", time=None, metric=None)
    with open("%s/%s.txt" % (outdir, name), "w", encoding="utf-8", buffering=1) as f:
        while True:
            # 8 s after the metric line the container is closed: the results are out, and e2e never ends by itself (its loop waits for a clock that has stopped)
            if out["metric"] is not None and time.time() - tm > 8: out["closed"] = True; p.kill(); break
            if not select.select([p.stdout], [], [], 1)[0]: continue
            b = os.read(p.stdout.fileno(), 65536)
            if not b: break
            now = time.time(); buf += b; ls = re.split(rb"[\r\n]", buf); buf = ls.pop()
            for l in ls:
                s = l.decode("utf-8", "replace")
                if not s.strip(): continue
                f.write("%.3f %s\n" % (now, s)); m = re.match(r"Time: ([\d.]+) \(s\), x: (-?[\d.]+) \(m\), y: (-?[\d.]+)", s)
                if m: T.append((now, float(m.group(1)), float(m.group(2)), float(m.group(3))))
                m = re.search(r"Navigation (collided|timeout|succeeded) with time ([\d.]+)", s)
                if m: out.update(outcome=m.group(1), time=float(m.group(2)))
                m = re.search(r"Navigation metric: ([\d.]+)", s)
                if m: out["metric"] = float(m.group(1)); tm = now
    out["rc"] = p.wait(); out["wall"] = round(time.time() - t0, 1)
    if len(T) > 1 and T[-1][0] > T[0][0]: out["speed"] = round((T[-1][1] - T[0][1]) / (T[-1][0] - T[0][0]), 3); out["end"] = T[-1][2:]
    w5 = []; j = 0
    for i in range(len(T)):                                          # lowest speed over any 5 s of simulated time
        while j < len(T) and T[j][1] - T[i][1] < 5: j += 1
        if j < len(T) and T[j][0] > T[i][0]: w5.append((T[j][1] - T[i][1]) / (T[j][0] - T[i][0]))
    if w5: out["speed_min5"] = round(min(w5), 3)
    if os.path.exists(h + "/cmd.json"): out["cmd"] = json.load(open(h + "/cmd.json"))
    if os.path.exists(h + "/pose.csv"): shutil.copy(h + "/pose.csv", "%s/%s_pose.csv" % (outdir, name))
    if os.path.exists(h + "/heading.json"): out["heading"] = json.load(open(h + "/heading.json")); out["flag_heading"] = out["heading"]["yaw_max"] > 15
    if probe and os.path.exists(h + "/probe.txt"): shutil.copy(h + "/probe.txt", "%s/%s_probe.txt" % (outdir, name))
    if os.path.exists(h + "/hold.txt"): shutil.copy(h + "/hold.txt", "%s/%s_speed.txt" % (outdir, name))
    subprocess.run(["find", h, "-delete"]) if h.startswith(B + "tmp/h_") else None                       # only the folder this run made
    return out
if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if x != "--probe"]; print(json.dumps(run(a[0], int(a[1]), a[2], int(a[3]) if len(a) > 3 else 1, "--probe" in sys.argv)))
