"""Eight trees, one harness. Every tree is the main branch (e0922af); run.py differs only in block 1."""
import hashlib, os, re, shutil, subprocess
B = os.path.join(os.environ["BARN_HOME"], ""); O = os.environ["BARN_CONFIGS"] + "/"      # jackal_helper folder with the DWA, EBand and TEB settings
A, Z = "    ## 1. Launch your navigation stack\n", "    ## 2. Start navigation\n"
def parts(p):
    s = open(p, encoding="utf-8").read(); i, j = s.index(A), s.index(Z); return s[:i], s[i:j], s[j:]
main = parts(B + "main/run.py"); sha = lambda p: hashlib.sha256(open(p, "rb").read()).hexdigest()
def tree(n):
    d = B + "p/" + n
    if os.path.exists(d): raise SystemExit("exists: " + d)
    shutil.copytree(B + "main", d, ignore=shutil.ignore_patterns(".git", "DynaBARN")); return d + "/"
def block(d, b):
    s = main[0] + b + main[2]; compile(s, "run.py", "exec"); open(d + "run.py", "w", encoding="utf-8").write(s)
def put(src, dst): os.makedirs(os.path.dirname(dst), exist_ok=True); shutil.copy(src, dst)
os.makedirs(B + "p", exist_ok=True)
tree("DWA-default")
for n, launch, files in (("DWA", "move_base_DWA.launch", ["base_local_planner_params.yaml"]), ("EBand", "move_base_eband.launch", ["eband_local_planner_params.yaml"]),
                         ("TEB", "move_base_teb.launch", ["teb/" + f for f in ("teb_local_planner_params.yaml", "global_costmap_params_teb.yaml", "local_costmap_params_teb.yaml", "move_base_teb.yaml")])):
    d = tree(n); J = d + "jackal_helper/"
    for f in files + ["costmap_common_params.yaml", "move_base_params.yaml", "odom_nav_params/global_costmap_params.yaml", "odom_nav_params/local_costmap_params.yaml"]: put(O + "configs/params/" + f, J + "configs/params/" + f)
    if n != "DWA": put(O + "launch/" + launch, J + "launch/" + launch)      # DWA keeps the launch file of the main branch, which uses base_local_planner
    assert main[1].count("move_base_DWA.launch") == 1; block(d, main[1].replace("move_base_DWA.launch", launch))
d = tree("FastDWA"); put(B + "fast_dwa/jackal_helper/configs/params/base_local_planner_params.yaml", d + "jackal_helper/configs/params/base_local_planner_params.yaml")
d = tree("LfH"); block(d, parts(B + "LfH/run.py")[1])
d = tree("APPLR"); shutil.copytree(B + "applr/applr", d + "applr"); b = parts(B + "applr/run.py")[1]; a = "        '--world_id=' + str(args.world_idx)\n    ])\n"; assert b.count(a) == 1
block(d, b.replace(a, a + "    nav_stack_process = applr_process  # name the main branch terminates at the end\n"))
d = tree("e2e"); shutil.copytree(B + "e2e/end_to_end", d + "end_to_end"); b = parts(B + "e2e/run.py")[1]; a = "        '--world_id=' + str(args.world_idx)\n    ])\n"; assert b.count(a) == 1
block(d, b.replace(a, a + "    nav_stack_process = e2e_process  # name the main branch terminates at the end\n"))
for n in sorted(os.listdir(B + "p")):
    p = parts(B + "p/%s/run.py" % n); print("%-12s outside block 1 equal to main: %s   run.py %s" % (n, (p[0], p[2]) == (main[0], main[2]), sha(B + "p/%s/run.py" % n)[:12]))
    r = subprocess.run(["diff", "-rq", "-x", ".git", "-x", "DynaBARN", B + "main", B + "p/" + n], capture_output=True, text=True).stdout.replace(B, ""); print("   " + r.strip().replace("\n", "\n   ") if r else "   no difference to main")
for p in (B + "p/APPLR/applr/data/param_policy/policy_actor"): print(sha(p), p.replace(B, ""))
