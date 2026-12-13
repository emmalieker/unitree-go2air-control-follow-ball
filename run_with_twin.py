r"""run_with_twin.py - test SCRIPT in the MuJoCo digital twin instead of on the dog (macOS + Windows).

Usage (same on both systems, from this folder):   python run_with_twin.py [script args]
Use the Python of the venv that has this repo's requirements (e.g. ~/.venvs/go2/bin/python on the
Mac, ..\.venv\Scripts\python on Windows). Starts the twin if none is running (it stays open
afterwards; close its viewer to stop it), puts the twin's twin_shim/ first on PYTHONPATH (so
`import unitree_webrtc_connect` loads the twin stand-in), sets GO2_TWIN=1 and PYTHONUTF8=1, then runs
SCRIPT with the same Python. Run SCRIPT directly (python SCRIPT) for the real dog.
macOS: the twin needs mjpython (MuJoCo viewer rule); Windows and Linux: plain python.
Env overrides: TWIN_DIR, GO2_TWIN_PORT, TWIN_AUTOSTART=0 (check only), TWIN_PYTHON.
Standalone: imports nothing from other repos; each repo keeps its own copy with its own SCRIPT.

Author: Emma L. D. Lieker, 2026-12-13, Version 1.0.0
"""
import os, shutil, socket, subprocess, sys, time
from pathlib import Path

# ---- MASTER VALUES ------------------------------------------------------------------------------
SCRIPT = "go2_follow_ball.py"                  # this repo's script ("" = first argument names it)
TWIN_REPO = "unitree-go2air-digital-twin"      # twin folder, next to this repo
TWIN_SCRIPT = "go2_twin.py"                    # twin entry point inside TWIN_REPO
TWIN_PORT = 8765                               # twin's command port (env GO2_TWIN_PORT)
TWIN_AUTOSTART = True                          # start the twin if none answers (env TWIN_AUTOSTART=0 = off)
TWIN_WAIT_S = 60                               # how long to wait for a freshly started twin
# --------------------------------------------------------------------------------------------------

HERE = Path(__file__).resolve().parent
WIN, MAC = sys.platform == "win32", sys.platform == "darwin"
TWIN_DIR = Path(os.environ.get("TWIN_DIR") or HERE.parent / TWIN_REPO).expanduser().resolve()
PORT = int(os.environ.get("GO2_TWIN_PORT", TWIN_PORT))
AUTOSTART = os.environ.get("TWIN_AUTOSTART", "1" if TWIN_AUTOSTART else "0") != "0"
SHIM = TWIN_DIR / "twin_shim"
LOG = TWIN_DIR / "data" / "twin_autostart.log"

def twin_python():
    if os.environ.get("TWIN_PYTHON"): return os.environ["TWIN_PYTHON"]
    if not MAC: return sys.executable
    for mj in (Path(sys.executable).parent / "mjpython", shutil.which("mjpython"),
               Path.home() / ".venvs/go2/bin/mjpython"):
        if mj and Path(mj).exists(): return str(mj)
    sys.exit("[twin] mjpython not found: use your venv's python, or set TWIN_PYTHON=/path/to/mjpython")

def twin_up():   # list listening ports without connecting (a test connection would show in the twin's log)
    cmd = ["netstat", "-ano", "-p", "TCP"] if WIN else ["lsof", "-nP", f"-iTCP:{PORT}", "-sTCP:LISTEN"]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout
        return any(f":{PORT} " in l and "LISTEN" in l for l in out.splitlines()) if WIN else bool(out.strip())
    except (OSError, subprocess.SubprocessError):   # no lsof/netstat: fall back to a quick connect
        with socket.socket() as s:
            s.settimeout(0.5)
            return s.connect_ex(("127.0.0.1", PORT)) == 0

def start_twin():
    py = twin_python()
    LOG.parent.mkdir(exist_ok=True)
    print(f"[twin] no twin on port {PORT}, starting {Path(py).name} {TWIN_SCRIPT} (log: {LOG.relative_to(TWIN_DIR)})")
    log = open(LOG, "a", encoding="utf-8")
    if WIN:   # own minimised console: Ctrl+C in this window does not stop the shared twin
        si = subprocess.STARTUPINFO(dwFlags=subprocess.STARTF_USESHOWWINDOW, wShowWindow=7)
        extra = {"creationflags": subprocess.CREATE_NEW_CONSOLE, "startupinfo": si}
    else:     # own session: Ctrl+C in this terminal does not reach the twin
        extra = {"start_new_session": True, "stdout": log, "stderr": log, "stdin": subprocess.DEVNULL}
    proc = subprocess.Popen([py, TWIN_SCRIPT, "--port", str(PORT)], cwd=TWIN_DIR, **extra)
    for _ in range(TWIN_WAIT_S * 2):
        if twin_up(): return print("[twin] ready; it stays open when your script ends")
        if proc.poll() is not None:
            sys.exit(f"[twin] exited during start-up. Last log lines:\n" + "".join(open(LOG, encoding="utf-8").readlines()[-15:]))
        time.sleep(0.5)
    sys.exit(f"[twin] not up after {TWIN_WAIT_S} s. Run it by hand to see why: cd {TWIN_DIR} ; {py} {TWIN_SCRIPT}")

args = sys.argv[1:]
if not SCRIPT and not args: sys.exit("usage: python run_with_twin.py SCRIPT.py [script args]")
script = HERE / SCRIPT if SCRIPT else Path(args.pop(0)).resolve()
if not (SHIM / "unitree_webrtc_connect").is_dir():
    sys.exit(f"Twin not found at {TWIN_DIR}. Put {TWIN_REPO} next to this repo or set TWIN_DIR=...")
if twin_up(): print(f"[twin] using the twin already running on port {PORT}")
elif AUTOSTART: start_twin()
else: sys.exit(f"[twin] no twin on port {PORT}. Start it: cd {TWIN_DIR} ; {twin_python()} {TWIN_SCRIPT}")

env = dict(os.environ, GO2_TWIN="1", PYTHONUTF8="1",
           PYTHONPATH=os.pathsep.join(filter(None, [str(SHIM), os.environ.get("PYTHONPATH")])))
proc = subprocess.Popen([sys.executable, script.name, *args], cwd=script.parent, env=env)
while True:   # Ctrl+C reaches the script too (same console); wait until it has stopped the dog and quit
    try: sys.exit(proc.wait())
    except KeyboardInterrupt: pass
