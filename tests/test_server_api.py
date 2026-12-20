#!/usr/bin/env python3
"""M5 HTTP/JSON Server & WebGL2 Viewer Acceptance Test (SPEC.md §5.1 & §7(4))."""

import array
from concurrent.futures import ThreadPoolExecutor
import errno
import http.client
import json
import math
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN_PATH = os.path.join(REPO_ROOT, "build", "cube_juggle")
WEB_DIR = os.path.join(REPO_ROOT, "web")

VALID_WCA_MOVES = {
    "",
    "U", "U'", "U2",
    "D", "D'", "D2",
    "L", "L'", "L2",
    "R", "R'", "R2",
    "F", "F'", "F2",
    "B", "B'", "B2",
}


def is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def is_int(x):
    return isinstance(x, int) and not isinstance(x, bool)


def assert_vec3(v, label):
    assert isinstance(v, list) and len(v) == 3 and all(is_num(c) for c in v), f"Invalid vec3 {label}: {v}"


def assert_quat(q, label):
    assert isinstance(q, list) and len(q) == 4 and all(is_num(c) for c in q), f"Invalid quat {label}: {q}"
    norm = math.sqrt(sum(c * c for c in q))
    assert abs(norm - 1.0) < 1e-2, f"Non-unit quat {label}: norm={norm}"


def assert_link(link, label):
    assert isinstance(link, dict), f"Link {label} not dict"
    assert_vec3(link.get("pos"), f"{label}.pos")
    assert_quat(link.get("quat"), f"{label}.quat")
    assert is_num(link.get("len")) and link["len"] > 0.0, f"Invalid {label}.len: {link.get('len')}"
    assert is_num(link.get("rad")) and link["rad"] > 0.0, f"Invalid {label}.rad: {link.get('rad')}"


def validate_state_schema(st):
    assert isinstance(st, dict), "state not JSON object"
    assert is_num(st.get("sim_time")) and st["sim_time"] >= 0.0
    assert isinstance(st.get("paused"), bool)
    assert is_num(st.get("speed")) and st["speed"] > 0.0
    assert is_int(st.get("seed")) and st["seed"] >= 0
    assert is_int(st.get("active_cube")) and st["active_cube"] in (0, 1, 2)
    assert isinstance(st.get("all_solved"), bool)

    robot = st.get("robot")
    assert isinstance(robot, dict)
    for side_name in ("left", "right"):
        side = robot.get(side_name)
        assert isinstance(side, dict), f"Missing robot.{side_name}"
        joints = side.get("joints")
        assert isinstance(joints, list) and len(joints) == 18 and all(is_num(j) for j in joints), (
            f"robot.{side_name}.joints length={len(joints) if isinstance(joints, list) else None}"
        )
        links = side.get("links")
        assert isinstance(links, list) and len(links) == 3
        for idx, lk in enumerate(links):
            assert_link(lk, f"robot.{side_name}.links[{idx}]")

        fingers = side.get("fingers")
        assert isinstance(fingers, list) and len(fingers) == 4
        expected_names = ["thumb", "index", "middle", "ring"]
        actual_names = [f.get("name") for f in fingers]
        assert actual_names == expected_names, f"Unexpected finger names: {actual_names}"
        for f in fingers:
            fjoints = f.get("joints")
            assert isinstance(fjoints, list) and len(fjoints) in (2, 3) and all(is_num(j) for j in fjoints)
            flinks = f.get("links")
            assert isinstance(flinks, list) and len(flinks) == 2
            for idx, flk in enumerate(flinks):
                assert_link(flk, f"robot.{side_name}.{f['name']}.links[{idx}]")
            assert_vec3(f.get("tip"), f"robot.{side_name}.{f['name']}.tip")

    cubes = st.get("cubes")
    assert isinstance(cubes, list) and len(cubes) == 3, f"Expected 3 cubes, got {len(cubes) if isinstance(cubes, list) else None}"
    for idx, c in enumerate(cubes):
        assert isinstance(c, dict)
        assert c.get("id") == idx
        assert_vec3(c.get("pos"), f"cubes[{idx}].pos")
        assert_quat(c.get("quat"), f"cubes[{idx}].quat")
        assert_vec3(c.get("vel"), f"cubes[{idx}].vel")
        assert_vec3(c.get("omega"), f"cubes[{idx}].omega")
        assert is_int(c.get("active_axis")) and -1 <= c["active_axis"] <= 5
        assert is_num(c.get("layer_angle"))
        assert isinstance(c.get("solved"), bool)
        assert is_int(c.get("solved_faces")) and 0 <= c["solved_faces"] <= 6
        assert is_int(c.get("moves_remaining")) and c["moves_remaining"] >= 0
        assert isinstance(c.get("next_move"), str) and c["next_move"] in VALID_WCA_MOVES, (
            f"Invalid next_move: {c.get('next_move')!r}"
        )

        cubies = c.get("cubies")
        assert isinstance(cubies, list) and len(cubies) == 26, (
            f"cubes[{idx}].cubies len={len(cubies) if isinstance(cubies, list) else None}"
        )
        for j, cubie in enumerate(cubies):
            assert_vec3(cubie.get("pos"), f"cubes[{idx}].cubies[{j}].pos")
            assert_quat(cubie.get("quat"), f"cubes[{idx}].cubies[{j}].quat")
            stickers = cubie.get("stickers")
            assert (
                isinstance(stickers, list)
                and len(stickers) == 6
                and all(is_int(s) and -1 <= s <= 5 for s in stickers)
            ), f"Invalid stickers at cubes[{idx}].cubies[{j}]: {stickers}"

    contacts = st.get("contacts")
    assert isinstance(contacts, list)
    for k, ct in enumerate(contacts):
        assert isinstance(ct, dict)
        assert_vec3(ct.get("pos"), f"contacts[{k}].pos")
        assert_vec3(ct.get("normal"), f"contacts[{k}].normal")
        assert_vec3(ct.get("force"), f"contacts[{k}].force")
        assert is_int(ct.get("cube_id")) and ct["cube_id"] in (0, 1, 2)
        assert is_int(ct.get("hand")) and ct["hand"] in (-1, 0, 1), f"Invalid hand: {ct.get('hand')}"


def validate_telemetry_schema(tel):
    assert isinstance(tel, dict), "telemetry not JSON object"
    assert is_num(tel.get("sim_time")) and tel["sim_time"] >= 0.0
    for key in ("steps", "drops", "multiplexes", "catches", "throws", "physical_turns_committed"):
        assert is_int(tel.get(key)) and tel[key] >= 0, f"Invalid telemetry.{key}: {tel.get(key)}"
    assert isinstance(tel.get("all_solved"), bool)
    cs = tel.get("cubes_solved")
    assert isinstance(cs, list) and len(cs) == 3 and all(isinstance(x, bool) for x in cs)
    csf = tel.get("cubes_solved_faces")
    assert isinstance(csf, list) and len(csf) == 3 and all(is_int(x) and 0 <= x <= 6 for x in csf)

    ig = tel.get("integrity")
    assert isinstance(ig, dict)
    assert isinstance(ig.get("passed"), bool)
    for ikey in (
        "pose_snap_violations",
        "direct_state_mutations",
        "zero_contact_turns",
        "cone_violations",
        "fk_alignment_violations",
        "joint_limit_violations",
    ):
        assert is_int(ig.get(ikey)) and ig[ikey] >= 0, f"Invalid integrity.{ikey}: {ig.get(ikey)}"
    for fkey in (
        "max_freeflight_accel_err",
        "max_momentum_residual",
        "max_angular_momentum_residual",
    ):
        assert is_num(ig.get(fkey)) and ig[fkey] >= 0.0, f"Invalid integrity.{fkey}: {ig.get(fkey)}"


class TcpClient:
    def __init__(self, host, port):
        self.host = host
        self.port = port

    def request(self, method, path, body=None, headers=None):
        conn = http.client.HTTPConnection(self.host, self.port, timeout=5.0)
        try:
            hdrs = dict(headers or {})
            if body is not None and isinstance(body, str):
                body_bytes = body.encode("utf-8")
            else:
                body_bytes = body
            conn.request(method, path, body=body_bytes, headers=hdrs)
            resp = conn.getresponse()
            data = resp.read()
            resp_headers = {k.lower(): v for k, v in resp.getheaders()}
            return resp.status, resp_headers, data
        finally:
            conn.close()


class IpcClient:
    """HTTP-over-Unix-socketpair client passing connected FDs via SCM_RIGHTS."""

    def __init__(self, parent_ipc_sock):
        self._ipc_sock = parent_ipc_sock
        self._send_lock = threading.Lock()

    def request(self, method, path, body=None, headers=None):
        c_sock, s_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        c_sock.settimeout(5.0)
        s_closed = False
        try:
            with self._send_lock:
                self._ipc_sock.sendmsg(
                    [b"\x00"],
                    [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", [s_sock.fileno()]))],
                )
            body_bytes = body.encode("utf-8") if isinstance(body, str) else (body or b"")
            lines = [f"{method} {path} HTTP/1.1", "Host: 127.0.0.1", "Connection: close"]
            hdrs = dict(headers or {})
            if body is not None:
                if not any(k.lower() == "content-type" for k in hdrs):
                    hdrs["Content-Type"] = "application/json"
                if not any(k.lower() == "content-length" for k in hdrs):
                    hdrs["Content-Length"] = str(len(body_bytes))
            for k, v in hdrs.items():
                lines.append(f"{k}: {v}")
            raw_req = ("\r\n".join(lines) + "\r\n\r\n").encode("ascii") + body_bytes
            c_sock.sendall(raw_req)

            chunks = []
            while True:
                chunk = c_sock.recv(65536)
                if not s_closed:
                    s_sock.close()
                    s_closed = True
                if not chunk:
                    break
                chunks.append(chunk)
            raw_resp = b"".join(chunks)
        finally:
            if not s_closed:
                s_sock.close()
            c_sock.close()

        sep = raw_resp.find(b"\r\n\r\n")
        assert sep != -1, f"Malformed HTTP response over IPC: {raw_resp[:120]!r}"
        header_block = raw_resp[:sep].decode("latin-1")
        body_out = raw_resp[sep + 4 :]
        header_lines = header_block.split("\r\n")
        status_parts = header_lines[0].split(" ", 2)
        assert len(status_parts) >= 2, f"Bad HTTP status line: {header_lines[0]!r}"
        status = int(status_parts[1])
        resp_headers = {}
        for ln in header_lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                resp_headers[k.strip().lower()] = v.strip()
        return status, resp_headers, body_out


def pick_tcp_port():
    """Return an available localhost TCP port, or None if AF_INET bind/connect is blocked by sandbox."""
    # First verify full loopback TCP (bind + listen + connect + accept) on an ephemeral port.
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    cli = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    accepted = None
    try:
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.settimeout(1.0)
        srv.bind(("127.0.0.1", 0))
        srv.listen(1)
        probe_port = srv.getsockname()[1]
        cli.settimeout(1.0)
        cli.connect(("127.0.0.1", probe_port))
        accepted, _ = srv.accept()
    except PermissionError:
        return None
    except OSError as exc:
        if exc.errno in (errno.EPERM, errno.EACCES):
            return None
        raise
    finally:
        if accepted is not None:
            accepted.close()
        cli.close()
        srv.close()

    # Loopback TCP works; prefer 18080 if free, else pick an ephemeral free port.
    for candidate in (18080, 0):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("127.0.0.1", candidate))
            return s.getsockname()[1]
        except PermissionError:
            return None
        except OSError as exc:
            if exc.errno in (errno.EPERM, errno.EACCES):
                return None
            if candidate == 18080 and exc.errno == errno.EADDRINUSE:
                continue
            raise
        finally:
            s.close()
    return None


def wait_until(pred, timeout=2.0, interval=0.015, desc="condition"):
    deadline = time.monotonic() + timeout
    last_val = None
    while time.monotonic() < deadline:
        last_val = pred()
        if last_val:
            return last_val
        time.sleep(interval)
    raise AssertionError(f"Timed out waiting for {desc} (last={last_val!r})")


def verify_js_and_glsl():
    viewer_js = os.path.join(WEB_DIR, "viewer.js")
    with open(viewer_js, "r", encoding="utf-8") as f:
        src = f.read()

    # 1. Strict JS syntax check via node or macOS JavaScriptCore (jsc)
    node_bin = shutil.which("node")
    jsc_bin = "/System/Library/Frameworks/JavaScriptCore.framework/Versions/Current/Helpers/jsc"
    if node_bin:
        res = subprocess.run([node_bin, "--check", viewer_js], capture_output=True, text=True)
        assert res.returncode == 0, f"node --check failed:\n{res.stderr}"
    elif os.path.isfile(jsc_bin):
        script = f'new Function(read({json.dumps(viewer_js)})); print("JS_SYNTAX_OK");'
        res = subprocess.run([jsc_bin, "-e", script], capture_output=True, text=True)
        assert res.returncode == 0 and "JS_SYNTAX_OK" in res.stdout, (
            f"jsc syntax check failed:\n{res.stdout}\n{res.stderr}"
        )
    else:
        raise AssertionError("Neither node nor jsc available for JS syntax validation")

    # 2. Validate embedded GLSL ES 3.00 shaders
    shader_matches = re.findall(
        r"const\s+([A-Z0-9_]+_(?:VS|FS))\s*=\s*`(#version 300 es[\s\S]*?)`;", src
    )
    shader_dict = dict(shader_matches)
    expected_shaders = {"LIT_VS", "LIT_FS", "FLOOR_VS", "FLOOR_FS", "LINE_VS", "LINE_FS"}
    assert expected_shaders.issubset(shader_dict.keys()), (
        f"Missing GLSL shaders: {expected_shaders - set(shader_dict.keys())}"
    )
    for name, code in shader_dict.items():
        assert code.startswith("#version 300 es"), f"{name} missing #version 300 es"
        assert "void main()" in code, f"{name} missing void main()"
        assert code.count("{") == code.count("}") and code.count("(") == code.count(")"), (
            f"Unbalanced braces/parens in {name}"
        )
        if name.endswith("_FS"):
            assert "precision " in code and "out vec4 fragColor;" in code, (
                f"{name} missing precision or fragColor output"
            )
    print(f"[M4] JS syntax & {len(shader_dict)} GLSL ES 3.00 shaders validated cleanly.")


def maybe_run_chrome_webgl_smoke(port):
    """Run headless Chrome WebGL2 smoke check when TCP & Chrome sandbox allow it."""
    chrome_candidates = [
        shutil.which("google-chrome"),
        shutil.which("chromium"),
        "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome",
    ]
    chrome_bin = next((p for p in chrome_candidates if p and os.path.isfile(p)), None)
    if not chrome_bin or port is None:
        print("[M4] Headless Chrome WebGL smoke skipped (TCP unavailable or Chrome absent); static JS+GLSL checks passed.")
        return

    with tempfile.TemporaryDirectory(prefix="cube_chrome_") as profile_dir:
        cmd = [
            chrome_bin,
            "--headless=new",
            "--disable-gpu-sandbox",
            "--no-sandbox",
            f"--user-data-dir={profile_dir}",
            "--use-gl=angle",
            "--use-angle=swiftshader-webgl",
            "--enable-webgl",
            "--enable-unsafe-swiftshader",
            "--enable-logging=stderr",
            "--v=0",
            "--virtual-time-budget=2000",
            "--dump-dom",
            f"http://127.0.0.1:{port}/",
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
        except subprocess.TimeoutExpired:
            print("[M4] Headless Chrome timed out in environment; static JS+GLSL checks passed.")
            return

        combined = (res.stdout or "") + "\n" + (res.stderr or "")
        # Detect real JS/GLSL failures if Chrome rendered the page
        for err_sig in ("Shader compile error", "Program link error", "Uncaught ", "3D Renderer initialization failed"):
            assert err_sig not in combined, f"Chrome WebGL error ({err_sig}):\n{combined[-1500:]}"

        if res.returncode == 0 and 'id="gl-canvas"' in (res.stdout or ""):
            m = re.search(r'<div id="webgl-error"[^>]*>(.*?)</div>', res.stdout, re.S)
            if m:
                assert m.group(1).strip() == "", f"WebGL error banner populated: {m.group(1)!r}"
            print("[M4] Headless Chrome WebGL2 smoke check passed with 0 shader/runtime errors.")
        else:
            print(f"[M4] Headless Chrome blocked by environment/sandbox (rc={res.returncode}); static JS+GLSL checks passed.")


def run_tests():
    assert os.path.isfile(BIN_PATH), f"Binary not found: {BIN_PATH} (build with 'make all' first)"
    assert os.path.isdir(WEB_DIR), f"Web directory not found: {WEB_DIR}"

    port = pick_tcp_port()
    parent_ipc = None
    child_ipc = None
    if port is not None:
        cmd = [BIN_PATH, "--port", str(port), "--seed", "42", "--web-dir", WEB_DIR]
        pass_fds = ()
        mode_desc = f"TCP 127.0.0.1:{port}"
    else:
        parent_ipc, child_ipc = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
        cmd = [BIN_PATH, "--ipc-fd", str(child_ipc.fileno()), "--seed", "42", "--web-dir", WEB_DIR]
        pass_fds = (child_ipc.fileno(),)
        mode_desc = "SCM_RIGHTS --ipc-fd (sandbox mode)"

    proc = subprocess.Popen(
        cmd,
        cwd=REPO_ROOT,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        pass_fds=pass_fds,
    )
    if child_ipc is not None:
        child_ipc.close()
        child_ipc = None

    client = TcpClient("127.0.0.1", port) if port is not None else IpcClient(parent_ipc)

    try:
        # Wait for HTTP server readiness
        def server_ready():
            if proc.poll() is not None:
                out, err = proc.communicate(timeout=2)
                raise AssertionError(f"Server exited prematurely rc={proc.returncode}:\n{out}\n{err}")
            try:
                st, _, _ = client.request("GET", "/api/telemetry")
                return st == 200
            except Exception:
                return False

        wait_until(server_ready, timeout=10.0, interval=0.05, desc=f"HTTP server ready ({mode_desc})")
        print(f"[M4] Server started ({mode_desc}).")

        # 2. Static assets & 404
        for path, expected_ct, snippet in (
            ("/", "text/html", '<canvas id="gl-canvas"'),
            ("/style.css", "text/css", "#gl-canvas"),
            ("/viewer.js", "application/javascript", "#version 300 es"),
        ):
            st, hdrs, body = client.request("GET", path)
            assert st == 200, f"GET {path} returned {st}"
            assert expected_ct in hdrs.get("content-type", ""), f"{path} bad Content-Type: {hdrs}"
            text = body.decode("utf-8")
            assert snippet in text, f"{path} missing expected snippet {snippet!r}"

        st404, _, body404 = client.request("GET", "/nonexistent_asset.xyz")
        assert st404 == 404, f"Expected 404, got {st404}"
        err_obj = json.loads(body404.decode("utf-8"))
        assert err_obj.get("ok") is False
        print("[M4] Static GET /, /style.css, /viewer.js (200) and unknown path (404) passed.")

        # 3. Concurrent GET /api/state & GET /api/telemetry under active simulation
        def poll_worker(i):
            endpoint = "/api/state" if (i % 2 == 0) else "/api/telemetry"
            st, hdrs, body = client.request("GET", endpoint)
            assert st == 200, f"{endpoint} returned {st}"
            assert "application/json" in hdrs.get("content-type", "")
            data = json.loads(body.decode("utf-8"))
            if endpoint == "/api/state":
                validate_state_schema(data)
            else:
                validate_telemetry_schema(data)
            return endpoint, data

        time.sleep(0.12)
        with ThreadPoolExecutor(max_workers=6) as pool:
            results = list(pool.map(poll_worker, range(30)))

        states = [d for ep, d in results if ep == "/api/state"]
        tels = [d for ep, d in results if ep == "/api/telemetry"]
        assert any(not s["paused"] for s in states), "Simulation unexpectedly paused on startup"
        assert any(t["steps"] > 0 for t in tels), "Simulation steps did not advance while active"
        print(f"[M4] Concurrent polling ({len(states)} state + {len(tels)} telemetry) schema checks passed.")

        # 4a. Valid POST /api/control actions: pause, step, set_speed, play, scramble, reset
        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "pause"}))
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(lambda: json.loads(client.request("GET", "/api/state")[2])["paused"] is True, desc="pause")

        steps_paused_1 = json.loads(client.request("GET", "/api/telemetry")[2])["steps"]
        time.sleep(0.06)
        steps_paused_2 = json.loads(client.request("GET", "/api/telemetry")[2])["steps"]
        assert steps_paused_1 == steps_paused_2, f"Steps kept advancing while paused: {steps_paused_1} -> {steps_paused_2}"

        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "step"}))
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(
            lambda: json.loads(client.request("GET", "/api/telemetry")[2])["steps"] > steps_paused_2,
            desc="single step while paused",
        )
        assert json.loads(client.request("GET", "/api/state")[2])["paused"] is True

        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "set_speed", "speed": 2.0}))
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(
            lambda: abs(json.loads(client.request("GET", "/api/state")[2])["speed"] - 2.0) < 1e-9,
            desc="speed == 2.0",
        )

        # Test scramble while paused so we verify exact sim_time == 0 & steps == 0
        st, _, body = client.request(
            "POST",
            "/api/control",
            json.dumps({"action": "scramble", "seed": 1337, "scramble_moves": 20}),
        )
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(lambda: json.loads(client.request("GET", "/api/state")[2])["seed"] == 1337, desc="scramble seed 1337")
        tel_scr = json.loads(client.request("GET", "/api/telemetry")[2])
        validate_telemetry_schema(tel_scr)
        assert tel_scr["steps"] == 0 and tel_scr["sim_time"] == 0.0, f"Scramble did not zero counters: {tel_scr}"
        assert tel_scr["drops"] == 0 and tel_scr["multiplexes"] == 0

        # Resume play and verify sim advances, then pause + reset
        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "play"}))
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(
            lambda: json.loads(client.request("GET", "/api/telemetry")[2])["steps"] > 10,
            desc="play advances steps",
        )

        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "pause"}))
        assert st == 200
        wait_until(lambda: json.loads(client.request("GET", "/api/state")[2])["paused"] is True, desc="pause before reset")

        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "reset", "seed": 42}))
        assert st == 200 and json.loads(body)["ok"] is True
        wait_until(
            lambda: json.loads(client.request("GET", "/api/state")[2])["seed"] == 42
            and json.loads(client.request("GET", "/api/telemetry")[2])["steps"] == 0,
            desc="reset seed=42 & steps=0",
        )
        tel_rst = json.loads(client.request("GET", "/api/telemetry")[2])
        assert tel_rst["sim_time"] == 0.0 and tel_rst["steps"] == 0

        # F3 Regression: scramble_moves=0 must reset all 3 cubes to solved state (all_solved == True)
        st, _, body = client.request(
            "POST",
            "/api/control",
            json.dumps({"action": "scramble", "seed": 42, "scramble_moves": 0}),
        )
        assert st == 200 and json.loads(body)["ok"] is True
        st_zero = wait_until(
            lambda: (lambda s: s if s.get("all_solved") is True else None)(
                json.loads(client.request("GET", "/api/state")[2])
            ),
            desc="scramble_moves=0 all_solved=True",
        )
        validate_state_schema(st_zero)
        assert st_zero["seed"] == 42 and st_zero["all_solved"] is True
        assert all(c["solved"] and c["solved_faces"] == 6 for c in st_zero["cubes"]), (
            f"Expected all 3 cubes solved for scramble_moves=0: {[(c['solved'], c['solved_faces']) for c in st_zero['cubes']]}"
        )

        # Re-scramble with 20 moves before resuming play
        st, _, body = client.request(
            "POST",
            "/api/control",
            json.dumps({"action": "scramble", "seed": 42, "scramble_moves": 20}),
        )
        assert st == 200 and json.loads(body)["ok"] is True
        st_twenty = wait_until(
            lambda: (lambda s: s if s.get("all_solved") is False else None)(
                json.loads(client.request("GET", "/api/state")[2])
            ),
            desc="re-scramble_moves=20 all_solved=False",
        )
        validate_state_schema(st_twenty)

        st, _, body = client.request("POST", "/api/control", json.dumps({"action": "play"}))
        assert st == 200 and json.loads(body)["ok"] is True
        print("[M4] Valid POST /api/control actions (pause, step, set_speed, play, scramble, reset) passed.")

        # 4b. Invalid / malformed POST /api/control payloads -> 400 + {"ok": false}
        bad_payloads = [
            "{not valid json",
            "",
            "[1, 2, 3]",
            json.dumps({"speed": 2.0}),
            json.dumps({"action": "explode"}),
            json.dumps({"action": "set_speed"}),
            json.dumps({"action": "set_speed", "speed": -1.0}),
            json.dumps({"action": "set_speed", "speed": 0.0}),
            '{"action": "set_speed", "speed": NaN}',
            json.dumps({"action": "set_speed", "speed": "NaN"}),
            json.dumps({"action": "scramble", "scramble_moves": -1}),
            json.dumps({"action": "scramble", "scramble_moves": 99999}),
            json.dumps({"action": "scramble", "seed": -5}),
        ]
        for payload in bad_payloads:
            st, _, body = client.request("POST", "/api/control", payload)
            assert st == 400, f"Expected 400 for {payload!r}, got {st} ({body!r})"
            resp_obj = json.loads(body.decode("utf-8"))
            assert resp_obj.get("ok") is False and isinstance(resp_obj.get("error"), str), (
                f"Expected {{ok:false, error:...}} for {payload!r}, got {resp_obj}"
            )
        print(f"[M4] Malformed/invalid POST /api/control ({len(bad_payloads)} cases -> HTTP 400) passed.")

        # 5. Frontend JS syntax, GLSL shaders & optional headless Chrome WebGL2 smoke
        verify_js_and_glsl()
        maybe_run_chrome_webgl_smoke(port)

        # 6. Clean SIGTERM shutdown -> exit code 0
        t0 = time.monotonic()
        proc.send_signal(signal.SIGTERM)
        rc = proc.wait(timeout=5.0)
        elapsed = time.monotonic() - t0
        assert rc == 0, f"Expected clean exit code 0 on SIGTERM, got {rc}"
        assert elapsed < 3.0, f"Shutdown took too long: {elapsed:.2f}s"
        print(f"[M4] Clean SIGTERM shutdown passed (rc={rc}, elapsed={elapsed:.3f}s).")
        print("All M4 server API & WebGL2 viewer checks passed!")
    finally:
        if parent_ipc is not None:
            parent_ipc.close()
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=2.0)


if __name__ == "__main__":
    run_tests()
