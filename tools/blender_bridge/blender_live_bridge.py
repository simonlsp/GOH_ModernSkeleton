bl_info = {
    "name": "GOH Live Bridge (Dev Only)",
    "author": "GOH_NEW_SKE",
    "version": (0, 1, 0),
    "blender": (4, 0, 0),
    "location": "View3D > Sidebar > GOH Bridge",
    "description": "Temporary localhost HTTP bridge for live inspecting and editing Blender scenes during development.",
    "category": "Development",
}

import atexit
import contextlib
import io
import json
import queue
import sys
import threading
import time
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import bpy
from bpy.props import BoolProperty, IntProperty, StringProperty

_TASK_QUEUE: "queue.Queue[tuple[dict, threading.Event]]" = queue.Queue()
_SERVER: ThreadingHTTPServer | None = None
_SERVER_THREAD: threading.Thread | None = None
_SERVER_PORT: int = 9876
_LAST_STATUS: str = "Idle"
_LAST_TIME: str = "-"


class _BridgeHandler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        # Suppress noisy console logs per HTTP request.
        return

    def _send_json(self, status_code: int, payload: dict):
        body = json.dumps(payload, ensure_ascii=False, default=str).encode("utf-8")
        self.send_response(status_code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/ping":
            res = _dispatch_to_main({"op": "ping"}, timeout=10.0)
            self._send_json(200 if res.get("ok") else 500, res)
            return
        self._send_json(404, {"ok": False, "error": f"Unknown GET path: {self.path}"})

    def do_POST(self):
        if self.path != "/exec":
            self._send_json(404, {"ok": False, "error": f"Unknown POST path: {self.path}"})
            return

        length = int(self.headers.get("Content-Length", "0") or "0")
        raw = self.rfile.read(length) if length > 0 else b"{}"
        try:
            req = json.loads(raw.decode("utf-8"))
        except Exception as exc:
            self._send_json(400, {"ok": False, "error": f"Invalid JSON: {exc}"})
            return

        timeout = float(req.get("timeout", 60.0))
        req["op"] = "exec"
        res = _dispatch_to_main(req, timeout=timeout)
        self._send_json(200 if res.get("ok") else 500, res)


def _dispatch_to_main(task: dict, timeout: float = 60.0) -> dict:
    done = threading.Event()
    envelope = {"task": task, "response": None}
    _TASK_QUEUE.put((envelope, done))
    if not done.wait(timeout=timeout):
        return {
            "ok": False,
            "error": f"Timed out after {timeout}s waiting for Blender main thread.",
        }
    return envelope["response"] or {"ok": False, "error": "Empty response from main thread."}


def _execute_task_on_main(task: dict) -> dict:
    global _LAST_STATUS, _LAST_TIME
    op = task.get("op")
    _LAST_TIME = time.strftime("%H:%M:%S")

    if op == "ping":
        _LAST_STATUS = "Ping OK"
        active_obj = bpy.context.active_object
        return {
            "ok": True,
            "blender_version": list(bpy.app.version),
            "blender_version_string": bpy.app.version_string,
            "blend_file": bpy.data.filepath or "<unsaved>",
            "mode": getattr(bpy.context, "mode", None),
            "active_object": active_obj.name if active_obj else None,
            "objects_count": len(bpy.data.objects),
        }

    if op == "exec":
        code = task.get("code")
        file_path = task.get("file")
        args = task.get("args") or {}
        workspace = task.get("workspace")
        read_only = bool(task.get("read_only", False))
        undo_message = task.get("undo_message") or "GOH Bridge Script"

        if not code and not file_path:
            _LAST_STATUS = "Error: missing code/file"
            return {"ok": False, "error": "Provide either 'code' or 'file'."}

        if file_path:
            try:
                with open(file_path, "r", encoding="utf-8") as f:
                    code = f.read()
            except Exception as exc:
                _LAST_STATUS = f"Read file failed"
                return {"ok": False, "error": f"Failed to read '{file_path}': {exc}"}

        if workspace and workspace not in sys.path:
            sys.path.insert(0, workspace)

        if not read_only:
            try:
                bpy.ops.ed.undo_push(message=f"Before {undo_message}")
            except Exception:
                pass

        stdout_buf = io.StringIO()
        stderr_buf = io.StringIO()
        ns = {
            "__name__": "__goh_bridge__",
            "bpy": bpy,
            "ARGS": args,
            "WORKSPACE": workspace,
            "RESULT": None,
        }

        try:
            with contextlib.redirect_stdout(stdout_buf), contextlib.redirect_stderr(stderr_buf):
                compiled = compile(code, file_path or "<bridge_exec>", "exec")
                exec(compiled, ns, ns)
            if not read_only:
                try:
                    bpy.ops.ed.undo_push(message=undo_message)
                except Exception:
                    pass
            _LAST_STATUS = f"OK ({'RO' if read_only else 'RW'})"
            return {
                "ok": True,
                "stdout": stdout_buf.getvalue(),
                "stderr": stderr_buf.getvalue(),
                "result": ns.get("RESULT"),
            }
        except Exception:
            _LAST_STATUS = "Script Error"
            return {
                "ok": False,
                "stdout": stdout_buf.getvalue(),
                "stderr": stderr_buf.getvalue(),
                "traceback": traceback.format_exc(),
            }

    return {"ok": False, "error": f"Unsupported op: {op}"}


def _poll_queue():
    processed = 0
    while processed < 8:
        try:
            envelope, done = _TASK_QUEUE.get_nowait()
        except queue.Empty:
            break
        try:
            envelope["response"] = _execute_task_on_main(envelope["task"])
        except Exception:
            envelope["response"] = {"ok": False, "traceback": traceback.format_exc()}
        finally:
            done.set()
            processed += 1
    return 0.05


def start_server(port: int = 9876) -> tuple[bool, str]:
    global _SERVER, _SERVER_THREAD, _SERVER_PORT, _LAST_STATUS
    if _SERVER is not None:
        return True, f"Already running on 127.0.0.1:{_SERVER_PORT}"

    try:
        server = ThreadingHTTPServer(("127.0.0.1", port), _BridgeHandler)
    except OSError as exc:
        _LAST_STATUS = f"Bind failed: {exc}"
        return False, f"Failed to bind 127.0.0.1:{port}: {exc}"

    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, name="GOH_Bridge_HTTP", daemon=True)
    thread.start()

    _SERVER = server
    _SERVER_THREAD = thread
    _SERVER_PORT = port
    _LAST_STATUS = f"Listening :{port}"

    if not bpy.app.timers.is_registered(_poll_queue):
        bpy.app.timers.register(_poll_queue, first_interval=0.05, persistent=True)

    return True, f"Started on 127.0.0.1:{port}"


def stop_server():
    global _SERVER, _SERVER_THREAD, _LAST_STATUS
    if bpy.app.timers.is_registered(_poll_queue):
        try:
            bpy.app.timers.unregister(_poll_queue)
        except Exception:
            pass

    if _SERVER is not None:
        try:
            _SERVER.shutdown()
            _SERVER.server_close()
        except Exception:
            pass
        _SERVER = None
        _SERVER_THREAD = None
    _LAST_STATUS = "Stopped"


class GOHBridgePreferences(bpy.types.AddonPreferences):
    bl_idname = __name__

    port: IntProperty(
        name="Port",
        description="Localhost TCP port for the development bridge",
        default=9876,
        min=1024,
        max=65535,
    )
    auto_start: BoolProperty(
        name="Auto-start on Add-on Enable",
        default=True,
    )

    def draw(self, context):
        layout = self.layout
        layout.prop(self, "port")
        layout.prop(self, "auto_start")


class GOH_OT_BridgeStart(bpy.types.Operator):
    bl_idname = "goh_bridge.start"
    bl_label = "Start Bridge Server"

    def execute(self, context):
        prefs = context.preferences.addons.get(__name__)
        port = prefs.preferences.port if prefs else 9876
        ok, msg = start_server(port)
        self.report({"INFO" if ok else "ERROR"}, msg)
        return {"FINISHED"}


class GOH_OT_BridgeStop(bpy.types.Operator):
    bl_idname = "goh_bridge.stop"
    bl_label = "Stop Bridge Server"

    def execute(self, context):
        stop_server()
        self.report({"INFO"}, "GOH Live Bridge stopped")
        return {"FINISHED"}


class GOH_PT_BridgePanel(bpy.types.Panel):
    bl_label = "GOH Live Bridge"
    bl_idname = "GOH_PT_bridge_panel"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "GOH Bridge"

    def draw(self, context):
        layout = self.layout
        running = _SERVER is not None
        box = layout.box()
        if running:
            box.label(text=f"Status: Running (127.0.0.1:{_SERVER_PORT})", icon="CHECKMARK")
            box.operator("goh_bridge.stop", icon="PAUSE")
        else:
            box.label(text="Status: Stopped", icon="X")
            box.operator("goh_bridge.start", icon="PLAY")

        col = layout.column(align=True)
        col.label(text=f"Last Event: {_LAST_STATUS}")
        col.label(text=f"Last Time: {_LAST_TIME}")


_CLASSES = (
    GOHBridgePreferences,
    GOH_OT_BridgeStart,
    GOH_OT_BridgeStop,
    GOH_PT_BridgePanel,
)


def register():
    for cls in _CLASSES:
        bpy.utils.register_class(cls)
    prefs = bpy.context.preferences.addons.get(__name__)
    auto_start = prefs.preferences.auto_start if prefs else True
    port = prefs.preferences.port if prefs else 9876
    if auto_start:
        start_server(port)


def unregister():
    stop_server()
    for cls in reversed(_CLASSES):
        bpy.utils.unregister_class(cls)


atexit.register(stop_server)
