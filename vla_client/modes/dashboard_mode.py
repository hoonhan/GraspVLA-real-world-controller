from ..utils.cameras import Camera

import controllers
import cv2
import io
import PIL.Image
import queue
import sqlite3
import threading
import time
from datetime import datetime, timezone

import numpy as np
import rospy
import tf2_ros
import transforms3d as t3d
import zmq
from flask import Flask, Response, jsonify, request


def utc_now_iso():
    return datetime.now(timezone.utc).isoformat()


class CommandHistoryStore:
    def __init__(self, db_path):
        self.db_path = db_path
        self.lock = threading.RLock()
        self.conn = sqlite3.connect(self.db_path, check_same_thread=False)
        self.conn.row_factory = sqlite3.Row
        self._init_table()
        self.mark_incomplete_as_interrupted()

    def _init_table(self):
        with self.lock:
            self.conn.execute(
                """
                CREATE TABLE IF NOT EXISTS command_history (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    object_name TEXT NOT NULL,
                    instruction TEXT NOT NULL,
                    status TEXT NOT NULL,
                    attempts INTEGER NOT NULL DEFAULT 0,
                    success INTEGER,
                    created_at TEXT NOT NULL,
                    started_at TEXT,
                    ended_at TEXT,
                    note TEXT
                )
                """
            )
            self.conn.commit()

    def mark_incomplete_as_interrupted(self):
        with self.lock:
            self.conn.execute(
                """
                UPDATE command_history
                SET status = ?, ended_at = ?, note = COALESCE(note, ?)
                WHERE status IN ('queued', 'running')
                """,
                ("interrupted", utc_now_iso(), "client restarted"),
            )
            self.conn.commit()

    def create_command(self, object_name, instruction):
        with self.lock:
            cur = self.conn.execute(
                """
                INSERT INTO command_history
                    (object_name, instruction, status, attempts, success, created_at)
                VALUES (?, ?, 'queued', 0, NULL, ?)
                """,
                (object_name, instruction, utc_now_iso()),
            )
            self.conn.commit()
            return int(cur.lastrowid)

    def set_running(self, cmd_id):
        with self.lock:
            self.conn.execute(
                """
                UPDATE command_history
                SET status = 'running', started_at = ?
                WHERE id = ?
                """,
                (utc_now_iso(), cmd_id),
            )
            self.conn.commit()

    def set_attempts(self, cmd_id, attempts):
        with self.lock:
            self.conn.execute(
                "UPDATE command_history SET attempts = ? WHERE id = ?",
                (int(attempts), cmd_id),
            )
            self.conn.commit()

    def set_finished(self, cmd_id, status, success, note=None):
        with self.lock:
            self.conn.execute(
                """
                UPDATE command_history
                SET status = ?, success = ?, ended_at = ?, note = ?
                WHERE id = ?
                """,
                (status, int(bool(success)), utc_now_iso(), note, cmd_id),
            )
            self.conn.commit()

    def get_history(self, limit=200):
        with self.lock:
            rows = self.conn.execute(
                """
                SELECT id, object_name, instruction, status, attempts, success,
                       created_at, started_at, ended_at, note
                FROM command_history
                ORDER BY id DESC
                LIMIT ?
                """,
                (int(limit),),
            ).fetchall()
        return [dict(r) for r in rows]

    def delete_command(self, cmd_id):
        with self.lock:
            cur = self.conn.execute("DELETE FROM command_history WHERE id = ?", (cmd_id,))
            self.conn.commit()
        return cur.rowcount > 0


class DashboardMode:
    LINK_FRAMES = [
        "panda_link0",
        "panda_link1",
        "panda_link2",
        "panda_link3",
        "panda_link4",
        "panda_link5",
        "panda_link6",
        "panda_link7",
        "panda_link8",
        "panda_hand",
        "panda_EE",
        "panda_leftfinger",
        "panda_rightfinger",
    ]
    LINK_EDGES = [
        ("panda_link0", "panda_link1"),
        ("panda_link1", "panda_link2"),
        ("panda_link2", "panda_link3"),
        ("panda_link3", "panda_link4"),
        ("panda_link4", "panda_link5"),
        ("panda_link5", "panda_link6"),
        ("panda_link6", "panda_link7"),
        ("panda_link7", "panda_link8"),
        ("panda_link8", "panda_hand"),
        ("panda_hand", "panda_EE"),
        ("panda_hand", "panda_leftfinger"),
        ("panda_hand", "panda_rightfinger"),
    ]

    def __init__(self, args):
        self.args = args
        self.front_camera = Camera(args.front_camera)
        self.side_camera = Camera(args.side_camera)

        self.blocking = self.args.controller == "blocking"
        self.robot_controller = controllers.FrankaROSController(
            "logical" if self.blocking else "physical", args.extented_finger
        )

        self.command_queue = queue.Queue()
        self.history_store = CommandHistoryStore(args.history_db)

        self.current_lock = threading.RLock()
        self.current_command = None
        self.stop_current = False
        self.cancelled_lock = threading.RLock()
        self.cancelled_command_ids = set()

        self.frame_lock = threading.RLock()
        self.latest_frames = {"front": None, "side": None}
        self.latest_bboxes = {"front": None, "side": None}

        self.context = zmq.Context()
        self.socket = self.context.socket(zmq.REQ)
        self.socket.connect(f"tcp://{args.server_ip}:{args.server_port}")
        self.socket_lock = threading.RLock()

        self.camera_thread = threading.Thread(target=self._camera_loop, daemon=True)
        self.worker_thread = threading.Thread(target=self._worker_loop, daemon=True)
        self.camera_thread.start()
        self.worker_thread.start()

        self.app = Flask(__name__)
        self._register_routes()

    def run(self):
        print(
            f"Dashboard started at http://{self.args.dashboard_host}:{self.args.dashboard_port}"
        )
        self.app.run(
            host=self.args.dashboard_host,
            port=self.args.dashboard_port,
            threaded=True,
            use_reloader=False,
        )

    def _register_routes(self):
        @self.app.route("/", methods=["GET"])
        def index():
            return Response(self._render_html(), mimetype="text/html")

        @self.app.route("/api/command", methods=["POST"])
        def submit_command():
            payload = request.get_json(silent=True) or {}
            object_name = str(payload.get("object_name", "")).strip()
            if not object_name:
                return jsonify({"ok": False, "error": "object_name is required"}), 400

            instruction = f"pick up {object_name}"
            cmd_id = self.history_store.create_command(object_name, instruction)
            self.command_queue.put(
                {"id": cmd_id, "object_name": object_name, "instruction": instruction}
            )
            return jsonify({"ok": True, "id": cmd_id})

        @self.app.route("/api/stop", methods=["POST"])
        def stop_command():
            with self.current_lock:
                if self.current_command is None:
                    return jsonify({"ok": False, "error": "no running command"}), 400
                self.stop_current = True
            return jsonify({"ok": True})

        @self.app.route("/api/history", methods=["GET"])
        def history():
            return jsonify({"ok": True, "items": self.history_store.get_history()})

        @self.app.route("/api/history/<int:cmd_id>", methods=["DELETE"])
        def delete_history(cmd_id):
            with self.current_lock:
                if self.current_command is not None and self.current_command["id"] == cmd_id:
                    return (
                        jsonify(
                            {
                                "ok": False,
                                "error": "cannot delete currently running command",
                            }
                        ),
                        409,
                    )
            ok = self.history_store.delete_command(cmd_id)
            if not ok:
                return jsonify({"ok": False, "error": "not found"}), 404
            with self.cancelled_lock:
                self.cancelled_command_ids.add(cmd_id)
            return jsonify({"ok": True})

        @self.app.route("/api/state", methods=["GET"])
        def state():
            return jsonify(self._build_state())

        @self.app.route("/stream/<string:camera_name>", methods=["GET"])
        def camera_stream(camera_name):
            if camera_name not in ["front", "side"]:
                return jsonify({"ok": False, "error": "invalid camera"}), 404
            return Response(
                self._camera_stream_generator(camera_name),
                mimetype="multipart/x-mixed-replace; boundary=frame",
            )

    def _camera_loop(self):
        while not rospy.is_shutdown():
            try:
                front = self.front_camera.get_frame()
                side = self.side_camera.get_frame()
                with self.frame_lock:
                    self.latest_frames["front"] = front
                    self.latest_frames["side"] = side
            except Exception as exc:
                print(f"camera loop error: {exc}")
                time.sleep(0.1)

    def _worker_loop(self):
        while True:
            command = self.command_queue.get()
            if command is None:
                return
            with self.cancelled_lock:
                if command["id"] in self.cancelled_command_ids:
                    self.cancelled_command_ids.remove(command["id"])
                    continue
            try:
                self._execute_command(command)
            except Exception as exc:
                print(f"command execution error: {exc}")
                self.history_store.set_finished(
                    command["id"], status="failed", success=False, note=str(exc)
                )
                with self.current_lock:
                    self.current_command = None
                    self.stop_current = False
                with self.frame_lock:
                    self.latest_bboxes["front"] = None
                    self.latest_bboxes["side"] = None

    def _execute_command(self, command):
        cmd_id = command["id"]
        instruction = command["instruction"]

        with self.current_lock:
            self.current_command = {
                "id": cmd_id,
                "object_name": command["object_name"],
                "instruction": instruction,
                "attempts": 0,
                "status": "running",
            }
            self.stop_current = False

        self._goto_init()
        self.robot_controller.reset_history()
        self.history_store.set_running(cmd_id)

        attempts = 0
        last_close_z = None
        step_count = 0
        success = False
        note = None

        while not rospy.is_shutdown():
            with self.current_lock:
                if self.stop_current:
                    note = "stopped from dashboard"
                    break

            step_count += 1
            if step_count > self.args.max_steps_per_command:
                note = "max steps reached"
                break

            if self.robot_controller.busy:
                time.sleep(0.05)
                continue

            self.robot_controller.abnormal = False

            front_rgb, side_rgb = self._wait_latest_frames()

            prev_eef_pose = self.robot_controller.get_eef_pose(0.3)
            eef_pose = self.robot_controller.get_eef_pose()

            message = {
                "text": instruction,
                "front_view_image": [self._compress_image(front_rgb)],
                "side_view_image": [self._compress_image(side_rgb)],
                "proprio_array": [prev_eef_pose, prev_eef_pose, prev_eef_pose, eef_pose],
                "compressed": True,
            }

            request_begin = time.time()
            with self.socket_lock:
                self.socket.send_pyobj(message)
                response = self.socket.recv_pyobj()
            print("-" * 40)
            print("observation sent...")
            print(f"current request costs {time.time() - request_begin:.2f}s")

            if response.get("info") != "success":
                note = f"server invalid response: {response}"
                break

            debug = response.get("debug", {})
            if "pose" in debug:
                self.robot_controller.update_tf("grasp_pose", debug["pose"][0], debug["pose"][1])
            with self.frame_lock:
                if debug.get("bbox") is not None:
                    self.latest_bboxes["front"] = (debug["bbox"][0], (224, 224))
                    self.latest_bboxes["side"] = (debug["bbox"][1], (224, 224))
                else:
                    self.latest_bboxes["front"] = None
                    self.latest_bboxes["side"] = None

            delta_actions = response["result"]
            current_position = eef_pose[:3]
            current_orientation_mat = t3d.euler.euler2mat(*eef_pose[3:6])
            abs_actions = []
            cnt = 0
            for action in delta_actions:
                if action[6] not in [-1.0, 0.0, 1.0]:
                    raise RuntimeError("gripper actions are not quantized")
                target_position = current_position + action[:3]
                target_orientation_mat = (
                    t3d.euler.euler2mat(*action[3:6]) @ current_orientation_mat
                )
                abs_actions.append((target_position, target_orientation_mat, action[6]))
                self.robot_controller.update_tf(
                    "target_" + str(cnt),
                    abs_actions[cnt][0],
                    t3d.euler.mat2euler(abs_actions[cnt][1]),
                )
                cnt += 1
                current_position = target_position
                current_orientation_mat = target_orientation_mat

            new_attempt = self._is_new_grasp_attempt(delta_actions)
            if new_attempt:
                attempts += 1
                self.history_store.set_attempts(cmd_id, attempts)
                with self.current_lock:
                    if self.current_command is not None:
                        self.current_command["attempts"] = attempts
                last_close_z = float(eef_pose[2])
                print(f"grasp attempt #{attempts}")

            try:
                self.execute_waypoints_and_wait(abs_actions, timeout=2 if self.blocking else 0)
            except RuntimeError:
                continue

            if (
                last_close_z is not None
                and self._object_is_held_after_lift(last_close_z)
            ):
                success = True
                note = "object held after lift"
                break

            if attempts >= self.args.max_grasp_attempts:
                note = "max grasp attempts reached"
                break

        with self.frame_lock:
            self.latest_bboxes["front"] = None
            self.latest_bboxes["side"] = None

        if self.args.automatically_put_down and self.robot_controller.gripper_status == "close":
            self._try_put_down()

        if success:
            status = "succeeded"
        else:
            with self.current_lock:
                status = "stopped" if self.stop_current else "failed"
        self.history_store.set_finished(cmd_id, status=status, success=success, note=note)

        with self.current_lock:
            self.current_command = None
            self.stop_current = False

    def _wait_latest_frames(self):
        while not rospy.is_shutdown():
            with self.frame_lock:
                front = self.latest_frames["front"]
                side = self.latest_frames["side"]
            if front is not None and side is not None:
                return front.copy(), side.copy()
            time.sleep(0.02)
        raise RuntimeError("ROS shutdown")

    def _camera_stream_generator(self, camera_name):
        while True:
            with self.frame_lock:
                frame = self.latest_frames.get(camera_name)
                bbox = self.latest_bboxes.get(camera_name)
            if frame is None:
                time.sleep(0.05)
                continue

            draw = cv2.cvtColor(frame.copy(), cv2.COLOR_RGB2BGR)
            self._draw_center_cross(draw)
            if bbox is not None:
                draw = self._draw_bbox(draw, *bbox)

            ok, jpg = cv2.imencode(".jpg", draw, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                time.sleep(0.02)
                continue
            data = jpg.tobytes()
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n\r\n" + data + b"\r\n"
            )
            time.sleep(0.03)

    def _draw_center_cross(self, frame):
        cross_length = 30
        h, w = frame.shape[:2]
        cv2.line(
            frame,
            (w // 2 - cross_length, h // 2),
            (w // 2 + cross_length, h // 2),
            color=(0, 255, 0),
            thickness=1,
        )
        cv2.line(
            frame,
            (w // 2, h // 2 - cross_length),
            (w // 2, h // 2 + cross_length),
            color=(0, 255, 0),
            thickness=1,
        )

    def _draw_bbox(self, frame, bbox, image_size):
        original_size = np.array(frame.shape[:2], dtype=np.float32)
        image_size = np.array(image_size, dtype=np.float32)
        scale = np.array([original_size[1] / image_size[0], original_size[0] / image_size[1]])
        bbox = np.array(bbox, dtype=np.float32)
        x1 = int(bbox[0] * scale[0])
        y1 = int(bbox[1] * scale[1])
        x2 = int(bbox[2] * scale[0])
        y2 = int(bbox[3] * scale[1])
        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
        return frame

    def _build_state(self):
        running = None
        with self.current_lock:
            if self.current_command is not None:
                running = dict(self.current_command)

        robot = {
            "mode": None,
            "gripper_status": None,
            "gripper_width": None,
            "eef_pose": None,
            "links": {},
            "edges": self.LINK_EDGES,
        }

        try:
            robot["mode"] = int(self.robot_controller.robot_mode)
            robot["gripper_status"] = self.robot_controller.gripper_status
            robot["gripper_width"] = float(self.robot_controller.get_eef_width())
            robot["eef_pose"] = [float(x) for x in self.robot_controller.get_eef_pose()]
            robot["links"] = self._get_link_positions()
        except Exception:
            pass

        return {
            "ok": True,
            "running": running,
            "queue_length": int(self.command_queue.qsize()),
            "robot": robot,
        }

    def _get_link_positions(self):
        links = {"panda_link0": [0.0, 0.0, 0.0]}
        tf_buffer = self.robot_controller.tf_buffer
        for frame_id in self.LINK_FRAMES:
            if frame_id == "panda_link0":
                continue
            try:
                trans = tf_buffer.lookup_transform(
                    self.robot_controller.BASE_FRAME_ID,
                    frame_id,
                    rospy.Time(0),
                    rospy.Duration(0.05),
                )
                links[frame_id] = [
                    float(trans.transform.translation.x),
                    float(trans.transform.translation.y),
                    float(trans.transform.translation.z),
                ]
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                continue
        return links

    def _is_new_grasp_attempt(self, delta_actions):
        next_gripper_state = self.robot_controller.gripper_status
        for action in delta_actions:
            ga = action[6]
            if ga == -1.0:
                if next_gripper_state != "close":
                    return True
                return False
            if ga == 1.0:
                next_gripper_state = "open"
        return False

    def _object_is_held_after_lift(self, close_z):
        eef_pose = self.robot_controller.get_eef_pose()
        eef_width = self.robot_controller.get_eef_width()
        lifted = (eef_pose[2] - close_z) >= self.args.success_lift_delta
        held = eef_width >= self.args.hold_width_threshold
        closed = self.robot_controller.gripper_status == "close"
        return bool(lifted and held and closed)

    def execute_waypoints_and_wait(self, waypoints, timeout):
        self.robot_controller.execute_waypoints(waypoints)
        if timeout == 0:
            return
        try:
            self.robot_controller.wait_for_reach(0.005, 5 / 180 * np.pi, timeout=timeout)
        except TimeoutError as exc:
            print(f"controller timeout: {exc}")

    def _goto_init(self):
        while True:
            try:
                self.robot_controller.move_gripper("open")
                break
            except RuntimeError:
                pass

        init_pos = [0.36307235, -0.00142398, 0.48912046]
        init_ori_mat = t3d.euler.euler2mat(-np.pi, 0.0, np.pi / 4)
        while True:
            try:
                self.execute_waypoints_and_wait([(init_pos, init_ori_mat, 1)], timeout=2)
                break
            except RuntimeError:
                pass

    def _try_put_down(self):
        eef_pose = self.robot_controller.get_eef_pose()
        current_position = eef_pose[:3]
        current_orientation_mat = t3d.euler.euler2mat(*eef_pose[3:6])
        try:
            self.execute_waypoints_and_wait(
                [([*current_position[:2], current_position[2] - 0.10], current_orientation_mat, 0)],
                timeout=2,
            )
        except RuntimeError:
            pass

    def _compress_image(self, image):
        bytes_io = io.BytesIO()
        PIL.Image.fromarray(image).save(bytes_io, format="JPEG")
        return bytes_io.getvalue()

    def _render_html(self):
        return """
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>FR3 GraspVLA Dashboard</title>
  <style>
    :root {
      --bg: #f2f4f7;
      --card: #ffffff;
      --ink: #0f1720;
      --muted: #4a5565;
      --accent: #0f766e;
      --warn: #9a3412;
      --ok: #166534;
      --border: #d7dee7;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: "IBM Plex Sans", "Segoe UI", sans-serif;
      color: var(--ink);
      background: radial-gradient(circle at 20% 0%, #e8f4f1, #f2f4f7 45%);
    }
    .wrap { max-width: 1480px; margin: 0 auto; padding: 18px; }
    .title {
      display: flex; justify-content: space-between; align-items: center;
      margin-bottom: 12px;
    }
    .title h1 { margin: 0; font-size: 22px; }
    .title .sub { color: var(--muted); font-size: 13px; }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 12px;
      box-shadow: 0 10px 20px rgba(15, 23, 32, 0.05);
    }
    .controls {
      padding: 14px; display: flex; gap: 10px; align-items: center; flex-wrap: wrap;
      margin-bottom: 12px;
    }
    input[type=text] {
      border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px;
      min-width: 280px; font-size: 14px;
    }
    button {
      border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px;
      font-size: 14px; cursor: pointer; background: #fff;
    }
    button.primary { background: var(--accent); border-color: var(--accent); color: #fff; }
    button.danger { background: #fff7ed; border-color: #fdba74; color: var(--warn); }
    .panels {
      display: grid; gap: 12px;
      grid-template-columns: 1fr 1fr 1fr;
      margin-bottom: 12px;
    }
    .panel {
      padding: 10px;
    }
    .panel h3 { margin: 0 0 8px; font-size: 14px; color: var(--muted); }
    .camera {
      width: 100%; aspect-ratio: 1/1; object-fit: cover;
      border-radius: 10px; border: 1px solid var(--border); background: #0b1220;
    }
    #robotCanvas {
      width: 100%; height: auto; aspect-ratio: 4 / 4;
      border-radius: 10px; border: 1px solid var(--border); background: #f7fafb;
    }
    .robotMeta {
      margin-top: 8px; font-size: 12px; color: var(--muted);
      display: grid; gap: 4px;
    }
    table { width: 100%; border-collapse: collapse; font-size: 13px; }
    th, td { border-bottom: 1px solid var(--border); padding: 8px; text-align: left; }
    th { color: var(--muted); font-weight: 600; }
    .status { font-weight: 600; }
    .status.running { color: #9a3412; }
    .status.succeeded { color: var(--ok); }
    .status.failed, .status.interrupted, .status.stopped { color: #991b1b; }
    .history { padding: 10px; }
    @media (max-width: 1180px) {
      .panels { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="title">
      <h1>FR3 GraspVLA Dashboard</h1>
      <div class="sub">Browser demo panel</div>
    </div>

    <div class="card controls">
      <form id="commandForm" style="display:flex; gap:10px; align-items:center; flex-wrap:wrap;">
        <label for="objectName">Object name</label>
        <input id="objectName" type="text" placeholder="e.g. banana" autocomplete="off" />
        <button class="primary" type="submit">Run Command</button>
      </form>
      <button id="stopBtn" class="danger" type="button">Stop Running</button>
      <span id="runMeta" style="color:var(--muted); font-size:12px;"></span>
    </div>

    <div class="panels">
      <div class="card panel">
        <h3>Front Camera</h3>
        <img class="camera" src="/stream/front" alt="front camera" />
      </div>
      <div class="card panel">
        <h3>FR3 Live Kinematics (TF-based)</h3>
        <canvas id="robotCanvas" width="560" height="560"></canvas>
        <div id="robotMeta" class="robotMeta"></div>
      </div>
      <div class="card panel">
        <h3>Side Camera</h3>
        <img class="camera" src="/stream/side" alt="side camera" />
      </div>
    </div>

    <div class="card history">
      <h3 style="margin:0 0 8px; color:var(--muted);">Command History</h3>
      <table>
        <thead>
          <tr>
            <th>ID</th>
            <th>Object</th>
            <th>Status</th>
            <th>Attempts</th>
            <th>Created</th>
            <th>Started</th>
            <th>Ended</th>
            <th>Note</th>
            <th>Action</th>
          </tr>
        </thead>
        <tbody id="historyBody"></tbody>
      </table>
    </div>
  </div>

  <script>
    const commandForm = document.getElementById("commandForm");
    const objectNameInput = document.getElementById("objectName");
    const stopBtn = document.getElementById("stopBtn");
    const historyBody = document.getElementById("historyBody");
    const runMeta = document.getElementById("runMeta");
    const robotCanvas = document.getElementById("robotCanvas");
    const robotMeta = document.getElementById("robotMeta");
    const ctx = robotCanvas.getContext("2d");

    let latestState = null;

    function fmt(ts) {
      if (!ts) return "-";
      const d = new Date(ts);
      if (isNaN(d)) return ts;
      return d.toLocaleString();
    }

    async function submitCommand(name) {
      const r = await fetch("/api/command", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ object_name: name })
      });
      return r.json();
    }

    async function stopCommand() {
      const r = await fetch("/api/stop", { method: "POST" });
      return r.json();
    }

    async function deleteRow(id) {
      const r = await fetch(`/api/history/${id}`, { method: "DELETE" });
      const data = await r.json();
      if (!data.ok) alert(data.error || "delete failed");
      await refreshHistory();
    }

    async function refreshHistory() {
      const r = await fetch("/api/history");
      const data = await r.json();
      if (!data.ok) return;

      historyBody.innerHTML = "";
      for (const item of data.items) {
        const tr = document.createElement("tr");
        tr.innerHTML = `
          <td>${item.id}</td>
          <td>${item.object_name}</td>
          <td><span class="status ${item.status}">${item.status}</span></td>
          <td>${item.attempts ?? 0}</td>
          <td>${fmt(item.created_at)}</td>
          <td>${fmt(item.started_at)}</td>
          <td>${fmt(item.ended_at)}</td>
          <td>${item.note || "-"}</td>
          <td>${item.status === "running" ? "-" : `<button data-id="${item.id}">Delete</button>`}</td>
        `;
        historyBody.appendChild(tr);
      }

      historyBody.querySelectorAll("button[data-id]").forEach((btn) => {
        btn.addEventListener("click", () => deleteRow(btn.dataset.id));
      });
    }

    function project(pt) {
      const [x, y, z] = pt;
      const sx = 280 + (x - 0.42) * 620 + y * 220;
      const sy = 500 - (z - 0.1) * 700 + y * 70;
      return [sx, sy];
    }

    function drawRobot(state) {
      const links = (state?.robot?.links) || {};
      const edges = (state?.robot?.edges) || [];
      ctx.clearRect(0, 0, robotCanvas.width, robotCanvas.height);

      ctx.fillStyle = "#f7fafb";
      ctx.fillRect(0, 0, robotCanvas.width, robotCanvas.height);

      ctx.strokeStyle = "#d4dce6";
      for (let i = 0; i < 11; i++) {
        const y = 80 + i * 40;
        ctx.beginPath();
        ctx.moveTo(40, y);
        ctx.lineTo(520, y);
        ctx.stroke();
      }
      for (let i = 0; i < 13; i++) {
        const x = 40 + i * 40;
        ctx.beginPath();
        ctx.moveTo(x, 80);
        ctx.lineTo(x, 520);
        ctx.stroke();
      }

      ctx.strokeStyle = "#0f766e";
      ctx.lineWidth = 3;
      for (const [a, b] of edges) {
        if (!(a in links) || !(b in links)) continue;
        const pa = project(links[a]);
        const pb = project(links[b]);
        ctx.beginPath();
        ctx.moveTo(pa[0], pa[1]);
        ctx.lineTo(pb[0], pb[1]);
        ctx.stroke();
      }

      for (const [name, pt] of Object.entries(links)) {
        const [x, y] = project(pt);
        ctx.fillStyle = name.includes("finger") ? "#be123c" : "#1f2937";
        ctx.beginPath();
        ctx.arc(x, y, 4.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    async function refreshState() {
      const r = await fetch("/api/state");
      const data = await r.json();
      latestState = data;
      drawRobot(data);

      if (data.running) {
        runMeta.textContent = `Running #${data.running.id} (${data.running.object_name}) | attempts: ${data.running.attempts} | queue: ${data.queue_length}`;
      } else {
        runMeta.textContent = `Idle | queue: ${data.queue_length}`;
      }

      const eef = data.robot?.eef_pose || [];
      const gripperWidth = data.robot?.gripper_width;
      robotMeta.innerHTML = `
        <div>robot mode: ${data.robot?.mode ?? "-"}</div>
        <div>gripper: ${data.robot?.gripper_status ?? "-"} (width: ${gripperWidth == null ? "-" : gripperWidth.toFixed(4)})</div>
        <div>eef xyz: ${eef.length ? `${eef[0].toFixed(3)}, ${eef[1].toFixed(3)}, ${eef[2].toFixed(3)}` : "-"}</div>
      `;
    }

    commandForm.addEventListener("submit", async (e) => {
      e.preventDefault();
      const name = objectNameInput.value.trim();
      if (!name) return;
      const data = await submitCommand(name);
      if (!data.ok) {
        alert(data.error || "submit failed");
        return;
      }
      objectNameInput.value = "";
      await refreshHistory();
      await refreshState();
    });

    stopBtn.addEventListener("click", async () => {
      const data = await stopCommand();
      if (!data.ok) alert(data.error || "stop failed");
    });

    async function tick() {
      try {
        await Promise.all([refreshHistory(), refreshState()]);
      } catch (err) {
        console.error(err);
      }
    }

    tick();
    setInterval(tick, 1000);
  </script>
</body>
</html>
        """
