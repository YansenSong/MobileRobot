"""Opt-in MQTT ingress and durable feedback for robot-side RCS tasks."""

import hashlib
import json
import os
import sqlite3
import time
import uuid
from pathlib import Path
from queue import Empty, Full, Queue

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .rcs_protocol import Rejection, feedback, identifier, navigation_command


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


class RcsBridge(Node):
    def __init__(self):
        super().__init__("rcs_bridge")
        self.robot_id = os.getenv("ROBOT_ID", "robot-001")
        self.version = os.getenv("RCS_PROTOCOL_VERSION", "1.0")
        self.command_topic = os.getenv("RCS_COMMAND_TOPIC", f"robots/{self.robot_id}/command")
        self.reply_topic = os.getenv("RCS_REPLY_TOPIC", f"robots/{self.robot_id}/upstream")
        if self.command_topic == self.reply_topic or any(
            char in topic for topic in (self.command_topic, self.reply_topic) for char in "#+"
        ):
            raise ValueError("RCS needs distinct concrete MQTT topics")
        robot_key = hashlib.sha256(self.robot_id.encode()).hexdigest()[:16]
        path = Path(os.getenv("RCS_DATABASE_PATH", f"~/.ros/rcs_bridge_{robot_key}.sqlite3")).expanduser()
        path.parent.mkdir(parents=True, exist_ok=True)
        self.db = sqlite3.connect(path)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
            CREATE TABLE IF NOT EXISTS requests (
                key TEXT PRIMARY KEY, message_id TEXT NOT NULL, body TEXT NOT NULL,
                command TEXT NOT NULL, task_id TEXT NOT NULL, ack TEXT,
                snapshot TEXT, finished INTEGER NOT NULL DEFAULT 0
            );
            CREATE INDEX IF NOT EXISTS requests_task ON requests(task_id);
            CREATE TABLE IF NOT EXISTS outbox (
                id INTEGER PRIMARY KEY, payload TEXT NOT NULL
            );
        """)
        self.inbox = Queue(maxsize=256)
        self.command_pub = self.create_publisher(String, "/rcs/mission/command", 10)
        self.create_subscription(String, "/rcs/mission/ack", self.on_ack, 10)
        self.create_subscription(
            String, "/mission/state", self.on_state,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.client = mqtt.Client(client_id=f"rcs-{self.robot_id}")
        username = os.getenv("RCS_MQTT_USERNAME")
        if username:
            self.client.username_pw_set(username, os.getenv("RCS_MQTT_PASSWORD"))
        ca_file = os.getenv("RCS_MQTT_CA_FILE")
        if ca_file:
            self.client.tls_set(ca_certs=ca_file)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.inflight = None
        self.retry_at = 0.0
        self.query_offset = 0
        self.client.connect_async(os.getenv("RCS_MQTT_HOST", "127.0.0.1"),
                                  int(os.getenv("RCS_MQTT_PORT", "8883" if ca_file else "1883")))
        self.client.loop_start()
        self.create_timer(0.1, self.pump)

    def on_connect(self, client, userdata, flags, reason, properties=None):
        if reason == 0:
            client.subscribe(self.command_topic, qos=1)
        else:
            self.get_logger().error(f"MQTT connection rejected: {reason}")

    def on_message(self, client, userdata, message):
        if message.topic != self.command_topic or message.retain or len(message.payload) > 65536:
            return
        try:
            self.inbox.put_nowait(message.payload)
        except Full:
            self.get_logger().warning("RCS receive queue full; sender must retry without a business ACK")

    def queue_reply(self, command, operation, data):
        payload = encode({
            "version": self.version, "message_id": str(uuid.uuid4()),
            "robot_id": self.robot_id, "timestamp": time.time_ns() // 1_000_000,
            "command": command, "operation": operation, "data": data,
        })
        self.db.execute("INSERT INTO outbox(payload) VALUES (?)", (payload,))
        return payload

    def ack(self, request_id, code=0, error=""):
        data = {"request_id": request_id, "status": "rejected" if code else "accepted",
                "error_code": code}
        if code:
            data["error_message"] = error
        return self.queue_reply("ack", "command_ack", data)

    def receive(self, payload):
        try:
            message = json.loads(payload)
            request_id = identifier(message.get("message_id") if isinstance(message, dict) else None,
                                    "message_id")
        except (ValueError, RecursionError):
            self.get_logger().warning("RCS message has no usable message_id")
            return
        key = "rcs:" + hashlib.sha256(encode([self.robot_id, request_id]).encode()).hexdigest()
        try:
            body = encode(message)
            old = self.db.execute("SELECT body, ack FROM requests WHERE key=?", (key,)).fetchone()
            if old:
                if old["body"] != body:
                    raise Rejection(1005, "message_id already used for another payload")
                if old["ack"]:
                    self.db.execute("INSERT INTO outbox(payload) VALUES (?)", (old["ack"],))
                return
            command = navigation_command(message, self.robot_id, self.version, key)
            task_id = command["mission"]["id"]
            previous = self.db.execute("SELECT ack FROM requests WHERE task_id=?", (task_id,))
            if any(not item["ack"] or json.loads(item["ack"])["data"]["status"] == "accepted"
                   for item in previous):
                raise Rejection(1005, "task_id already submitted")
            now = time.time_ns() // 1_000_000
            expires = message["timestamp"] + 30000
            if expires <= now or message["timestamp"] > now + 5000:
                raise Rejection(1010, "request timestamp outside the acceptance window")
            command["expires_at_ms"] = min(expires, now + 30000)
            self.db.execute(
                "INSERT INTO requests(key, message_id, body, command, task_id) VALUES (?, ?, ?, ?, ?)",
                (key, request_id, body, encode(command), task_id),
            )
        except Rejection as exc:
            self.ack(request_id, exc.code, str(exc))
        except (ValueError, OverflowError, RecursionError):
            self.ack(request_id, 1005, "invalid JSON values")

    def on_ack(self, message):
        data = json.loads(message.data)
        with self.db:
            row = self.db.execute("SELECT * FROM requests WHERE key=? AND ack IS NULL",
                                  (data.get("request_id"),)).fetchone()
            if data.get("rcs_run"):
                self.publish_run(data["rcs_run"])
                return
            if not row:
                return
            if data.get("status") == "unknown":
                self.record_ack(row, 1099, "mission outcome unknown after interruption")
                return
            error = data.get("error") or "mission request rejected"
            codes = {"a mission is already active": 1006, "inline submission expired": 1010}
            code = 0 if data.get("ok") else codes.get(error, 1008)
            self.record_ack(row, code, error)

    def record_ack(self, row, code=0, error=""):
        payload = self.ack(row["message_id"], code, error)
        self.db.execute("UPDATE requests SET ack=?, finished=? WHERE key=?",
                        (payload, int(bool(code)), row["key"]))

    def on_state(self, message):
        run = json.loads(message.data).get("run")
        if run:
            with self.db:
                self.publish_run(run)

    def publish_run(self, run):
        row = self.db.execute("SELECT * FROM requests WHERE key=? AND finished=0",
                              (run.get("origin_request_id"),)).fetchone()
        if not row:
            return
        previous = json.loads(row["snapshot"]) if row["snapshot"] else {}
        updated_at = run["updated_at"]
        if updated_at <= previous.get("updated_at", ""):
            return
        if not row["ack"]:
            self.record_ack(row)
        current = dict(feedback(run, row["task_id"]))
        previous_feedback = previous.get("feedback", {})
        for operation, data in current.items():
            if previous_feedback.get(operation) != data:
                self.queue_reply("feedback", operation, data)
        snapshot = encode({"updated_at": updated_at, "feedback": current})
        self.db.execute("UPDATE requests SET snapshot=?, finished=? WHERE key=?",
                        (snapshot, int("task_result" in current), row["key"]))

    def pump(self):
        for _ in range(32):
            try:
                body = self.inbox.get_nowait()
            except Empty:
                break
            with self.db:
                self.receive(body)
        if time.monotonic() >= self.retry_at:
            self.retry_at = time.monotonic() + 2.0
            for row in self.db.execute("SELECT command FROM requests WHERE ack IS NULL ORDER BY rowid LIMIT 32"):
                self.command_pub.publish(String(data=row["command"]))
            queries = self.db.execute(
                "SELECT rowid, key FROM requests WHERE ack IS NOT NULL AND finished=0 AND rowid>? "
                "ORDER BY rowid LIMIT 32", (self.query_offset,),
            ).fetchall()
            for row in queries:
                self.command_pub.publish(String(data=encode({
                    "command": "query_inline", "request_id": row["key"],
                })))
            self.query_offset = queries[-1]["rowid"] if queries else 0
        if self.inflight:
            row_id, receipt = self.inflight
            if not receipt.is_published():
                return
            with self.db:
                self.db.execute("DELETE FROM outbox WHERE id=?", (row_id,))
            self.inflight = None
        if self.client.is_connected():
            row = self.db.execute("SELECT * FROM outbox ORDER BY id LIMIT 1").fetchone()
            if row:
                receipt = self.client.publish(self.reply_topic, row["payload"], qos=1)
                if receipt.rc == mqtt.MQTT_ERR_SUCCESS:
                    self.inflight = (row["id"], receipt)

    def destroy_node(self):
        self.client.disconnect()
        self.client.loop_stop()
        self.db.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RcsBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
