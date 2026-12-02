"""Translate RCS v1 navigation tasks and mission snapshots."""

import math
from datetime import datetime


class Rejection(ValueError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def identifier(value, field, limit=128):
    if not isinstance(value, str) or not value or value != value.strip() or len(value) > limit:
        raise Rejection(1005, f"{field} is invalid")
    return value


def navigation_command(message, robot_id, version, key):
    if message.get("robot_id") != robot_id:
        raise Rejection(1007, "robot_id does not match")
    if message.get("version") != version:
        raise Rejection(1002, "unsupported protocol version")
    if type(message.get("timestamp")) is not int or message["timestamp"] < 0:
        raise Rejection(1005, "timestamp must be Unix milliseconds")
    if message.get("command") != "execute":
        raise Rejection(1003, "unsupported command")
    if message.get("operation") != "execute_task":
        raise Rejection(1004, "unsupported execute operation")
    task = message.get("data")
    if not isinstance(task, dict):
        raise Rejection(1005, "data must be an object")
    task_id = identifier(task.get("task_id"), "task_id", 100)
    if task.get("task_type") not in ("inspection", "quick_inspection", "inventory", "quick_inventory", "guide"):
        raise Rejection(1005, "unsupported task_type")
    if type(task.get("priority")) is not int or not 1 <= task["priority"] <= 5:
        raise Rejection(1005, "priority must be between 1 and 5")
    actions = task.get("actions")
    if not isinstance(actions, list) or not 1 <= len(actions) <= 200:
        raise Rejection(1005, "actions must contain 1 to 200 items")
    steps = [navigation_step(action) for action in actions]
    if len({step["id"] for step in steps}) != len(steps):
        raise Rejection(1005, "action_id must be unique within a task")
    return {
        "command": "start_inline",
        "request_id": key,
        "origin_request_id": key,
        "mission": {
            "id": task_id,
            "name": identifier(task.get("task_name", task_id), "task_name", 120),
            "map_id": identifier(task.get("map_id"), "map_id"),
            "map_version_id": identifier(task.get("map_version"), "map_version"),
            "steps": steps,
        },
    }


def navigation_step(action):
    if not isinstance(action, dict) or not isinstance(action.get("params"), dict):
        raise Rejection(1005, "each action must contain params")
    if action.get("action_type") != "navigate":
        raise Rejection(4201, "only navigate is supported")
    params = action["params"]
    if action.get("on_failure", "stop") != "stop" or "max_speed" in params:
        raise Rejection(1005, "navigate supports on_failure=stop and the local speed profile")
    timeout = action.get("timeout_ms", 600000)
    if type(timeout) is not int or not 1 <= timeout <= 600000:
        raise Rejection(1005, "timeout_ms must be between 1 and 600000")
    pose = params.get("pose")
    if not isinstance(pose, dict):
        raise Rejection(1005, "pose must be an object")
    x, y, yaw = (pose.get(field) for field in ("x", "y", "yaw"))
    if not all(type(value) in (float, int) and math.isfinite(value) for value in (x, y, yaw)):
        raise Rejection(1005, "pose x, y and yaw must be finite numbers")
    return {
        "id": identifier(action.get("action_id"), "action_id"),
        "type": "waypoint",
        "waypoint_id": params.get("poi_id"),
        "timeout_ms": timeout,
        "pose": {"x": x, "y": y, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
    }


def feedback(run, task_id):
    status = run["status"].lower()
    status = "completed" if status == "succeeded" else status
    reason = run.get("reason", "")
    steps = run["steps"]
    completed = len(steps) if status == "completed" else run["step_index"]
    terminal = status in ("completed", "failed", "cancelled")
    common = {"task_id": task_id}
    yield "task_status", {**common, "status": status, "reason": reason}
    yield "task_progress", {
        **common,
        "current_action_id": None if terminal else steps[completed]["id"],
        "completed_actions": completed,
        "total_actions": len(steps),
        "progress": 100 * completed / len(steps),
    }
    if terminal:
        code = 4103 if status == "failed" else 0
        yield "task_result", {
            **common,
            "result": "success" if status == "completed" else status,
            "start_time": unix_ms(run["started_at"]),
            "end_time": unix_ms(run["ended_at"]),
            "error_code": code,
            **({"error_message": reason or "task failed"} if code else {}),
        }


def unix_ms(value):
    return int(datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp() * 1000)
