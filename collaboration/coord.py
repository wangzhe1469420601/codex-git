#!/usr/bin/env python3
"""Local, explicit coordination for independent chats; no background workers."""

import argparse
from contextlib import closing
from datetime import datetime, timezone
import json
from pathlib import Path, PureWindowsPath
import sqlite3
import sys


DEFAULT_DB = Path(__file__).resolve().with_name("state.sqlite3")
TASK_LIST_FIELDS = ("depends_on", "resources", "evidence", "history")


class CoordinationError(Exception):
    """An invalid or conflicting coordination request."""


def emit(value, stream=None):
    print(json.dumps(value, ensure_ascii=False), file=stream or sys.stdout)


class JsonParser(argparse.ArgumentParser):
    def error(self, message):
        raise CoordinationError(message)

    def print_help(self, file=None):
        emit({"ok": True, "help": self.format_help()}, file)


def nonempty(value, label):
    result = value.strip()
    if not result:
        raise CoordinationError(f"{label} must not be empty")
    return result


def resource_path(value):
    value = nonempty(value, "Resource")
    normalized = value.replace("\\", "/")
    if normalized.startswith("/") or PureWindowsPath(value).drive:
        raise CoordinationError("Resources must be relative project paths")
    parts = normalized.split("/")
    if any(part in (".", "..") for part in parts):
        raise CoordinationError("Resources must not contain '.' or '..' segments")
    parts = [part for part in parts if part]
    if not parts or any("\x00" in part for part in parts):
        raise CoordinationError("Invalid resource path")
    return "/".join(parts).casefold()


def paths_overlap(left, right):
    return left == right or left.startswith(right + "/") or right.startswith(left + "/")


def timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="microseconds")


def initialize(connection):
    connection.execute("""
        CREATE TABLE IF NOT EXISTS participants (
            name TEXT PRIMARY KEY,
            role TEXT NOT NULL,
            label TEXT NOT NULL,
            created_at TEXT NOT NULL,
            updated_at TEXT NOT NULL
        )
    """)
    connection.execute("""
        CREATE TABLE IF NOT EXISTS tasks (
            id TEXT PRIMARY KEY,
            title TEXT NOT NULL,
            assignee TEXT REFERENCES participants(name),
            owner TEXT REFERENCES participants(name),
            status TEXT NOT NULL CHECK(status IN ('pending','active','blocked','done')),
            depends_on TEXT NOT NULL DEFAULT '[]',
            resources TEXT NOT NULL DEFAULT '[]',
            summary TEXT NOT NULL DEFAULT '',
            evidence TEXT NOT NULL DEFAULT '[]',
            reason TEXT NOT NULL DEFAULT '',
            note TEXT NOT NULL DEFAULT '',
            history TEXT NOT NULL DEFAULT '[]',
            created_at TEXT NOT NULL,
            updated_at TEXT NOT NULL
        )
    """)
    connection.execute("""
        CREATE TABLE IF NOT EXISTS messages (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            sender TEXT NOT NULL REFERENCES participants(name),
            recipient TEXT NOT NULL REFERENCES participants(name),
            text TEXT NOT NULL,
            created_at TEXT NOT NULL,
            acked_at TEXT
        )
    """)


def participant(connection, name):
    row = connection.execute("SELECT * FROM participants WHERE name = ?", (name,)).fetchone()
    if row is None:
        raise CoordinationError(f"Participant is not registered: {name}")
    return dict(row)


def decode_task(row):
    result = dict(row)
    for field in TASK_LIST_FIELDS:
        result[field] = json.loads(result[field])
    return result


def task(connection, task_id):
    row = connection.execute("SELECT * FROM tasks WHERE id = ?", (task_id,)).fetchone()
    if row is None:
        raise CoordinationError(f"Task does not exist: {task_id}")
    return decode_task(row)


def message(connection, message_id):
    row = connection.execute("SELECT * FROM messages WHERE id = ?", (message_id,)).fetchone()
    if row is None:
        raise CoordinationError(f"Message does not exist: {message_id}")
    return dict(row)


def save_transition(connection, current, action, actor, changes):
    now = timestamp()
    event = {"action": action, "by": actor, "at": now, **changes}
    history = current["history"] + [event]
    values = dict(changes, history=history, updated_at=now)
    assignments = ", ".join(f"{field} = ?" for field in values)
    encoded = [json.dumps(value, ensure_ascii=False) if field in TASK_LIST_FIELDS else value
               for field, value in values.items()]
    connection.execute(f"UPDATE tasks SET {assignments} WHERE id = ?", encoded + [current["id"]])
    return task(connection, current["id"])


def require_owner(connection, task_id, actor):
    participant(connection, actor)
    current = task(connection, task_id)
    if current["owner"] != actor:
        raise CoordinationError("Only the task owner may change its state")
    if current["status"] not in ("active", "blocked"):
        raise CoordinationError("Task must be active or blocked for this operation")
    return current


def register(connection, args):
    name = nonempty(args.name, "Name")
    role = nonempty(args.role, "Role")
    label = nonempty(args.label, "Label")
    now = timestamp()
    connection.execute("""
        INSERT INTO participants(name, role, label, created_at, updated_at)
        VALUES (?, ?, ?, ?, ?)
        ON CONFLICT(name) DO UPDATE SET
            role = excluded.role, label = excluded.label, updated_at = excluded.updated_at
    """, (name, role, label, now, now))
    return {"participant": participant(connection, name)}


def add_task(connection, args):
    task_id = nonempty(args.id, "Task ID")
    title = nonempty(args.title, "Title")
    if connection.execute("SELECT 1 FROM tasks WHERE id = ?", (task_id,)).fetchone():
        raise CoordinationError(f"Task already exists: {task_id}")
    assignee = nonempty(args.assignee, "Assignee") if args.assignee is not None else None
    if assignee is not None:
        participant(connection, assignee)
    dependencies = list(dict.fromkeys(nonempty(value, "Dependency") for value in args.depends_on))
    for dependency in dependencies:
        task(connection, dependency)
    resources = list(dict.fromkeys(resource_path(value) for value in args.resource))
    now = timestamp()
    connection.execute("""
        INSERT INTO tasks(id, title, assignee, status, depends_on, resources, created_at, updated_at)
        VALUES (?, ?, ?, 'pending', ?, ?, ?, ?)
    """, (task_id, title, assignee, json.dumps(dependencies, ensure_ascii=False),
          json.dumps(resources, ensure_ascii=False), now, now))
    return {"task": task(connection, task_id)}


def claim(connection, args):
    actor = nonempty(args.by, "Participant")
    participant(connection, actor)
    current = task(connection, args.task)
    if current["assignee"] is not None and current["assignee"] != actor:
        raise CoordinationError("Task is assigned to a different participant")
    if current["status"] == "done":
        raise CoordinationError("A completed task cannot be claimed")
    if current["owner"] is not None and current["owner"] != actor:
        raise CoordinationError("Task already has a different owner")
    if current["status"] == "active":
        return {"task": current}
    incomplete = [item for item in current["depends_on"] if task(connection, item)["status"] != "done"]
    if incomplete:
        raise CoordinationError("Dependencies are not complete: " + ", ".join(incomplete))
    for row in connection.execute("SELECT * FROM tasks WHERE status IN ('active','blocked') AND id <> ?",
                                  (current["id"],)):
        other = decode_task(row)
        for requested in current["resources"]:
            for held in other["resources"]:
                if paths_overlap(requested, held):
                    raise CoordinationError(f"Resource conflict with task {other['id']}: {requested}")
    return {"task": save_transition(connection, current, "claim", actor,
                                    {"status": "active", "owner": actor})}


def change_state(connection, args):
    actor = nonempty(args.by, "Participant")
    current = require_owner(connection, args.task, actor)
    if args.command == "block":
        changes = {"status": "blocked", "reason": nonempty(args.reason, "Reason")}
    elif args.command == "release":
        changes = {"status": "pending", "owner": None, "note": nonempty(args.note, "Note")}
    else:
        summary = nonempty(args.summary, "Summary")
        evidence = [nonempty(value, "Evidence") for value in args.evidence]
        if not evidence:
            raise CoordinationError("At least one evidence reference is required")
        changes = {"status": "done", "summary": summary, "evidence": evidence}
    return {"task": save_transition(connection, current, args.command, actor, changes)}


def send(connection, args):
    sender = nonempty(args.sender, "Sender")
    recipient = nonempty(args.recipient, "Recipient")
    participant(connection, sender)
    participant(connection, recipient)
    body = nonempty(args.text, "Message text")
    cursor = connection.execute("INSERT INTO messages(sender, recipient, text, created_at) VALUES (?, ?, ?, ?)",
                                (sender, recipient, body, timestamp()))
    return {"message": message(connection, cursor.lastrowid)}


def inbox(connection, args):
    name = nonempty(args.name, "Participant")
    participant(connection, name)
    query = "SELECT * FROM messages WHERE recipient = ?"
    if not args.all:
        query += " AND acked_at IS NULL"
    return {"messages": [dict(row) for row in connection.execute(query + " ORDER BY id", (name,))]}


def acknowledge(connection, args):
    name = nonempty(args.name, "Participant")
    participant(connection, name)
    current = message(connection, args.message)
    if current["recipient"] != name:
        raise CoordinationError("Only the message recipient may acknowledge it")
    if current["acked_at"] is None:
        connection.execute("UPDATE messages SET acked_at = ? WHERE id = ?", (timestamp(), args.message))
    return {"message": message(connection, args.message)}


def status(connection, args):
    return {
        "participants": [dict(row) for row in connection.execute("SELECT * FROM participants ORDER BY name")],
        "tasks": [decode_task(row) for row in connection.execute("SELECT * FROM tasks ORDER BY created_at, id")],
    }


def parser():
    result = JsonParser(description="Coordinate local tasks and messages without background execution.")
    result.add_argument("--db", type=Path, default=DEFAULT_DB, help="SQLite database path (before the command)")
    commands = result.add_subparsers(dest="command", required=True)
    commands.add_parser("init", help="Initialize the database; safe to repeat")
    registration = commands.add_parser("register", help="Register or update a participant")
    for name in ("name", "role", "label"):
        registration.add_argument("--" + name, required=True)
    adding = commands.add_parser("add", help="Add a new pending task")
    adding.add_argument("--id", required=True)
    adding.add_argument("--title", required=True)
    adding.add_argument("--assignee")
    adding.add_argument("--depends-on", action="append", default=[])
    adding.add_argument("--resource", action="append", default=[])
    for name in ("claim", "block", "release", "complete"):
        command = commands.add_parser(name, help=f"{name.capitalize()} a task")
        command.add_argument("--task", required=True)
        command.add_argument("--by", required=True)
        if name == "block":
            command.add_argument("--reason", required=True)
        elif name == "release":
            command.add_argument("--note", required=True)
        elif name == "complete":
            command.add_argument("--summary", required=True)
            command.add_argument("--evidence", action="append", required=True)
    sending = commands.add_parser("send", help="Save a local message for another registered participant")
    sending.add_argument("--from", dest="sender", required=True)
    sending.add_argument("--to", dest="recipient", required=True)
    sending.add_argument("--text", required=True)
    receiving = commands.add_parser("inbox", help="Read messages without acknowledging them")
    receiving.add_argument("--name", required=True)
    receiving.add_argument("--all", action="store_true")
    ack = commands.add_parser("ack", help="Explicitly acknowledge a received message")
    ack.add_argument("--name", required=True)
    ack.add_argument("--message", type=int, required=True)
    commands.add_parser("status", help="List registered participants and tasks; not an online indicator")
    return result


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    try:
        args = parser().parse_args(argv)
        database = args.db.expanduser().resolve()
        database.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(database, timeout=20, isolation_level=None)) as connection:
            connection.row_factory = sqlite3.Row
            connection.execute("PRAGMA foreign_keys = ON")
            connection.execute("BEGIN IMMEDIATE")
            try:
                initialize(connection)
                handlers = {"register": register, "add": add_task, "claim": claim,
                            "block": change_state, "release": change_state, "complete": change_state,
                            "send": send, "inbox": inbox, "ack": acknowledge, "status": status}
                payload = {"database": str(database)} if args.command == "init" else handlers[args.command](connection, args)
                connection.execute("COMMIT")
            except Exception:
                connection.execute("ROLLBACK")
                raise
        emit({"ok": True, "command": args.command, **payload})
        return 0
    except (CoordinationError, sqlite3.Error, OSError, ValueError) as exc:
        emit({"ok": False, "error": str(exc)}, sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
