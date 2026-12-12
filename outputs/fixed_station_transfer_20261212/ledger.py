"""SQLite checkpoints for the offline runner."""

import json
import sqlite3


class Ledger:
    def __init__(self, path):
        self.db = sqlite3.connect(path)
        self.db.executescript("""
            PRAGMA foreign_keys = ON;
            CREATE TABLE IF NOT EXISTS runs (
                run_id TEXT PRIMARY KEY,
                sample_id TEXT NOT NULL,
                status TEXT NOT NULL,
                summary TEXT
            );
            CREATE TABLE IF NOT EXISTS events (
                event_id INTEGER PRIMARY KEY,
                run_id TEXT NOT NULL REFERENCES runs (run_id),
                phase TEXT NOT NULL,
                attempt INTEGER NOT NULL,
                status TEXT NOT NULL,
                elapsed_ms INTEGER NOT NULL,
                detail TEXT NOT NULL
            );
        """)

    def start(self, run_id, sample_id):
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            if self.db.execute(
                "SELECT 1 FROM runs WHERE status IN ('running', 'manual_confirmation')"
            ).fetchone():
                raise RuntimeError("An unsettled run requires manual confirmation")
            self.db.execute("INSERT INTO runs VALUES (?, ?, 'running', NULL)", (run_id, sample_id))

    def event(self, run_id, phase, attempt, status, elapsed_ms, detail):
        with self.db:
            self.db.execute(
                """INSERT INTO events (run_id, phase, attempt, status, elapsed_ms, detail)
                   VALUES (?, ?, ?, ?, ?, ?)""",
                (run_id, phase, attempt, status, elapsed_ms, json.dumps(detail)),
            )

    def finish(self, run_id, status, summary):
        with self.db:
            self.db.execute("UPDATE runs SET status=?, summary=? WHERE run_id=?",
                            (status, json.dumps(summary), run_id))

    def recover_interrupted(self, run_id):
        """A reviewer calls this once the previous runner is confirmed stopped."""
        with self.db:
            self.db.execute("BEGIN IMMEDIATE")
            event = self.db.execute(
                """SELECT phase, attempt, status, elapsed_ms FROM events
                   WHERE run_id=? ORDER BY event_id DESC LIMIT 1""", (run_id,),
            ).fetchone()
            changed = self.db.execute(
                "UPDATE runs SET status='manual_confirmation' WHERE run_id=? AND status='running'",
                (run_id,),
            )
            if changed.rowcount != 1:
                raise RuntimeError("No interrupted run to reconcile")
            phase, attempt, status, elapsed = event or ("prepare", 1, "unknown", 0)
            self.db.execute(
                """INSERT INTO events (run_id, phase, attempt, status, elapsed_ms, detail)
                   VALUES (?, ?, ?, ?, ?, ?)""",
                (run_id, phase, attempt, "unknown", elapsed,
                 json.dumps({"code": "runner_interrupted", "last_status": status})),
            )

    def events(self, run_id):
        return [
            {"phase": phase, "attempt": attempt, "status": status,
             "elapsed_ms": elapsed, **json.loads(detail)}
            for phase, attempt, status, elapsed, detail in self.db.execute(
                """SELECT phase, attempt, status, elapsed_ms, detail FROM events
                   WHERE run_id=? ORDER BY event_id""", (run_id,),
            )
        ]
