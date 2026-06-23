#!/usr/bin/env python3
"""Append Cursor hook payloads (token usage) to log/token_usage.jsonl."""
from __future__ import annotations

import json
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any

CST = timezone(timedelta(hours=8))
LOG_NAME = "token_usage.jsonl"


def now_cst() -> str:
    return datetime.now(CST).strftime("%Y-%m-%d %H:%M:%S")


def workspace_root(payload: dict[str, Any]) -> Path:
    roots = payload.get("workspace_roots") or []
    if roots:
        return Path(roots[0])
    return Path.cwd()


def preview(text: str | None, limit: int = 120) -> str | None:
    if not text:
        return None
    one_line = " ".join(text.split())
    if len(one_line) <= limit:
        return one_line
    return one_line[: limit - 3] + "..."


def pick_int(payload: dict[str, Any], *keys: str) -> int | None:
    for key in keys:
        value = payload.get(key)
        if isinstance(value, int):
            return value
        if isinstance(value, float) and value.is_integer():
            return int(value)
    return None


def build_record(payload: dict[str, Any]) -> dict[str, Any]:
    event = payload.get("hook_event_name") or "unknown"
    record: dict[str, Any] = {
        "time_cst": now_cst(),
        "event": event,
        "conversation_id": payload.get("conversation_id"),
        "generation_id": payload.get("generation_id"),
        "session_id": payload.get("session_id"),
        "model": payload.get("model"),
        "model_id": payload.get("model_id"),
        "transcript_path": payload.get("transcript_path"),
    }

    if event == "beforeSubmitPrompt":
        record["prompt_preview"] = preview(payload.get("prompt"))
        record["composer_mode"] = payload.get("composer_mode")
    elif event == "afterAgentResponse":
        record["text_preview"] = preview(payload.get("text"))
    elif event == "stop":
        record["status"] = payload.get("status")
        record["loop_count"] = payload.get("loop_count")
    elif event == "sessionEnd":
        record["reason"] = payload.get("reason")
        record["duration_ms"] = payload.get("duration_ms")
    elif event == "preCompact":
        record["context_tokens"] = payload.get("context_tokens")
        record["context_window_size"] = payload.get("context_window_size")
        record["context_usage_percent"] = payload.get("context_usage_percent")
        record["trigger"] = payload.get("trigger")

    record["input_tokens"] = pick_int(
        payload, "input_tokens", "prompt_tokens", "total_input_tokens"
    )
    record["output_tokens"] = pick_int(
        payload, "output_tokens", "completion_tokens", "total_output_tokens"
    )
    record["cache_read_tokens"] = pick_int(payload, "cache_read_tokens")
    record["cache_write_tokens"] = pick_int(
        payload, "cache_write_tokens", "cache_creation_tokens"
    )

    usage = payload.get("usage")
    if isinstance(usage, dict):
        record["input_tokens"] = record["input_tokens"] or pick_int(
            usage, "input_tokens", "prompt_tokens"
        )
        record["output_tokens"] = record["output_tokens"] or pick_int(
            usage, "output_tokens", "completion_tokens"
        )

    ctx = payload.get("context_window")
    if isinstance(ctx, dict):
        record["context_used_percent"] = ctx.get("used_percentage")
        record["input_tokens"] = record["input_tokens"] or pick_int(
            ctx, "total_input_tokens"
        )
        record["output_tokens"] = record["output_tokens"] or pick_int(
            ctx, "total_output_tokens"
        )
        current = ctx.get("current_usage")
        if isinstance(current, dict):
            record["input_tokens"] = record["input_tokens"] or pick_int(
                current, "input_tokens", "prompt_tokens"
            )
            record["output_tokens"] = record["output_tokens"] or pick_int(
                current, "output_tokens", "completion_tokens"
            )

    if record["input_tokens"] is not None or record["output_tokens"] is not None:
        inp = record["input_tokens"] or 0
        out = record["output_tokens"] or 0
        record["total_tokens"] = inp + out

    return record


def append_record(log_path: Path, record: dict[str, Any]) -> None:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("a", encoding="utf-8") as f:
        f.write(json.dumps(record, ensure_ascii=False) + "\n")


def main() -> int:
    raw = sys.stdin.read()
    if not raw.strip():
        return 0

    try:
        payload = json.loads(raw)
    except json.JSONDecodeError:
        print("log_token_usage: invalid JSON on stdin", file=sys.stderr)
        return 0

    if not isinstance(payload, dict):
        return 0

    root = workspace_root(payload)
    log_path = root / "log" / LOG_NAME
    record = build_record(payload)

    try:
        append_record(log_path, record)
    except OSError as exc:
        print(f"log_token_usage: write failed: {exc}", file=sys.stderr)
        return 0

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
