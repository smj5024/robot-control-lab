"""Standalone trajectory replay viewer for paired cart-pole JSONL episodes.

Importing this package has no side effects: it does not start an HTTP server,
modify files, or recompute dynamics.
"""

from __future__ import annotations

from .loader import (
    DEFAULT_RELATIVE_EPISODES,
    compute_overlap_diagnostics,
    load_episodes_text,
    pair_episodes,
    parse_episodes_jsonl,
    resolve_default_episodes_path,
    sample_episode_at_time,
)
from .server import ReplayServerHandle, create_replay_server, start_replay_server

__all__ = [
    "DEFAULT_RELATIVE_EPISODES",
    "ReplayServerHandle",
    "compute_overlap_diagnostics",
    "create_replay_server",
    "load_episodes_text",
    "pair_episodes",
    "parse_episodes_jsonl",
    "resolve_default_episodes_path",
    "sample_episode_at_time",
    "start_replay_server",
]
