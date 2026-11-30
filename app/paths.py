"""Centralized filesystem paths for Technic Drone Show Server."""

import os
from pathlib import Path

ROOT_DIR = Path(__file__).resolve().parent.parent
CONFIG_DIR = ROOT_DIR / "config"
DEFAULT_SERVER_CONFIG = CONFIG_DIR / "server.ini"
ICONS_DIR = ROOT_DIR / "icons"
LOGS_DIR = ROOT_DIR / "server_logs"


def ensure_logs_dir() -> Path:
    """Creates the server_logs directory if it does not exist and returns its Path."""
    os.makedirs(LOGS_DIR, exist_ok=True)
    return LOGS_DIR
