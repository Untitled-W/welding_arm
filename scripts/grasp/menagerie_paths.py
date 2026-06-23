"""Resolve MuJoCo Menagerie asset paths (project cache + proxy download)."""
from __future__ import annotations

import io
import os
import shutil
import subprocess
import zipfile
from pathlib import Path
from urllib.request import ProxyHandler, build_opener, urlopen

from grasp.constants import MENAGERIE_CACHE

MENAGERIE_REPO = "https://github.com/google-deepmind/mujoco_menagerie.git"
MENAGERIE_ZIP = "https://github.com/google-deepmind/mujoco_menagerie/archive/refs/heads/main.zip"
DEFAULT_PROXY = "http://127.0.0.1:7890"

# backward compat for download script
PROJECT_MENAGERIE_CACHE = MENAGERIE_CACHE


def get_proxy_url() -> str | None:
    value = os.environ.get("MUJOCO_MENAGERIE_PROXY", DEFAULT_PROXY).strip()
    return value or None


def ensure_menagerie_root() -> Path:
    if _is_valid_menagerie(MENAGERIE_CACHE):
        return MENAGERIE_CACHE

    try:
        _clone_menagerie(MENAGERIE_CACHE)
    except RuntimeError:
        _download_menagerie_zip(MENAGERIE_CACHE)

    if not _is_valid_menagerie(MENAGERIE_CACHE):
        raise RuntimeError(
            "无法获取 MuJoCo Menagerie，请检查代理/网络后重试，或手动解压到 "
            f"{MENAGERIE_CACHE}"
        )
    return MENAGERIE_CACHE


def resolve_menagerie_xml(relative_xml: str) -> Path:
    path = ensure_menagerie_root() / relative_xml.replace("\\", "/")
    if not path.is_file():
        raise FileNotFoundError(f"Menagerie 模型不存在: {path}")
    return path


def resolve_description_xml(description_name: str, menagerie_fallback: str) -> Path:
    return resolve_menagerie_xml(menagerie_fallback)


def _is_valid_menagerie(root: Path) -> bool:
    return (root / "franka_emika_panda" / "panda.xml").is_file()


def _proxy_env(base: dict[str, str]) -> dict[str, str]:
    env = base.copy()
    proxy = get_proxy_url()
    if proxy:
        env["HTTP_PROXY"] = proxy
        env["HTTPS_PROXY"] = proxy
        env["ALL_PROXY"] = proxy
    return env


def _clone_menagerie(target: Path) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        shutil.rmtree(target, ignore_errors=True)

    env = _proxy_env(os.environ.copy())
    env["GIT_TERMINAL_PROMPT"] = "0"

    proxy = get_proxy_url()
    cmd = ["git", "clone", "--depth", "1", MENAGERIE_REPO, str(target)]
    if proxy:
        cmd = [
            "git",
            "-c",
            f"http.proxy={proxy}",
            "-c",
            f"https.proxy={proxy}",
            "clone",
            "--depth",
            "1",
            MENAGERIE_REPO,
            str(target),
        ]

    proc = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=900)
    if proc.returncode != 0:
        raise RuntimeError(
            "git clone mujoco_menagerie 失败:\n"
            f"proxy: {proxy or '(none)'}\n"
            f"stdout: {proc.stdout}\nstderr: {proc.stderr}"
        )


def _download_menagerie_zip(target: Path) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        shutil.rmtree(target, ignore_errors=True)

    proxy = get_proxy_url()
    if proxy:
        opener = build_opener(ProxyHandler({"http": proxy, "https": proxy}))
        resp = opener.open(MENAGERIE_ZIP, timeout=300)
    else:
        resp = urlopen(MENAGERIE_ZIP, timeout=300)

    with resp:
        payload = resp.read()

    tmp = target.parent / "_menagerie_zip_tmp"
    if tmp.exists():
        shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir(parents=True, exist_ok=True)

    with zipfile.ZipFile(io.BytesIO(payload)) as zf:
        zf.extractall(tmp)

    extracted = next(tmp.glob("mujoco_menagerie-*"))
    shutil.move(str(extracted), str(target))
    shutil.rmtree(tmp, ignore_errors=True)
