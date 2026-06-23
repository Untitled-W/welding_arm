"""下载 MuJoCo Menagerie（默认代理 127.0.0.1:7890）。"""
from __future__ import annotations

import _bootstrap  # noqa: F401

from grasp.menagerie_paths import (
    MENAGERIE_CACHE,
    ensure_menagerie_root,
    get_proxy_url,
)


def main() -> None:
    proxy = get_proxy_url()
    print(f"代理: {proxy or '(未使用)'}")
    print(f"目标: {MENAGERIE_CACHE}")
    root = ensure_menagerie_root()
    ok = (root / "franka_emika_panda" / "panda.xml").is_file()
    print(f"完成: {root}")
    print(f"校验 panda.xml: {ok}")


if __name__ == "__main__":
    main()
