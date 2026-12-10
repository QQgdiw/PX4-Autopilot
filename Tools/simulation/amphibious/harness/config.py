"""Parameter preset loading and merging from configs/*.json."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

CONFIGS_DIR = Path(__file__).resolve().parents[1] / "configs"


def list_configs(configs_dir: Path = CONFIGS_DIR) -> list[dict[str, Any]]:
    """Return metadata for all available JSON parameter presets."""
    items: list[dict[str, Any]] = []
    if not configs_dir.exists():
        return items
    for path in sorted(configs_dir.glob("*.json")):
        raw = json.loads(path.read_text(encoding="utf-8"))
        items.append({
            "name": raw.get("name", path.stem),
            "path": str(path),
            "model": raw.get("model", ""),
            "description": raw.get("description", ""),
        })
    return items


def load_config(name_or_path: str | Path, overrides: dict[str, Any] | None = None,
                configs_dir: Path = CONFIGS_DIR) -> dict[str, Any]:
    """Load a preset by name or file path, resolving single-inheritance ``extends``."""
    seen: set[str] = set()

    def _load(ref: str | Path) -> dict[str, Any]:
        candidate = Path(ref)
        if not candidate.exists():
            candidate = configs_dir / f"{ref}.json"
        if not candidate.exists():
            raise FileNotFoundError(f"Simulation config not found: {ref}")
        key = str(candidate.resolve())
        if key in seen:
            raise ValueError(f"Cyclic config inheritance detected: {key}")
        seen.add(key)

        raw = json.loads(candidate.read_text(encoding="utf-8"))
        base: dict[str, Any] = {"name": candidate.stem, "model": "gz_amphibious", "world": "default", "params": {}}
        if "extends" in raw and raw["extends"]:
            parent = _load(raw["extends"])
            base["model"] = parent.get("model", base["model"])
            base["world"] = parent.get("world", base["world"])
            if "worlds_dir" in parent:
                base["worlds_dir"] = parent["worlds_dir"]
            base["params"].update(parent.get("params", {}))

        if "name" in raw:
            base["name"] = raw["name"]
        if "description" in raw:
            base["description"] = raw["description"]
        if "model" in raw:
            base["model"] = raw["model"]
        if "world" in raw:
            base["world"] = raw["world"]
        if "worlds_dir" in raw:
            base["worlds_dir"] = raw["worlds_dir"]
        base["params"].update(raw.get("params", {}))
        return base

    merged = _load(name_or_path)
    if overrides:
        merged["params"].update(overrides)
    return merged
