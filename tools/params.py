"""Parameter files: reading with overrides and writing identified values."""

from __future__ import annotations

import re
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
NOMINAL = ROOT / "params" / "nominal.toml"
IDENTIFIED = ROOT / "params" / "identified.toml"


def load(path: Path = NOMINAL, overrides: dict[str, float] | None = None) -> dict:
    with open(path, "rb") as f:
        p = tomllib.load(f)
    for key, value in (overrides or {}).items():
        section, name = key.split(".")
        if name not in p[section]:
            raise KeyError(key)
        p[section][name] = float(value)
    return p


def touchdown_height(p: dict) -> float:
    """Hip height with the leg at its touchdown length and the foot on the ground."""
    return p["leg"]["r_touchdown"] + p["leg"]["foot_radius"]


def rewrite(text: str, values: dict[str, float], source: str) -> str:
    """Replace values in a parameter file, keep everything else and note the source."""
    left = dict(values)
    section, out = "", []
    for line in text.splitlines():
        if m := re.match(r"\[(\w+)\]", line):
            section = m[1]
        elif m := re.match(r"(\w+)\s*=", line):
            key = f"{section}.{m[1]}"
            if key in left:
                line = f"{m[1]} = {left.pop(key):.6g}  # measured: {source}"
        out.append(line)
    if left:
        raise KeyError(", ".join(left))
    return "\n".join(out) + "\n"


def store(values: dict[str, float], source: str, path: Path = IDENTIFIED) -> None:
    base = path if path.exists() else NOMINAL
    path.write_text(rewrite(base.read_text(), values, source))
