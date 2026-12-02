"""Atomically write a saved motion or a diagnostic result."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory


def write_json(path: Path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=path.parent) as temporary:
        staged = Path(temporary) / path.name
        staged.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        staged.replace(path)
