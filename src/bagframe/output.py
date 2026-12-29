"""Keep selection and preview errors from publishing a partial batch."""

from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path


def batch(folder, collect, preview):
    if folder is None:
        return collect(None)
    folder = Path(folder)
    if os.path.lexists(folder):
        raise FileExistsError(f"Refusing to replace {folder}")
    with tempfile.TemporaryDirectory(dir=folder.parent, prefix=".bagframe-") as tmp:
        stage = Path(tmp)
        summary = collect(stage)
        if preview is not None:
            preview(stage, summary)
        manifest = "manifest.json"
        (stage / manifest).write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        # Do not replace a concurrently created destination. Link the manifest last.
        folder.mkdir()
        for path in stage.iterdir():
            if path.name != manifest:
                os.link(path, folder / path.name)
        os.link(stage / manifest, folder / manifest)
        return summary
