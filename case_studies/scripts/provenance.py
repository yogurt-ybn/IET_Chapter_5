"""Index each delivered byte stream. Acquisition hashes stay in protocol.json."""

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = Path.cwd()


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def files(folder):
    return [
        p
        for p in folder.rglob("*")
        if p.is_file()
        and not any(
            part.startswith(".") or part == "__pycache__" for part in p.relative_to(folder).parts
        )
        and p.suffix != ".pyc"
    ]


def main():
    if not (REPO / "src/iet_ch5").is_dir():
        raise SystemExit("Run provenance.py from the repository root.")
    frozen = ROOT == REPO / "case_studies"
    inputs = [REPO / "pyproject.toml", REPO / "uv.lock"]
    for name in ("src/iet_ch5", "configs", "scripts", "patches"):
        inputs.extend(files(REPO / name))
    doc = dict(
        schema="iet-ch5/book-edition-v1",
        flight_sources="See protocol.json for flight revisions, local changes and hashes of raw logs.",
        archive_base="73edb394a8bcb5caa4763def2fc5a4c7ba15b945" if frozen else None,
        inputs={str(p.relative_to(REPO)): digest(p) for p in sorted(inputs)},
        files={
            str(p.relative_to(ROOT)): digest(p)
            for p in sorted(files(ROOT))
            if p != ROOT / "provenance.json"
        },
    )
    if frozen:
        doc["acquisition_environment"] = json.loads((ROOT / "models/acquisition.json").read_text())
    (ROOT / "provenance.json").write_text(json.dumps(doc, indent=2) + "\n")


if __name__ == "__main__":
    main()
