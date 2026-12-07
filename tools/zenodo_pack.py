#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Marcos Lázaro Díaz
"""Package the four simulation campaigns for Zenodo.

    zenodo_pack.py [RESULTS_DIR] [OUT_DIR]

Test protocol v0, section 7: raw logs, seeds, scripts and the deviation log
go public with the preprint, archived on Zenodo with a DOI. This writes
OUT_DIR (default results/zenodo): one ZIP per campaign holding its folder
exactly as the campaign left it, the record's README.md (from paper/zenodo/),
and SHA256SUMS.txt with the checksum of every file in the record.
"""
import hashlib
import json
import shutil
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
# Results folder, campaign number, the last deviation it includes
CAMPAIGNS = [("campaign", 1, "D8"), ("campaign-d9", 2, "D9"), ("campaign-d10", 3, "D10"),
             ("campaign-d11", 4, "D11")]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def main():
    results = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "results"
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else results / "zenodo"
    out.mkdir(parents=True, exist_ok=True)
    for folder, number, last in CAMPAIGNS:
        src = results / folder
        started = json.loads((src / "session.json").read_text()).get("started", "")[:10]
        name = f"campaign{number}_{started}_{last}"
        dst = out / f"{name}.zip"
        files = sorted(p for p in src.rglob("*") if p.is_file())
        with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            for p in files:
                z.write(p, Path(name) / p.relative_to(src))
        print(f"{dst.name}: {len(files)} files, {dst.stat().st_size / 1e9:.2f} GB", flush=True)
    shutil.copy(ROOT / "paper" / "zenodo" / "README.md", out / "README.md")
    sums = [f"{sha256(p)}  {p.name}" for p in sorted(out.iterdir())
            if p.is_file() and p.name != "SHA256SUMS.txt"]
    (out / "SHA256SUMS.txt").write_text("\n".join(sums) + "\n")
    print(f"wrote {out}/SHA256SUMS.txt")


if __name__ == "__main__":
    main()
