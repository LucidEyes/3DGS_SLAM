"""Fetch the upstream V2 release matching the pinned public model weights."""

import hashlib
import json
from pathlib import Path, PurePosixPath
import tarfile
import urllib.request
import subprocess


COMMIT = "cd8b90de1f5ffac697a6d18f9cc21503c8278325"
SHA256 = "b46bef011dab9a28c902b5735ca77f5395e7110e7453124473f6bc66a25c6919"


def main():
    root = Path(__file__).resolve().parents[1]
    work = root / ".deployment"
    work.mkdir(exist_ok=True)
    archive = work / f"unidepth-{COMMIT}.tar.gz"
    if not archive.exists():
        url = f"https://api.github.com/repos/lpiccinelli-eth/UniDepth/tarball/{COMMIT}"
        temporary = archive.with_suffix(".part")
        subprocess.run(["curl", "-fL", "--retry", "2", "--connect-timeout", "15", "--max-time", "300", url, "-o", str(temporary)], check=True)
        temporary.replace(archive)
    digest = hashlib.sha256(archive.read_bytes()).hexdigest()
    if digest != SHA256:
        raise RuntimeError(f"Source archive SHA256 mismatch: {digest}")
    target = work / "unidepth-runtime"
    target.mkdir(exist_ok=True)
    with tarfile.open(archive) as source:
        for member in source:
            path = PurePosixPath(*PurePosixPath(member.name).parts[1:])
            if not path.parts or ".." in path.parts or not member.isfile():
                continue
            if path.parts[0] != "unidepth" and str(path) not in ("LICENSE", "README.md", "pyproject.toml", "requirements.txt"):
                continue
            destination = target.joinpath(*path.parts)
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_bytes(source.extractfile(member).read())
    # V2 inference does not use V1's legacy Nyström attention or the optional
    # 3D evaluation KNN extension. Avoid eagerly importing those components.
    replacements = {
        "unidepth/models/__init__.py": [("from .unidepthv1 import UniDepthV1\n", ""), ('    "UniDepthV1",\n', "")],
        "unidepth/layers/__init__.py": [("from .nystrom_attention import NystromBlock\n", ""), ('    "NystromBlock",\n', "")],
        "unidepth/utils/__init__.py": [("from .evaluation_depth import (DICT_METRICS, DICT_METRICS_3D, eval_3d,\n                               eval_depth)\n", "")],
    }
    for relative, changes in replacements.items():
        path = target / relative
        content = path.read_text()
        for before, after in changes:
            if before not in content:
                raise RuntimeError(f"Unexpected pinned source layout: {relative}")
            content = content.replace(before, after, 1)
        path.write_text(content)
    (target / "source-manifest.json").write_text(json.dumps({
        "repository": "https://github.com/lpiccinelli-eth/UniDepth",
        "commit": COMMIT,
        "archive_sha256": digest,
        "inference_only_import_patches": list(replacements),
    }, indent=2) + "\n")
    print(f"Installed UniDepth V2 runtime {COMMIT} to {target}")


if __name__ == "__main__":
    main()
