"""Download a fixed UniDepth revision to the project, without loading a GPU."""

import hashlib
import json
import os
from pathlib import Path
import time
import urllib.request


REPOSITORY = "lpiccinelli/unidepth-v2-vitl14"
REVISION = "52b349b514bd8b47642f67ac78cb7b5dc5c51dd9"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        while chunk := source.read(4 * 1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def main():
    root = Path(__file__).resolve().parents[1]
    destination = root / ".deployment/models/unidepth-v2-vitl14"
    destination.mkdir(parents=True, exist_ok=True)
    endpoint = os.environ.get("HF_ENDPOINT", "https://huggingface.co").rstrip("/")
    with urllib.request.urlopen(f"{endpoint}/api/models/{REPOSITORY}/tree/{REVISION}", timeout=60) as response:
        entries = {item["path"]: item for item in json.load(response)}
    hashes = {}
    for name in ("config.json", "model.safetensors"):
        target = destination / name
        expected = entries[name].get("lfs", {}).get("oid")
        if target.exists() and (not expected or sha256(target) == expected):
            print(f"Already downloaded: {name}", flush=True)
        else:
            temporary = target.with_suffix(target.suffix + ".part")
            for attempt in range(4):
                try:
                    # Avoid stale cached signed LFS URLs. Small config files can
                    # be fetched directly from the Git raw endpoint.
                    route = "resolve" if expected else "raw"
                    url = f"{endpoint}/{REPOSITORY}/{route}/{REVISION}/{name}"
                    if expected:
                        url += f"?download=true&deployment={time.time_ns()}"
                    offset = temporary.stat().st_size if temporary.exists() else 0
                    request = urllib.request.Request(url, headers={
                        "User-Agent": "huggingface_hub/0.31.4",
                        "Range": f"bytes={offset}-",
                    })
                    with urllib.request.urlopen(request, timeout=120) as response:
                        resume = offset > 0 and response.status == 206
                        total = offset if resume else 0
                        print(f"Downloading {name} from byte {total}", flush=True)
                        with temporary.open("ab" if resume else "wb") as output:
                            while chunk := response.read(4 * 1024 * 1024):
                                output.write(chunk)
                                total += len(chunk)
                    break
                except Exception:
                    if attempt == 3:
                        raise
                    time.sleep(2)
            digest = sha256(temporary)
            if expected and digest != expected:
                raise RuntimeError(f"Model checksum mismatch for {name}")
            temporary.replace(target)
            print(f"Downloaded {name}: {target.stat().st_size} bytes", flush=True)
        hashes[name] = sha256(target)
    (destination / "download-manifest.json").write_text(json.dumps({
        "repository": REPOSITORY, "revision": REVISION, "endpoint": endpoint, "sha256": hashes,
    }, indent=2) + "\n")
    print(destination, flush=True)


if __name__ == "__main__":
    main()
