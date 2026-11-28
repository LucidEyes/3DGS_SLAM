"""安装与 Ubuntu 22.04 兼容的固定版本官方 x86_64 桥接器。

运行命令（Bash，在服务器项目根目录；本地部署时替换 cd 路径）：
    cd /nvme/cch/3DGS_SLAM
    python3 deployment/shared/install/install_bridge.py
"""

import hashlib
from pathlib import Path
import urllib.request
import zipfile


VERSION = "1.4.0"
NAME = f"zenoh-plugin-ros2dds-{VERSION}-x86_64-unknown-linux-gnu-standalone.zip"
# 固定版本官方发布归档的 SHA256 校验值。
SHA256 = "a424883ebfeadcacffc603f728d078e9d31fd37737d7e17a06efe0bbfa927028"


def main():
    root = Path(__file__).resolve().parents[3]
    target_dir = root / ".deployment"
    target_dir.mkdir(exist_ok=True)
    archive_path = target_dir / NAME
    if not archive_path.exists():
        url = f"https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds/releases/download/{VERSION}/{NAME}"
        print(f"Downloading {url}", flush=True)
        with urllib.request.urlopen(url, timeout=120) as source, archive_path.open("wb") as output:
            while chunk := source.read(1024 * 1024):
                output.write(chunk)
    digest = hashlib.sha256(archive_path.read_bytes()).hexdigest()
    if digest != SHA256:
        raise RuntimeError(f"SHA256 mismatch: {digest}; remove {archive_path} and retry")
    with zipfile.ZipFile(archive_path) as archive:
        member = next(n for n in archive.namelist() if Path(n).name == "zenoh-bridge-ros2dds")
        executable = target_dir / "bin" / "zenoh-bridge-ros2dds"
        executable.parent.mkdir(exist_ok=True)
        executable.write_bytes(archive.read(member))
        executable.chmod(0o755)
    print(f"Installed {executable}; SHA256 verified")


if __name__ == "__main__":
    main()
