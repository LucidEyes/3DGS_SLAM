"""仅依赖标准库的 nvidia-smi 辅助工具，显存用量以 MiB 为单位。

本文件是公共工具模块，没有独立的主函数入口。终端调用示例（Bash）：
    cd /nvme/cch/3DGS_SLAM
    python3 -c 'from deployment.server.run.gpu_metrics import query_gpus; print(query_gpus())'
该命令仅查询 nvidia-smi，不启动 GPU 计算。
"""

import csv
from datetime import datetime
import io
import json
import math
from pathlib import Path
import subprocess
from zoneinfo import ZoneInfo


def timestamp():
    return datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(timespec="seconds")


def atomic_json(path, data):
    path = Path(path)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    temporary.replace(path)


def query_gpus():
    result = subprocess.run([
        "nvidia-smi", "--query-gpu=index,uuid,name,memory.used,memory.total,utilization.gpu",
        "--format=csv,noheader,nounits",
    ], capture_output=True, text=True, check=True, timeout=15)
    rows = []
    for row in csv.reader(io.StringIO(result.stdout), skipinitialspace=True):
        if not row:
            continue
        gpu = dict(index=int(row[0]), uuid=row[1].strip(), name=row[2].strip(),
                         memory_used_mib=float(row[3]), memory_total_mib=float(row[4]),
                         utilization_percent=float(row[5]))
        if (not all(math.isfinite(gpu[key]) for key in ("memory_used_mib", "memory_total_mib", "utilization_percent"))
                or not 0 <= gpu["utilization_percent"] <= 100
                or gpu["memory_used_mib"] < 0 or gpu["memory_total_mib"] <= 0):
            raise ValueError(f"Invalid GPU metrics: {row}")
        rows.append(gpu)
    if not rows:
        raise RuntimeError("nvidia-smi returned no GPUs")
    return rows


def compute_processes(uuid):
    result = subprocess.run([
        "nvidia-smi", "--query-compute-apps=gpu_uuid,pid,used_memory",
        "--format=csv,noheader,nounits",
    ], capture_output=True, text=True, check=True, timeout=15)
    return [dict(pid=int(row[1]), memory_used_mib=float(row[2]))
            for row in csv.reader(io.StringIO(result.stdout), skipinitialspace=True)
            if row and row[0].strip() == uuid]
