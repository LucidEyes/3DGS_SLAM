"""检查 ROS/OpenCV 二进制接口兼容性、Python 模块导入、CUDA 和已编译的 KNN 内核。

运行命令（Bash，将 GPU-实际UUID 替换为已分配的 GPU UUID）：
    cd /nvme/cch/3DGS_SLAM
    source deployment/server/env/activate.sh
    CUDA_VISIBLE_DEVICES=GPU-实际UUID python deployment/server/test/check_environment.py
同时验证 UniDepth 推理：
    CUDA_VISIBLE_DEVICES=GPU-实际UUID python deployment/server/test/check_environment.py --depth
"""

import argparse
import importlib
from pathlib import Path

# Conda 的 OpenCV 必须在 torchvision 之前加载其 JPEG/PNG 库。
import cv2
import numpy as np
import torch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--depth", action="store_true", help="Also run one UniDepth inference")
    args = parser.parse_args()
    for name in ("rclpy", "cv_bridge", "message_filters", "cv2", "open3d", "munch", "evo", "torchmetrics", "wandb", "unidepth", "diff_gaussian_rasterization", "simple_knn._C"):
        importlib.import_module(name)
        print(f"import {name}: OK", flush=True)
    from cv_bridge import CvBridge
    bridge = CvBridge()
    image = np.zeros((8, 8, 3), dtype=np.uint8)
    np.testing.assert_array_equal(bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(image, encoding="bgr8"), desired_encoding="bgr8"), image)
    print(f"torch={torch.__version__}, CUDA={torch.version.cuda}, numpy={np.__version__}", flush=True)
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable; run on the server with GPU device access")
    print(f"GPU={torch.cuda.get_device_name(0)}, capability={torch.cuda.get_device_capability(0)}", flush=True)
    tensor = torch.randn(128, 128, device="cuda", requires_grad=True)
    (tensor @ tensor.T).square().mean().backward()
    from simple_knn._C import distCUDA2
    points = torch.tensor([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]], device="cuda")
    distances = distCUDA2(points)
    assert distances.shape == (4,) and torch.isfinite(distances).all() and (distances > 0).all()
    torch.cuda.synchronize()
    print("CUDA forward/backward and compiled KNN kernel: OK", flush=True)
    if args.depth:
        from unidepth.models import UniDepthV2
        from unidepth.utils.camera import Pinhole
        model_dir = Path(__file__).resolve().parents[3] / ".deployment/models/unidepth-v2-vitl14"
        model = UniDepthV2.from_pretrained(str(model_dir), strict=True).eval().to("cuda")
        rgb = torch.randint(0, 255, (3, 120, 160), dtype=torch.uint8)
        intrinsic = torch.tensor([[140., 0., 80.], [0., 140., 60.], [0., 0., 1.]])
        result = model.infer(rgb, Pinhole(K=intrinsic.unsqueeze(0)))
        depth = result["depth"]
        assert depth.shape[-2:] == (120, 160) and torch.isfinite(depth).all() and (depth > 0).all()
        print(f"UniDepth inference: OK; depth shape={tuple(depth.shape)}", flush=True)


if __name__ == "__main__":
    main()
