#!/usr/bin/env python3
"""Turn a YOLO26 depth model into one the RK3588's NPU runs: WEIGHTS WIDTH HEIGHT FOLDER.

Unlike Ultralytics' own export, it stops at the logarithm of the depth, at a
quarter of the size. That is all depth.py needs, and 16-bit numbers hold it well.
Not reduced to 8 bits: that needs hundreds of example pictures with known depth,
and Ultralytics measured large errors from too few.
"""
import sys
import types
from pathlib import Path

import onnxslim
import torch
from rknn.api import RKNN
from ultralytics import YOLO


def main():
    weights, width, height, folder = Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), Path(sys.argv[4])
    net = YOLO(weights).model.fuse().eval().float()
    head = net.model[-1]
    head.export = True
    head.forward = types.MethodType(lambda s, x: s.cal_a * s.log_depth(x) + s.cal_b, head)
    # depth.py reads the size from the name.
    onnx = folder / f"{weights.stem.removesuffix('-depth')}-{width}x{height}.onnx"
    torch.onnx.export(net, torch.zeros(1, 3, height, width), str(onnx), opset_version=17,
                      input_names=["image"], output_names=["log_depth"])
    onnxslim.slim(str(onnx), str(onnx))

    rknn = RKNN()
    rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform="rk3588")
    for step in (lambda: rknn.load_onnx(str(onnx)), lambda: rknn.build(do_quantization=False),
                 lambda: rknn.export_rknn(str(onnx.with_suffix(".rknn")))):
        if step() != 0:
            raise SystemExit("rknn-toolkit2 failed, see above")


if __name__ == "__main__":
    main()
