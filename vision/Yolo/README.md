# Vision / YOLO

本目录保存 K230/钢球识别项目中整理出来的 YOLO 工具脚本，主要用于数据集校验、模型转换（ONNX → kmodel）和部署前检查。

## 已保留

`tools/` 下的脚本：

- `prepare_dataset.py`、`validate_dataset.py`、`validate_annotations.py`：数据集准备与标注检查；
- `convert_to_kmodel.py`、`convert_k230.ps1`、`convert_v2.py`、`onnxsim.py`：模型转换与 ONNX 简化；
- `setup_kmodel_windows.ps1`：Windows 下的环境安装脚本；
- `validate_kmodel.py`：转换结果检查；
- `camera_capture.py`：采集样本。

## 未提交的内容

以下内容已通过仓库根目录 `.gitignore` 排除，避免把数据和权重塞进 Git：

- `dataset/`：训练/验证图片与标注；
- `外部/`：外部仓库、安装包与样例；
- `runs/`：训练输出；
- `models/`：`.kmodel` / `.pt` 权重；
- `tools/test_yolov8/`、`tools/calibration_data/`：测试图片与校准数据。

如果需要在另一台机器复现，请自备数据集与权重，或把权重放到 GitHub Releases / Git LFS。

## 注意

这些脚本是项目开发中的工具，不保证在任意环境开箱即用；路径和模型名请按本机环境修改。
