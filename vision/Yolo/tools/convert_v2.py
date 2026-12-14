"""K230 模型转换 v2 — 正确的 PTQ 量化流程"""
import nncase, os, glob, _nncase
import numpy as np
from PIL import Image

# 路径
BASE = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo"
ONNX_PATH = os.path.join(BASE, "runs/detect/train-2/weights/best.onnx")
OUTPUT_PATH = os.path.join(BASE, "models/steel_ball_v2.kmodel")
TRAIN_DIR = os.path.join(BASE, "dataset/train/images")

print("=" * 50)
print("ONNX → KModel v2 (带 PTQ 量化)")
print("=" * 50)

# ---- 1. 检查 ONNX 是否存在 ----
if not os.path.exists(ONNX_PATH):
    # 先从 .pt 导出 ONNX
    print("ONNX 不存在，先导出...")
    os.system(f"cd {BASE} && python -c \"from ultralytics import YOLO; model = YOLO('runs/detect/train-2/weights/best.pt'); model.export(format='onnx', imgsz=320, batch=1, opset=12, dynamic=False)\"")
    
if not os.path.exists(ONNX_PATH):
    print("ONNX 导出失败!")
    exit(1)
print("ONNX:", ONNX_PATH)

# ---- 2. 准备校准图 (20张) ----
calib_files = sorted(glob.glob(os.path.join(TRAIN_DIR, "*.jpg")))[:20]
print("校准图: %d 张" % len(calib_files))

calib_data = []
for f in calib_files:
    img = Image.open(f).resize((320, 320))
    arr = np.array(img, dtype=np.float32) / 255.0
    if len(arr.shape) == 2:
        arr = np.stack([arr] * 3, axis=-1)
    arr = arr.transpose(2, 0, 1)[np.newaxis, :, :, :]
    calib_data.append(arr)

# ---- 3. 配置编译 ----
opts = nncase.CompileOptions()
opts.target = "k230"
opts.input_file = ONNX_PATH
opts.input_layout = "NCHW"
opts.input_shape = [1, 3, 320, 320]
opts.input_type = "uint8"
opts.preprocess = False

compiler = nncase.Compiler(opts)

# ---- 4. 导入 ONNX ----
with open(ONNX_PATH, "rb") as f:
    compiler.import_onnx(f.read(), nncase.ImportOptions())

# ---- 5. PTQ 校准 ----
ptq_opts = nncase.PTQTensorOptions()
ptq_opts.calibrate_method = "Kld"
ptq_opts.samples_count = len(calib_data)
ptq_opts.cali_data = [_nncase.RuntimeTensor.from_numpy(d) for d in calib_data]
ptq_opts.quant_type = "uint8"
ptq_opts.w_quant_type = "uint8"
compiler.use_ptq(ptq_opts)

# ---- 6. 编译 + 导出 ----
print("正在编译（需几分钟）...")
compiler.compile()
kmodel = compiler.gencode_tobytes()

with open(OUTPUT_PATH, "wb") as f:
    f.write(bytes(kmodel))

size_mb = os.path.getsize(OUTPUT_PATH) / 1024 / 1024
print("=" * 50)
print("完成! 大小: %.1f MB" % size_mb)
print("路径: %s" % OUTPUT_PATH)
print("=" * 50)
