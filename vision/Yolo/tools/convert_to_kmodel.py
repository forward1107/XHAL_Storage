"""K230 模型转换 — 带 PTQ 量化 (NoClip)"""
import nncase, os, glob
import numpy as np

ONNX_PATH = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo/runs/detect/train/weights/best.onnx"
OUTPUT_PATH = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo/models/steel_ball_custom.kmodel"
CALIB_DIR = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo/dataset/calibration"

print("=" * 50)
print("ONNX → KModel (带 PTQ 量化)")
print("=" * 50)

# ---- 1. 准备校准图 ----
os.makedirs(CALIB_DIR, exist_ok=True)
calib_files = glob.glob(os.path.join(CALIB_DIR, "*.jpg"))
if len(calib_files) < 3:
    train_dir = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo/dataset/train/images"
    import shutil
    for i, f in enumerate(sorted(glob.glob(os.path.join(train_dir, "*.jpg")))[:20]):
        dst = os.path.join(CALIB_DIR, os.path.basename(f))
        if not os.path.exists(dst):
            shutil.copy(f, dst)
    calib_files = glob.glob(os.path.join(CALIB_DIR, "*.jpg"))
print("  校准图: %d 张" % len(calib_files))

# ---- 2. 加载并预处理校准图 (PTQ 需要 float32) ----
from PIL import Image
calib_data = []
for f in calib_files[:20]:
    img = Image.open(f).resize((320, 320))
    arr = np.array(img, dtype=np.float32) / 255.0   # 归一化到 [0,1]
    if len(arr.shape) == 2:
        arr = np.stack([arr] * 3, axis=-1)
    arr = arr.transpose(2, 0, 1)[np.newaxis, :, :, :]  # NCHW, float32
    calib_data.append(arr)

# ---- 3. 配置编译 (含 PTQ) ----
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
import _nncase
ptq_opts = nncase.PTQTensorOptions()
ptq_opts.calibrate_method = "Kld"
ptq_opts.samples_count = len(calib_data)
# 校准数据要转为 RuntimeTensor
ptq_opts.cali_data = [_nncase.RuntimeTensor.from_numpy(d) for d in calib_data]
ptq_opts.quant_type = "uint8"
ptq_opts.w_quant_type = "uint8"
compiler.use_ptq(ptq_opts)

# ---- 6. 编译 + 导出 ----
compiler.compile()
kmodel = compiler.gencode_tobytes()

with open(OUTPUT_PATH, "wb") as f:
    f.write(bytes(kmodel))

size_kb = os.path.getsize(OUTPUT_PATH) / 1024
print("=" * 50)
print("转换完成! 大小: %.1f KB" % size_kb)
print("=" * 50)
