"""训练数据准备 + 一键训练"""
import os, shutil, random

# 路径
BASE = "C:/Users/Xuchengshuo/Desktop/XHAL-storage/vision/Yolo"
RAW = os.path.join(BASE, "dataset", "raw")
LABELS = os.path.join(BASE, "dataset", "labels")
TRAIN_IMG = os.path.join(BASE, "dataset", "train", "images")
TRAIN_LBL = os.path.join(BASE, "dataset", "train", "labels")
VAL_IMG = os.path.join(BASE, "dataset", "val", "images")
VAL_LBL = os.path.join(BASE, "dataset", "val", "labels")

# 清空旧目录
for d in [TRAIN_IMG, TRAIN_LBL, VAL_IMG, VAL_LBL]:
    if os.path.exists(d):
        shutil.rmtree(d)
    os.makedirs(d)

# 收集图片-标注配对
pairs = []
for f in os.listdir(RAW):
    if f.lower().endswith(('.jpg', '.jpeg', '.png')):
        name = os.path.splitext(f)[0]
        label_file = name + ".txt"
        label_path = os.path.join(LABELS, label_file)
        if os.path.exists(label_path):
            pairs.append((f, label_file))

print("有效配对: %d 张" % len(pairs))

# 随机打乱 (seed固定, 可复现)
random.seed(230)
random.shuffle(pairs)

# 8:2 划分
split = int(len(pairs) * 0.8)
train_pairs = pairs[:split]
val_pairs = pairs[split:]

# 复制文件
for img_name, lbl_name in train_pairs:
    shutil.copy(os.path.join(RAW, img_name), os.path.join(TRAIN_IMG, img_name))
    shutil.copy(os.path.join(LABELS, lbl_name), os.path.join(TRAIN_LBL, lbl_name))

for img_name, lbl_name in val_pairs:
    shutil.copy(os.path.join(RAW, img_name), os.path.join(VAL_IMG, img_name))
    shutil.copy(os.path.join(LABELS, lbl_name), os.path.join(VAL_LBL, lbl_name))

print("训练集: %d 张" % len(train_pairs))
print("验证集: %d 张" % len(val_pairs))
print("划分完成!")
