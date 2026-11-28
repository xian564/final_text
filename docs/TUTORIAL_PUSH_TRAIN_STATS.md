# 教程：推送 / NN 训练 / 编号统计

## 一、推送本地提交 + tag

### 1. 先看差多少
```bash
cd /root/catkin_ws/src/final_text
git status
git log --oneline origin/main..HEAD
```
- `git status`：确认没有未提交文件；
- `origin/main..HEAD`：列出远端没有的提交。

### 2. 推 main
```bash
git push origin main
```
输出示例：
```
8d2996a..62c2448  main -> main
```

### 3. 更新 tag 并推
```bash
git tag -f vision-final-test-submit
git push -f origin vision-final-test-submit
```
`-f` 是因为 tag 之前指向旧提交，需要强制更新。

### 4. 验证
```bash
git rev-parse --short HEAD
git rev-list -n1 vision-final-test-submit
```
两个值应相同。

---

## 二、NN 训练（CPU，从零）

### 1. 环境
```bash
# CPU 版 torch（Aliyun 镜像，约 195MB）
curl -L -o /tmp/torch.whl \
  "https://mirrors.aliyun.com/pytorch-wheels/cpu/torch-2.4.1%2Bcpu-cp38-cp38-linux_x86_64.whl"
curl -L -o /tmp/tv.whl \
  "https://mirrors.aliyun.com/pytorch-wheels/cpu/torchvision-0.19.1%2Bcpu-cp38-cp38-linux_x86_64.whl"

cd /tmp
cp torch.whl "torch-2.4.1+cpu-cp38-cp38-linux_x86_64.whl"
cp tv.whl   "torchvision-0.19.1+cpu-cp38-cp38-linux_x86_64.whl"
pip3 install --target /tmp/ai \
  "torch-2.4.1+cpu-cp38-cp38-linux_x86_64.whl" \
  "torchvision-0.19.1+cpu-cp38-cp38-linux_x86_64.whl"

pip3 install --target /tmp/ai --no-deps ultralytics
pip3 install --target /tmp/ai matplotlib pandas seaborn psutil requests scipy tqdm polars ultralytics-thop
```
说明：
- `--target /tmp/ai`：不污染系统 Python；
- 必须带 wheel 的完整文件名（含 `+cpu`、`cp38`），否则 pip 报
  `not a valid wheel filename`。

### 2. 验证
```bash
PYTHONPATH=/tmp/ai python3 -c "import torch, ultralytics; print(torch.__version__, ultralytics.__version__)"
# 2.4.1+cpu 8.4.220
```

### 3. 数据
```bash
python3 scripts/make_practice_dataset.py \
  --bag bag/red_4.bag --out practice --n 20
```
- 20 帧，16 train / 4 val；
- 标签是现有模型生成的**伪标签**。

### 4. 训练
```bash
export MPLBACKEND=Agg    # 容器没有 tkinter，必须用 Agg
PYTHONPATH=/tmp/ai python3 - <<'PY'
from ultralytics import YOLO
m = YOLO("yolov8n-pose.yaml")      # 从零，避免下载 yolov8n-pose.pt
m.train(data="practice/data.yaml", epochs=5, imgsz=320,
        batch=4, workers=0, device="cpu")
PY
```
输出：
```
5 epochs 完成
best.pt / last.pt 6.1MB
验证 mAP50 = 0（20 帧、5 epoch、从零训练，正常）
Speed: 11.5ms inference / image (CPU)
```

### 5. 导出
```bash
export MPLBACKEND=Agg
PYTHONPATH=/tmp/ai python3 - <<'PY'
from ultralytics import YOLO
YOLO("/tmp/runs/practice/weights/best.pt").export(
    format="onnx", imgsz=[480,640], opset=12, simplify=True)
PY
```
结果：`best.onnx` 13MB。

### 6. 检查形状（关键）
```bash
PYTHONPATH=/tmp/ai python3 - <<'PY'
import onnxruntime as ort
s = ort.InferenceSession("/tmp/runs/practice/weights/best.onnx",
                         providers=["CPUExecutionProvider"])
print(s.get_inputs()[0].shape)
print(s.get_outputs()[0].shape)
PY
```
输出：
```
[1, 3, 480, 640]
[1, 13, 6300]
```
**13 行不能替换作业模型 21 行**（原因见 `docs/CUSTOM_HEAD_21.md`）。

### 7. 常见错误
| 错误 | 原因/修复 |
|---|---|
| `not a valid wheel filename` | 文件名缺 `+cpu`/`cp38` |
| `No module named polars` | `pip install polars` |
| `No module named tkinter` | `export MPLBACKEND=Agg` |
| 下载 797MB 很慢 | 用 Aliyun CPU 镜像，195MB |

---

## 三、编号准确率统计

### 1. 录一段带检测的 bag
```bash
rosbag play bag/red_4.bag --clock -l
rosrun final_text detect_node_nn _model_path:=/root/catkin_ws/bag/armor_allfp32.onnx
rosbag record -O /tmp/nn_num.bag --duration=20 /ft/detection_nn
```

### 2. 统计分布/一致性
```bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
python3 /root/catkin_ws/src/final_text/scripts/eval_number_stats.py \
  /tmp/nn_num.bag /ft/detection_nn
```
输出示例：
```
frames with detections: 409
number histogram  : {0: 5, 4: 404}
single det        : 409
multi, same number: 0
multi, diff number: 0
frame consistency : 100.0%
```
字段解释：
- `histogram`：各编号出现次数；
- `single det`：一帧只有一个检测；
- `multi, same/diff`：多检测时编号是否一致；
- `consistency`：帧内编号一致比例。

### 3. 算“准确率”需要人工基准
脚本只给分布/一致性；准确率要人工抽帧：
```
准确率 = 编号正确的帧 / 有检测的帧
```
建议抽 20–30 帧，记到表格里。

### 4. 常见问题
| 现象 | 原因 |
|---|---|
| 全是 0 | 模型没加载/阈值过高 |
| 同一帧多个编号 | 多目标/跳板 |
| 编号为 5 | 类别 5 不使用，代码置 0 |

---

## 四、三条命令汇总
```bash
# 1. push
git push origin main && git push -f origin vision-final-test-submit

# 2. 训练
MPLBACKEND=Agg PYTHONPATH=/tmp/ai python3 scripts/train_practice.py

# 3. 编号统计
python3 scripts/eval_number_stats.py /tmp/nn_num.bag /ft/detection_nn
```
