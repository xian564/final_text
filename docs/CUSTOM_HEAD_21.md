# 自定义 21 行头：实现说明

## 1. 为什么是 21
```
4  颜色（蓝/红/白/紫，sigmoid）
9  编号（0,1-4,6,7,8，sigmoid）
8  四个角点 (x,y) ×4
= 21
```
标准 YOLO pose 头：
```
4 + nc + 8
```
`nc=1` 时只有 13 行，所以训不出 21 行。

## 2. 结构
Backbone/Neck 不变，只换 Head：
```
P3(64,60,80) ─┬─ 1x1 Conv → 4   (颜色)
              ├─ 1x1 Conv → 9   (编号)
              └─ 1x1 Conv → 8   (关键点)
P4/P5 同样
三档 concat → 1x21x6300
```

## 3. 最小可运行代码
`scripts/armor_head_demo.py`：
```python
class ArmorHead(nn.Module):
    def __init__(self, ch=(64,128,256), nc_color=4, nc_num=9, nkpt=8):
        self.color = nn.ModuleList([nn.Conv2d(c, nc_color, 1) for c in ch])
        self.num   = nn.ModuleList([nn.Conv2d(c, nc_num,   1) for c in ch])
        self.kpt   = nn.ModuleList([nn.Conv2d(c, nkpt,     1) for c in ch])

    def forward(self, feats):
        outs = [torch.cat([self.color[i](f), self.num[i](f), self.kpt[i](f)], 1)
                for i, f in enumerate(feats)]
        return torch.cat([o.flatten(2) for o in outs], dim=2)
```
实测：
```
output shape: (1, 21, 6300)
```

## 4. 标签要改
一行 13 个数不够，需要：
```
color  number  cx cy w h  x1 y1 x2 y2 x3 y3 x4 y4
```
- `color`：0–3
- `number`：0–8
- 后面同现有 pose 标签

数据集加载器要返回两个分类标签 + 关键点。

## 5. 损失
```python
loss_color = BCEWithLogitsLoss()(pred_color, target_color)   # 4 类 sigmoid
loss_num   = BCEWithLogitsLoss()(pred_num,   target_num)     # 9 类 sigmoid
loss_kpt   = WingLoss / L1(pred_kpt, target_kpt)             # 8 维
loss = w1*loss_color + w2*loss_num + w3*loss_kpt
```
颜色和编号是**多标签**，不能当成互斥的 softmax 单类。

## 6. 接进 Ultralytics
标准 `Pose` 头在：
```
ultralytics/nn/modules/head.py  -> class Pose(Detect)
ultralytics/models/yolo/pose/   -> v8Pose loss
```
两种做法：
1. **子类化**：继承 `Pose`，重写 `forward` 和 `decode`，让通道变 21；
2. **自定义模型**：backbone/neck 用 ultralytics，head 用上面的 `ArmorHead`，
   训练循环自己写（不依赖 `yolo pose train`）。

## 7. 导出验证
```python
torch.onnx.export(model, dummy, "armor21.onnx", opset=12,
                  input_names=["images"], output_names=["output"])
```
检查：
```
input  : 1x3x480x640
output : 1x21x6300
```

## 8. 更省事的替代方案（推荐赶时间）
不训练 21 行，拆成三个模型：
1. 标准 YOLO pose（4 点，13 行）；
2. 颜色分类器（4 类，裁装甲板图）；
3. 编号分类器（9 类，裁装甲板图）。

C++ 里：
```
pose → 四点/框 → 裁剪 → color/num 分类 → 组装 Detection
```
优点：不用改 ultralytics 头，几天能跑通；
缺点：不是单张 1x21x6300 张量，和作业模型协议不同。

## 9. 工作量
| 方案 | 工作量 | 风险 |
|---|---|---|
| 改 21 行头 | 高（头+loss+数据管线） | 中 |
| 三模型拆分 | 中 | 低 |
| 只用现有 21 行模型 | 无 | 无法重训 |

## 10. 结论
- 21 行不是标准 YOLO，是**自定义多标签头**；
- 核心就是三个 1×1 卷积拼通道 + BCE/关键点损失；
- 要真训练，先改标签格式和 loss，再谈导出。
