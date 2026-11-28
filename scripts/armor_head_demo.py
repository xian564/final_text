#!/usr/bin/env python3
"""21 行自定义头最小示例：4 色 + 9 编号 + 8 关键点。
输出 1x21x6300（480x640 输入，P3/P4/P5）。
"""
import torch
import torch.nn as nn


class ArmorHead(nn.Module):
    def __init__(self, ch=(64, 128, 256), nc_color=4, nc_num=9, nkpt=8):
        super().__init__()
        self.color = nn.ModuleList([nn.Conv2d(c, nc_color, 1) for c in ch])
        self.num = nn.ModuleList([nn.Conv2d(c, nc_num, 1) for c in ch])
        self.kpt = nn.ModuleList([nn.Conv2d(c, nkpt, 1) for c in ch])

    def forward(self, feats):
        outs = []
        for i, f in enumerate(feats):
            # 每个尺度：4 + 9 + 8 = 21 通道
            outs.append(torch.cat([self.color[i](f),
                                   self.num[i](f),
                                   self.kpt[i](f)], dim=1))
        # 展平成 1x21x6300
        flat = [o.flatten(2) for o in outs]
        return torch.cat(flat, dim=2)


if __name__ == '__main__':
    # 模拟 480x640 输入的 P3/P4/P5
    p3 = torch.randn(1, 64, 60, 80)
    p4 = torch.randn(1, 128, 30, 40)
    p5 = torch.randn(1, 256, 15, 20)
    head = ArmorHead()
    out = head([p3, p4, p5])
    print('output shape:', tuple(out.shape))   # (1, 21, 6300)
