# 直线轴，怎么走出圆弧？

| 视频 | 看什么 |
| --- | --- |
| [三轴如何走弧：下载 1080p 作品短片](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴如何走弧.mp4) | 从龙门式概念机构的运动分解，看到直线、圆弧和伺服跟随。 |
| [三轴插补：下载 1080p 原生仿真录像](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴插补原生仿真.mp4) | MotionCore 自带的 Qt 上位机显示同一次仿真的 XY 投影、曲线和回放状态。 |

两条视频使用[同一条闭环仿真轨迹](../results/phase4/final_multi.csv)。轨迹依次走直线、XY 圆弧、直线，目标终点是 (40, 20, 0) mm。本次 Z 轴不动。运动约 3.639 秒，随后保持 2 秒；Qt 页面是二维投影，Blender 里的机构是用来解释三个进给轴的概念示意，不是实物设计图。

## 从头跑一次

在仓库根目录构建并运行：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target motioncore_phase4 -j2
./build/motioncore_phase4 --geometry multi-demo --profile scurve \
  --mode closed-loop --vmax-mm-s 50 --amax-mm-s2 100 \
  --jmax-mm-s3 500 --dt-ms 1 --hold-s 2 --output /tmp/三轴闭环轨迹.csv
```

1 ms 数值步长，共 5,640 个采样。按同一时刻的指令与实际位置计算，最大欧氏跟随误差为 0.582 mm。这个值不是轮廓误差。

## 在原生上位机回放

按[构建说明](../docs/BUILD_AND_RUN.md)编译 Qt 上位机。原始 CSV 部分非适用列包含空值标记；回放只取界面所需的 22 列。转接不改数值、不插值，也保留所有 5,640 个时刻。

```bash
python3 作品演示/录制工具/提取回放列.py /tmp/三轴闭环轨迹.csv /tmp/三轴界面回放.csv
```

在上位机点击「加载回放」，选择导出的文件。回放显示的是保存的仿真结果，不会再次向控制器发运动指令。


上位机录制以 1920×1080、50 帧/秒直接采集真实窗口，无音轨。[查看原帧](原生仿真界面.png) · [录制器和复现命令](录制工具/原生录像说明.md)

## 重新渲染作品短片

[三轴联动.blend](三轴联动.blend) 包含五段带中文时间标记的镜头，可直接在 Blender 里播放或改机位。另附[棚拍封面](作品封面.jpg)。

使用 Blender 4.3、Python Pillow、Noto Sans CJK SC 字体和 FFmpeg。三维机构不是加工模型；视频播放速度和仿真时间分别标注。

```bash
for shot in 开场 拆解 插补 俯视 收束; do
  blender -b -t 2 -P 作品演示/三轴定位台.py -- --full --shot "$shot" \
    --csv results/phase4/final_multi.csv --out "/tmp/三轴分镜/$shot"
done
python3 作品演示/合成作品短片.py --frames /tmp/三轴分镜 \
  --csv results/phase4/final_multi.csv --output /tmp/三轴如何走弧.mp4
```

本次改动后的核心回归 19 项、Qt 回归 3 项全部通过。轨迹窗口按横纵相同的毫米比例绘制。
