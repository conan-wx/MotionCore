# 三轴运动控制仿真

用 C++ 模拟三轴进给和串级伺服，在 Qt 上位机对比指令轨迹与跟踪轨迹。首页这次回放的是 XY 平面内的直线、四分之一圆弧和直线，Z 轴保持不动。

## 演示视频

### 三维演示：三轴联动与圆弧插补

[![三轴联动与圆弧插补](作品演示/三轴如何走弧.webp)](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴如何走弧.mp4)

[下载 1080p 原片](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴如何走弧.mp4) · 30 秒，无声。机构为 Blender 示意，运动沿用仿真记录。

### 原生录像：上位机轨迹回放

[![上位机轨迹与速度回放](作品演示/原生仿真预览.webp)](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴插补原生仿真.mp4)

[下载 1080p 原片](https://raw.githubusercontent.com/conan-wx/MotionCore/main/作品演示/三轴插补原生仿真.mp4) · 约 6 秒，无声。左侧比较 XY 轨迹，右侧显示三轴速度。

两段视频使用[同一组仿真数据](试验结果/多轴插补/final_multi.csv)，没有接入实体设备。[视频与录制方法](作品演示/README.md)

## 目录

| 目录 | 内容 |
| --- | --- |
| [作品演示](作品演示) | 录像、三维场景、录制方法 |
| [程序源码](程序源码) | 控制算法、接口、上位机和命令行入口 |
| [技术文档](技术文档) | 数学模型、操作说明、分阶段试验与验收 |
| [试验结果](试验结果) | 轨迹数据、曲线和测试日志 |
| [复现工具](复现工具) | 从 CSV 生成试验曲线 |
| [自动测试](自动测试) | 控制器、轨迹规划和上位机测试 |

## 本地运行

核心仿真需要 C++17 和 CMake。上位机另需 Qt 6，见[构建与运行](技术文档/构建与运行.md)。

```bash
cmake -S . -B build
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

[上位机使用说明](技术文档/上位机使用说明.md) · [多轴插补试验](技术文档/多轴插补.md) · [试验与验收](技术文档/分阶段试验.md)
