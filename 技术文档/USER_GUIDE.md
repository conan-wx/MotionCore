# 使用说明

## 命令行场景

先完成核心构建，再从 `build-*` 目录运行各阶段程序。Phase 5 的完整管理器演示为：

```bash
./motioncore_phase5 --scenario homing --output ../results/phase5
./motioncore_phase5 --scenario nominal --output ../results/phase5
./motioncore_phase5 --scenario queue --output ../results/phase5
./motioncore_phase5 --scenario controlled-stop --output ../results/phase5
./motioncore_phase5 --scenario emergency-stop --output ../results/phase5
```

程序会输出 CSV 和事件日志；`scripts/plot_phase5.py` 可生成位置、速度、误差和驱动力图。

## 上位机界面（Qt）

1. 启动 `motioncore_gui`。
2. 点击「使能」，控制器从「未使能」切换到「待回零」。
3. 点击「回零」。三轴完成回零后，状态栏显示「就绪」。
4. 输入 X、Y、Z 目标位置和速度、加速度、加加速度上限，选择「梯形速度」或「七段 S 曲线」，再点击「直线运动」。
5. 演示圆弧时，先用「直线运动」移到 (50, 30, 10) mm，再点击「圆弧演示」。蓝色虚线是参考轨迹，绿色实线是实际轨迹。
6. 「受控停止」让各轴按规划减速。「急停」会锁存急停状态，机械轴仍按惯性与阻尼模型运动。
7. 排除故障后，点击「复位」并重新回零。
8. 「导出采样数据」保存仿真记录；「保存参数」和「读取参数」保存或恢复界面设置；「保存轨迹图」导出水平面的轨迹图。

当前界面将 X/Y 轨迹绘制为二维投影，Z 轴通过快照和遥测数值显示；它不是完整 3D 渲染器。

## 采样数据检查与离线回放

用 Python 或文本工具检查表头、有限数值和单调 `time_s`。导出来自 worker 的完整流式历史，实时遥测曲线只保留最近 10000 个采样点；当前版本支持导出、脚本分析和界面的加载回放 离线回放。回放会校验表头、有限数值和严格递增 time_s，只更新显示快照，不调用运动控制器，也不会把文件数据当作实时控制命令。

## 桌面界面验收

在 WSLg 或 Ubuntu 桌面上，依次使能、回零、执行直线和圆弧运动，再分开验证受控停止、急停、复位和重新回零。核对每一步的状态、事件日志和运动曲线。无显示环境只能执行 offscreen 自动化测试，人工操作项应记录为待验收。

