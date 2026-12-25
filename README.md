# TrajQuality · MoonBit

这是 2026-12-24 已有的轨迹分析原型，不是已完成的比赛交付。输入一段二维位姿序列，返回相对第一帧的轨迹统计。示例全部为合成数据，不含真实机器人日志。

## 本地运行

安装 [MoonBit 工具链](https://www.moonbitlang.com/download/) 后，在本目录执行：

```sh
moon check
moon test
moon run cmd/demo
```

示例的四帧数据定义在 `cmd/demo/main.mbt`：最后半秒位置不变。应看到时长 2 s、路径长约 1.515 m、前向净位移 1.5 m、横向 RMS 0.15 m、低速时长占比 0.25。

## 接口与范围

- `trajectory.mbt`：`analyze(samples, stall_speed_mps)`。每帧包含秒 `t`、米 `x/y`、弧度 `heading`，要求时间严格递增。返回 `Result[Summary, String]`；13 个统计量的定义可见 `pkg.generated.mbti`。
- `trajectory_test.mbt`：7 个既有测试，原点变换、非均匀采样、角度环绕、低速阈值和输入检查均有覆盖。
- **不是任务验收器。**“前向”取首帧航向，不一定等于指令方向。仅有稀疏位姿时，无法判断间隔内是否丢帧、是否奉命停车，或车轮是否打滑。跨零或环绕时的平均绝对偏角也可能受采样划分影响。没有实现设计图上的交互仪表盘。

## 来源与许可

库、接口、构建清单、测试和示例均来自 2026-12-24 的 AI 辅助预研原型；此次整理保留其源码，不补造历史，也不把原型算作赛期增量。此技术说明不代替参赛人自己的申报说明。保留原包 [MIT 许可](LICENSE)。
