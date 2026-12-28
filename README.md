# S10 低速指令响应实验

[云深处开源悬赏 1](https://developer.deeprobotics.cn/community/t/1-20-000-s10/336) · [原厂 SDK 基线](https://github.com/DeepRoboticsLab/sdk_deploy/tree/603206852b92bdc9c7214ce55c9b5b28efe434b5) · [评测与调参方法](METHOD.md) · [逐项结果](results/summary.csv)

**当前仅有离线仿真和动作回放，申请官方协助复测。** 未连接任何实机，未测关节温度。Codex 参与方案设计、代码、自动化实验和结果核对。此仓库没有实机启动或通信程序。

候选方案用原厂网络处理常规运动，在低速段加入滚轮速度参考、周期性步态和基于观测的速度反馈，松开指令时逐渐停稳。外部模型沿用原版，新增参数及状态更新逻辑均在本仓库。相位、传感器历史和停止过渡需要跨帧保留，不能把参数 JSON 直接替换为原 SDK 的 policy.onnx。

## 1. 三条独立指令

同一环境、同一起始状态下连续给定 10 秒指令，另两分量置零。表中为完整指令段的净位移或航向变化除以 10 秒。力矩指标取候选相对基线的比值。

| 单轴指令 | 原厂目标轴均速 | 候选目标轴均速 | 16 路均方力矩总和比 | 最大单关节均方力矩比 |
|---|---:|---:|---:|---:|
| 前进 0.05 m/s | 0.013032 | 0.048467 | 23.13% | 23.97% |
| 横移 0.05 m/s | 0.000360 | 0.049280 | 58.27% | 73.68% |
| 偏航 0.05 rad/s | −0.005022 | 0.047814 | 52.73% | 64.91% |

![前进、横移与偏航的配对仿真轨迹](results/response.png)

[六组正反向对照](results/eval-directions.jsonl) · [每帧轨迹与力矩指标](results/trajectory.csv) · [不同持续时间](results/eval-durations.jsonl)

60 秒正向测试中，前进约 2.98 m，横移约 3.04 m，偏航约 2.99 rad。横移时仍有约 6.9 cm 前后漂移和约 0.092 rad 的航向变化。速度、地面条件和控制延迟改变时表现会变化。命令结束后仍有短暂过渡，例如十秒正横移结束后的三秒内净航向又变化了约 0.055 rad。

## 2. 成功和不足

- 原版与候选共 133 对仿真。六组正反向、十二组不同时长、五十一组扰动和四十二组幅值扫描共 111 个单轴场景。其中 111 组的目标轴方向符合指令。在全部 133 组候选仿真中，有 0 组触发预设的失稳判据。
- [常规运动](results/eval-regular.jsonl)的前进、加速前进、横移和转向四对样本中，候选未切入低速分支，逐帧位姿和力矩与基线一致。
- [越障](results/eval-obstacle.jsonl)比较两种接近方式与五个高度。原版和候选都通过 20、45、65、80 mm。两种接近方式都未通过 110 mm。先低速后加速的 80 mm 场景里，候选在固定时间内前进约 1.82 m，原版约 1.98 m。
- 移动与站立不能只比较最终位移。低速横移和偏航有实际抬轮动作，也有可测的姿态起伏。十秒正横移中横滚、俯仰角速度的合并均方根由约 0.0012 升至 0.1331 rad/s，偏航测试由约 0.0012 升至 0.1285 rad/s。两段基线的目标轴几乎未动。步态平顺性和观感仍需评审。
- 仿真力矩平方没有计入铜阻、机械传动损耗、环境温度或散热。这 133 组中未出现总指标上升。其中 5 组的最大单关节均方力矩升高，最高比值为 125.76%。 不能据此认定关节温度达标。
- 步幅限制会使较大的侧向指令出现饱和。请同时看[幅值扫描](results/eval-linearity.jsonl)、[环境和采样扰动](results/eval-variation.jsonl)、[复合指令](results/eval-mixtures.jsonl)。实验场景为开发与回归用途，未做独立实机盲测。

## 3. 复现

评测依赖官方 SDK 的 S10.xml、网格文件和 policy.onnx。保留上游项目许可与原始文件。推荐选择无空格、无特殊字符的短路径。部分 Windows 版本的 MuJoCo 对含非 ASCII 字符的绝对路径支持不完整。

实测环境使用 Windows x86_64、Python 3.12.11、MuJoCo 3.4.0、NumPy 1.26.4 和 ONNX Runtime 1.24.4 的单线程 CPU 后端。模型动力学 1,000 Hz，策略 50 Hz。标准复测采用完整 MJCF。涉及碰撞接触或摩擦临界状态时，跨平台结果可能有差异。

图表可由 motion_plot.py 按原始轨迹重新生成，只有重新绘图需要 Matplotlib。仅核对已有记录时无需安装第三方包。在仓库目录执行以下命令。

```sh
python audit_results.py
```

重跑时从当前仓库目录开始。下面的示例用一个独立的本地 SDK 检出目录和新的 Python 虚拟环境。Windows 的解释器路径为 .venv/Scripts/python.exe。不要指定已有结果目录。

```sh
git -c core.autocrlf=false clone https://github.com/DeepRoboticsLab/sdk_deploy.git ../sdk_deploy
git -C ../sdk_deploy checkout --detach 603206852b92bdc9c7214ce55c9b5b28efe434b5
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python repeat.py --sdk ../sdk_deploy --output new-check
.venv/bin/python repeat.py --sdk ../sdk_deploy --output new-all --all --cpp
```

首个重跑命令只评测六条核心指令。第二个命令另需 g++，复测全部 133 对，生成汇总表、C++ 闭环对照和动作重放输入。没有发送 ROS 消息，不打开硬件设备。[完整环境版本](requirements-win.txt) · [调参命令记录](search/commands.txt) · [重建入选参数](recover.py)

## 4. C++ 独立验证

[离线适配器](motion_core.hpp)使用显式的观测、原厂网络输出和独立回合状态。每次调用只生成待比较的动作向量。[Windows 回放与闭环结果](results/portable.log) · [C++ 六对结果](results/portable-directions.jsonl) · [Linux 与 AArch64 回放](results/replay-check.log)

在随附六段仿真轨迹中，3,900 帧共 62,400 个动作分量。Windows、Linux x86_64 和 QEMU AArch64 回放相对 Python 的最大绝对差约为 2.39 × 10⁻⁷。另在 Windows 做 6,120 帧合成切换检查。AArch64 验证仅回放模拟输入，没有在 ARM 上运行闭环物理仿真。

```sh
g++ -O2 -std=c++17 -fno-fast-math replay_core.cpp -o replay
./replay new-all/eval.bin
aarch64-linux-gnu-g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off -static replay_core.cpp -o replay-arm
qemu-aarch64-static ./replay-arm new-all/eval.bin
```

## 5. 申请核查

希望官方团队先评审控制结构、软件接口和切换条件，再决定是否安排受控实机测试。需要重点复核实际位移和转向、松手停稳、常规步态与越障、逐关节温度曲线和不同地面的适应性。当前没有满足全部验收条件的实机结论。

本实验代码与新增参数采用 [BSD 3-Clause](LICENSE)。基线来源为 [DeepRoboticsLab/sdk_deploy](https://github.com/DeepRoboticsLab/sdk_deploy)，保留[上游许可](licenses/upstream-sdk.txt)。未重新分发原厂模型和运行时二进制文件。
