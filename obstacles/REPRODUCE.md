# 复现 S10 低速与巡航交接实验

本目录依赖同一提交中的[根目录](../README.md)和[横向修正](../lateral/README.md)，请保留原始换行并从仓库根目录运行。所有脚本只读仿真输入与离线结果。无须 ROS、设备或网络连接。下载外部依赖后建议在独立环境运行。Codex 参与实现和复核。

在 Windows 上请特别注意 Git 换行设置。以下示例在空的工作目录中获取分支。使用 Git 归档时也请指定同样的换行设置。

```sh
git -c core.autocrlf=false clone --single-branch --branch obstacle-replay https://github.com/BryceWinston/s10-low-speed-sim.git
cd s10-low-speed-sim
```

## 1. 表格校验

仅用 Python 3.10 以上的标准库。以下程序校验压缩记录、输入和代码的指纹，在新临时目录中重新计算各汇总表，检查每次位移、负荷和 C++ 对照。这里不会重新运行物理仿真。

```sh
python3 -B obstacles/check_passages.py
```

新结果中 `trials.csv` 每组有三行。分别是原厂网络、Python 候选和 C++ 候选。三者在同一 MuJoCo 环境各自执行完整闭环。原厂和候选从相同的稳定状态启动。表中 `row` 为输入文件内的零起始序号。`overview.csv` 的 `_both` 表示该方法与原厂均通过净距离判据的子集。注意原厂行与自身比较时，这个子集是原厂通过的所有组。

## 2. 环境与原厂文件

测量环境为 Ubuntu 24.04 x86_64，Python 3.12.3、NumPy 1.26.4、MuJoCo 3.4.0、ONNX Runtime 1.24.4、G++ 13。使用 CPU 单线程推理。原厂依赖取自 [SDK 6032068](https://github.com/DeepRoboticsLab/sdk_deploy/tree/603206852b92bdc9c7214ce55c9b5b28efe434b5)。使 Git LFS 文件完整可用，保留原厂模型、XML、网格、策略与目录结构。请使用干净的仓库副本。无需安装机器人运行环境。

```bash
set -e
export SDK="$(realpath ../sdk_deploy)"
test "$(git -C "$SDK" rev-parse HEAD)" = 603206852b92bdc9c7214ce55c9b5b28efe434b5
export OUT="$(mktemp -d)"
python3.12 -m venv "$OUT/venv"
source "$OUT/venv/bin/activate"
python -m pip install -r requirements.txt
export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
python -B obstacles/recreate_inputs.py
```

运行器会读取并验证原始策略和场景的 SHA-256。生成试验适配器时，只在新的输出目录中处理 Python 源码、动作系数与 C++ 头文件。请勿让输出路径位于任一源码树内。每次重跑使用全新空目录。

## 3. 快速检查和全量回放

```bash
probe() {
    name="$1"
    dest="$OUT/$name"
    python -B obstacles/passage.py --source . --sdk "$SDK" --mode pairs \
        --params obstacles/selected.json --episodes "obstacles/inputs/$name.json" --out "$dest"
    python -B obstacles/passage_table.py "obstacles/inputs/$name.json" \
        "$dest/pairs.jsonl" "$dest/stats"
    g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off -I"$dest/adapter" \
        obstacles/handoff_check.cpp -o "$dest/check"
    "$dest/check" "$dest/handoff.bin"
}
probe probe
```

先独立核对 6 个短例。随后可按需选用以下步骤。原有 133 组使用 `full`，其余各批分别使用自身的输入。各批总计数不包括快速检查。

```bash
python -B obstacles/passage.py --source . --sdk "$SDK" --mode full \
    --params obstacles/selected.json --out "$OUT/regression"
probe history
probe validation
probe flat
python -B obstacles/passage_charts.py "$OUT/validation/stats/trials.csv" "$OUT/figures"
```

新仿真按 1 毫秒物理步长运行。每 20 毫秒记录一次全身位姿。轮位复核使用圆柱碰撞体的半径和半长计算外接球半径。沿世界 x 轴分别记录起步、巡航结束、停车末段的纵向净空，沿世界 y 轴检查侧面余量。轮心高度与台阶上表面加轮半径的差额会受轮倾角和接触形变影响，只作诊断。判据见 [ledge_geometry.py](ledge_geometry.py)。

`replay.jsonl.gz` 是压缩后的逐组计算结果。负荷表的 `j0` 到 `j15` 与 [rig.py](../rig.py) 中的 ORDER 一致。每条腿按 hipx、hipy、knee、wheel 排列，腿顺序为左前、右前、左后、右后。command 只统计低速和巡航段的平均平方力矩，with_stop 加入停车段。peak_100 和 peak_1000 为包含停车段的滑动均方力矩峰值，窗口为 100 和 1000 毫秒。abs_work 用每 5 毫秒采样的关节速度和执行器力矩估算绝对机械功。统计“更高”时，阈值是大于原厂数值加 0.000001。接触仿真会受平台与数值库影响。

## 4. 参数筛选

低速权重与反馈的搜索代码、配置和记录保留在[此前版本](../lateral/README.md)。横移沿用 balanceB 的第 1457 组及其方向反馈。新增部分是 13 个手工设定、经仿真对比的数值，没有训练其他神经网络。[候选表](candidates.json) 14 号即 [selected.json](selected.json)。

顺序为轮速下降阈值、修正帧数、前后两组修正系数、俯仰限制和缓降范围、累计低速帧阈值、间隔帧数、受阻参考速度削减比例、预测时长、横滚限制、跟踪偏差余量和轮速突降阈值。速率和重力向量均用模型观测值。完整条件见 [Python 逻辑](gentler.py)、[最终门控](patch_damping.py)和 [C++ 等价实现](tilt_aware.inc)。

筛选阶段对 42 个有意选入的困难场景比较 20 个候选，再在 182 个场景及过去的 122 个台阶上缩小范围。14 号保留了这两批中所有原厂通过例。182 组中 0 号比 14 号多通过 10 组，但总均方力矩高于原厂的分别为 12 和 3 组，最大倾角也更大。综合两项考虑，选择 14 号。

```bash
study() {
    name="$1"
    shift
    python -B obstacles/screen_response.py --source . --sdk "$SDK" \
        --settings obstacles/candidates.json --out "$OUT/$name" "$@"
}
study diagnostic --replay obstacles/inputs/contact_study.json --include {0..19}
study selection --kind extended --count 182 --seed 5072213 --include 0 1 3 14 17
study previous --kind nominal --count 122 --seed 897521 --include 0 14 17
```

筛选器只用于从低速切到直行巡航的固定流程。最终适配器额外确认前面至少有 20 帧低速直行，输出统计来自这个完整实现。筛选记录在 [42 组](search/dampingStudy.csv)、[182 组](search/dampingHoldA.csv) 和 [122 组](search/damping122.csv)。后续的 168 与 212 组在参数确定后生成。52 组平路用来检查误触发。

## 5. 可选的 ARM 离线程序检查

```bash
d="$OUT/validation"
aarch64-linux-gnu-g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off -static \
    -I"$d/adapter" obstacles/handoff_check.cpp -o "$d/check-arm"
qemu-aarch64-static -cpu cortex-a76 "$d/check-arm" "$d/handoff.bin"
```

独立交叉工具链可通过 `--sysroot` 指向对应的目标库。主机上用 x86_64 和 QEMU AArch64 分别重放了 736 组共 367,835 帧，每个实现核对 5,885,360 个动作输出，以及相应的模型输入。两个平台的模型输入和动作对照最大绝对差均为 0。AArch64 重放输入中包含模型计算值，**没有在 ARM 上运行 ONNX 网络或物理仿真**。快速检查与旧版回归另计。这些检查不能代替板端速度、步态、安全和温度验证。
