# 正偏航复核步骤

从本分支仓库根目录运行。所有试验都只在本地 MuJoCo 环境中执行，不连接硬件。应保留原有文件与换行。请勿向机器人下发搜索参数。

## 1. 只检查公开记录

```bash
(cd turns && sha256sum -c SHA256SUMS)
python3 -B turns/verify.py
```

这一步只需要 Python 标准库。它会在临时目录从逐组记录重新汇总表格，检查训练损失、初始向量、两秒转角条件、系数选择、指标和文件指纹。不会重新运行物理仿真。

## 2. 生成两个独立适配器

准备[上一版使用的相同 SDK 与依赖](../obstacles/REPRODUCE.md)。请保留 SDK 自带的 ONNX、XML、网格和全部相对目录。测试环境为 Linux x86_64、Python 3.12、NumPy 1.26.4、MuJoCo 3.4.0、ONNX Runtime 1.24.4 和 G++ 13。每次选取新的输出目录。脚本只会改动工作副本。

```bash
set -e
export ROOT="$PWD"
export SDK="$(realpath ../sdk_deploy)"
test "$(git -C "$SDK" rev-parse HEAD)" = 603206852b92bdc9c7214ce55c9b5b28efe434b5
export OUT="$(mktemp -d)"
python3.12 -m venv "$OUT/venv"
source "$OUT/venv/bin/activate"
python -m pip install -r requirements.txt
export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export S10_SDK="$SDK" HEADLESS_FIT=0
python -B obstacles/passage.py --source "$ROOT" --sdk "$SDK" --mode setup \
    --params obstacles/selected.json --out "$OUT/previous"
python -B turns/turn_bundle.py --source "$ROOT" --sdk "$SDK" --mode full \
    --profile turns/turn547.json --out "$OUT/revised"
```

`full` 生成适配器并依次复核七个组，共 133 对。仅需要快速检查时可在单独的输出目录使用 `quick`，只生成适配器则选 `setup`。请不要用 `-O` 关闭 Python 断言。脚本核对两份离线设置，只有 `coefficients.r` 可以发生改变。Python 系数和 C++ 头文件在本机生成的指纹见 [artifacts.json](evidence/artifacts.json)。

## 3. 四套闭环与跨架构检查

```bash
python -B turns/turn_validation.py --adapter "$OUT/revised/adapter" \
    --sdk "$SDK" --old "$OUT/previous/adapter/offline-coefficients.json" \
    --count 144 --seed 65050133 --out "$OUT/turns"
python -B turns/turn_results.py "$OUT/turns/turns.jsonl" \
    "$OUT/turns/episodes.json" "$OUT/turns/summary.csv"
g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off \
    -I"$OUT/revised/adapter" turns/turn_check.cpp -o "$OUT/check"
"$OUT/check" "$OUT/turns/handoff.bin"
```

原厂、上一版 Python、候选 Python 和候选 C++ 各自从相同的稳定状态做独立物理积分。每一组含 3 秒停车观察。偏航速度、持续性与力矩平方指标仅看运动段。输入包含不同静置时长、附加载荷、惯性参数、摩擦、阻尼、反馈噪声和动作延迟。输入与输出不经过联网服务。

可选的 ARM64 对照需要本地交叉工具链和 QEMU。这里仅重放离线数组。测试机使用 G++ 13、静态链接和 Cortex-A76 模拟，按本地交叉工具链的情况选择可执行文件名和 sysroot。

```bash
aarch64-linux-gnu-g++ -O2 -std=c++17 -fno-fast-math -ffp-contract=off -static \
    -I"$OUT/revised/adapter" turns/turn_check.cpp -o "$OUT/check-arm"
qemu-aarch64-static -cpu cortex-a76 "$OUT/check-arm" "$OUT/turns/handoff.bin"
```

`turn_check.cpp` 在此前越障记录检查程序的基础上，把单次回放可接受的帧数上限由 950 改成 5,000，以容纳 90 秒试验和停车段。数值容差不变。复核旧的 736 条交接记录时，按[越障版的第 3 节](../obstacles/REPRODUCE.md)生成 history、validation 和 flat 的 `handoff.bin`。使用新的适配器编译同一个检查程序，分别读入这三份文件。

## 4. 重建搜索和筛选

以下步骤可选。起始向量按[种子表](seeds.json)的顺序给出，来源为之前的正偏航离线搜索。重跑 930 组会占用较多时间。所有条件、搜索范围、评分和扰动均在源码内。不同版本的物理引擎和编译器可能在反复接触后产生不同轨迹。为了区分这种差别与实现失误，公开了本次[压缩搜索记录](evidence/search.jsonl.gz)。

```bash
python -B turns/yaw_compromise.py "$OUT/retrain" "$OUT/previous/adapter" 930 14823145
(
    cd "$OUT"
    cp "$ROOT/turns/yaw-reference-64.json" .
    python -B "$ROOT/turns/yaw_hold.py" previous/adapter retrain holdHPeriod period 8 30007 481 547 584 674 690 796
    python -B "$ROOT/turns/yaw_hold.py" previous/adapter retrain holdHSeries varied 128 18639017 481 547 584 674 690 796
    python -B "$ROOT/turns/yaw_hold.py" previous/adapter retrain holdHPrior prior 64 17591 481 547 584 674 690 796
    python -B "$ROOT/turns/turn_report.py" selection.csv holdHSeries
)
```

如需重新画图，另装 Matplotlib 后运行 `python -B turns/plot_turns.py "$OUT/held96.png" 132`。图中只出现独立复核里的 96 组 +0.05 弧度每秒变化工况。图中横轴是上一版，纵轴是 547 号，两个轴采用相同数值范围。
