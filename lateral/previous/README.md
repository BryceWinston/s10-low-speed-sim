# 正向横移的独立复测

本目录复核 [S10 低速仿真方案 c01f5f0](https://github.com/BryceWinston/s10-low-speed-sim/tree/c01f5f00607039331873713110d67b37875ff2ca) 的横移、加速越障和关节负荷。E1289 是从 1,296 次离线搜索中选出的一个备选版本，修改正横移的 54 个参数和 8 个反馈系数，其他轴和外部模型保持原样。Codex 参与实现和复测。没有连接实机，没有温度记录。软件不含设备访问或控制器部署功能。

## 结果和限制

三组实验的条件不同。不要将结果合并计算成功率。

| 复测 | 已发布版 | E1289 |
|---|---:|---:|
| 默认环境正横移 10 秒的平均速度，目标 0.05 m/s | 0.04928 | 0.04971 |
| 64 组正横移的平均绝对速度误差，m/s | 0.01023 | 0.00470 |
| 64 组正横移中，最大单关节均方力矩高于原厂 | 63 | 1 |
| 64 组正横移中，总均方力矩高于原厂 | 14 | 0 |
| 原有 133 组中，最大单关节均方力矩高于原厂 | 5 | 2 |
| 原有 133 组中，至少一个同名关节的均方力矩高于原厂 | 89 | 89 |
| 122 组低速前进转巡航的越障成功次数 | 50 | 50 |

- [原有 133 组配对](results/matrix.csv)中，两版的 16 路均方力矩之和均未超过原厂。E1289 的最大单关节负荷仍在两组低速转越障试验中上升，最高为原厂的 1.258 倍。两个版本的全部 10 组固定台阶试验均为 8 组通过，110 mm 均未通过。两版均没有摔倒。
- [随机条件](results/conditions.csv)采用种子 928348，改变摩擦、载荷、阻尼、惯量偏移、观测噪声、延迟、静置时间和指令时长。每种条件单独给定 x、y 和偏航正向 0.05 指令。已发布版 192 次方向正确且未摔倒。按两秒划分，偏航 410 个时间窗中有 2 个没有正向净转动。E1289 只追加了 64 次正横移，全部正向且未摔倒。该表只覆盖指定范围，换一组条件可能会出现更大误差或负荷。
- [122 组越障](results/approach.csv)采用种子 897521，先发前进 0.05 m/s，再提高至巡航速度。台阶中心、宽度、高度、接近速度和地面参数均变化。以未摔倒且净前进超过台阶远端 46 cm 为成功。原厂 58 次通过，两版 50 次通过，包含原厂通过但两版未通过的 9 次，反向情况 1 次。所有版本均未摔倒。两版逐项结果相同。横移改进没有解决这项差距。
- 力矩平方只作为负荷参考，不能推断关节实际温度。完整的步态观感、实机越障和温度仍需在同等工况下验证。

## 复现方法

使用已发布版说明中的同一套依赖及原厂 SDK 603206852b92bdc9c7214ce55c9b5b28efe434b5。检出时请关闭自动换行转换，保留 LF 和现有许可证。脚本会校验[基线源文件](inputs.json)、原厂模型和场景的 SHA-256。原厂数据不随本目录分发。完整组在 Windows x86_64、Python 3.12.11、MuJoCo 3.4.0、NumPy 1.26.4 和 ONNX Runtime 1.24.4 单线程 CPU 下复测。平台差异可能影响接触边界状态。

在本目录执行。这里使用当前分支根目录中保留的原版代码，原厂 SDK 放到仓库的同级目录，输出放在独立的新目录里。先确认依赖与原始版的测试命令能运行。附带 `--cpp` 的项目还需要 C++17 编译器。

```sh
BASE=../..
SDK=../../../sdk_deploy
OUT=../../../s10-first-study
mkdir "$OUT"
python -B history.py --base "$BASE" --sdk "$SDK" --verify 0 1 500 1095 1289 --out "$OUT/replay"
python -B check_motion.py --base "$BASE" --sdk "$SDK" --mode fitting --out "$OUT/fit"
python -B check_motion.py --base "$BASE" --sdk "$SDK" --mode full --cpp --out "$OUT/full"
python -B check_motion.py --base "$BASE" --sdk "$SDK" --mode conditions --out "$OUT/conditions"
python -B check_motion.py --base "$BASE" --sdk "$SDK" --mode approach --out "$OUT/approach"
python -B report.py --base "$BASE" --full full --conditions conditions --approach approach --out "$OUT/recomputed"
```

快速检查可将 full 改为 quick 并另指定输出目录。完整复测会在 full/adapter 中生成参数 JSON 和 C++ 头文件，不会写入基线仓库。CSV 中 max_ratio 比较两版各自负荷最高的一个关节，sum_ratio 比较 16 路总和，rising_joints 对同名关节逐一比较，不能互换。比值均以对应工况的原厂实测为分母。偏航速度为 rad/s，其他速度为 m/s，距离以米计，时间以秒计。

## 参数来源

[lateral-history.jsonl.gz](lateral-history.jsonl.gz) 归档了 1,296 次候选的实际系数、反馈、评分及已测片段。部分明显偏离目标的候选会提前停止，以 9999 标记。程序按分数和编号确定唯一最优记录 1289。八个拟合场景重新计算的总分为 3.1524034188798176，与记录一致。首次搜索使用的随机种子无法确认，复核依赖记录中的候选参数。若想开展一次新搜索，可显式给出一个新种子。

```sh
python -B history.py --base "$BASE" --sdk "$SDK" --seed 917387 --candidates 1296 --out "$OUT/search"
```

新搜索与历史记录相互独立，不保证找到同一参数。BSD 3-Clause 授权，沿用原仓库的许可声明。
