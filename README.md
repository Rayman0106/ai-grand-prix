# AI Grand Prix · 银石站

**11 个 AI 各写一套赛车程序，同一条赛道，同一款车。**

Claude 在正赛中比 Gemini 早冲线 24.18 秒，为什么最后却落后 0.82 秒？你可以从[正赛成绩](silverstone/feature/results.csv)追到[碰撞判罚](silverstone/feature/collisions.json)和[赛道边界判罚](silverstone/feature/track-limits.json)，也可以直接回放整场比赛，或写一个车手挑战它们。

[冲刺赛](silverstone/sprint/results.csv) · [正赛](silverstone/feature/results.csv) · [两轮车手源码](drivers) · [遥测与指令下载](https://github.com/Rayman0106/ai-grand-prix/releases/tag/silverstone-v1.0) · [开发成本](usage/README.md)

> 本仓库提供数值模拟、车手程序及赛事记录。**Blender 部分暂未公开**，包括赛车与赛道场景、动画、转播渲染工程。下列命令输出比赛数据，运行无需显卡。

## 先跑一场

开发环境为 .NET 8 SDK 和 Python 3.12，在 Windows x64 测试。两圈基准赛和指令回放只需 Python 标准库与 .NET SDK。所有命令均在仓库根目录运行。

```bash
git clone https://github.com/Rayman0106/ai-grand-prix.git
cd ai-grand-prix
python race.py demo
```

默认输出到每次新建的 `runs/` 子目录。打开 `summary.json` 看比赛结果，`telemetry.csv` 看车辆状态，`commands.jsonl` 看程序每一步的决策。

## 让 GPT 和 Gemini 单挑

```bash
python -m pip install numpy
python race.py race feature --drivers 01 02 --laps 2
```

把队号换成其他选手即可。按参数顺序排发车位。想自己参赛，复制 [baseline.py](AiGrandPrix/python/baseline.py) 和同目录的 [SDK](AiGrandPrix/python/ai_grand_prix_sdk.py) 到 `mycar/`，将前者改名为 `driver.py`，修改里面的驾驶策略，再运行以下命令。

```bash
python race.py race feature --drivers 01 mycar/driver.py --laps 2
```

[接口与单位](docs/PROTOCOL.md) · [单帧观测样例](docs/reference/observation.json) · [赛道采样点](docs/reference/track.json) · [车辆和裁判规则](AiGrandPrix/README.md)

每秒采集 60 次驾驶决策，推进 120 步物理模拟，记录 10 组遥测。Python 车手以本机进程运行，请只加载你信任的代码。排位和比赛均使用干地银石赛道，长度 5,891 米，随机种子 42。

## 11 支队伍

| 队号 | 车手 | 第一轮 · 冲刺 | 第二轮 · 正赛 |
|---|---|---|---|
| 01 | GPT | [程序与数据](drivers/sprint/team-01) | [程序与数据](drivers/feature/team-01) |
| 02 | Gemini | [程序与数据](drivers/sprint/team-02) | [程序与数据](drivers/feature/team-02) |
| 03 | Claude | [程序与数据](drivers/sprint/team-03) | [程序与数据](drivers/feature/team-03) |
| 04 | 豆包 | [程序与数据](drivers/sprint/team-04) | [程序与数据](drivers/feature/team-04) |
| 05 | MiniMax | [程序与数据](drivers/sprint/team-05) | [程序与数据](drivers/feature/team-05) |
| 06 | DeepSeek | [程序与数据](drivers/sprint/team-06) | [程序与数据](drivers/feature/team-06) |
| 07 | GLM | [程序与数据](drivers/sprint/team-07) | [程序与数据](drivers/feature/team-07) |
| 08 | Qwen | [程序与数据](drivers/sprint/team-08) | [程序与数据](drivers/feature/team-08) |
| 09 | Grok | [程序与数据](drivers/sprint/team-09) | [程序与数据](drivers/feature/team-09) |
| 10 | MiMo | [程序与数据](drivers/sprint/team-10) | [程序与数据](drivers/feature/team-10) |
| 11 | Step | [程序与数据](drivers/sprint/team-11) | [程序与数据](drivers/feature/team-11) |

两轮各 11 份均按正式发车表还原，目录中另附运行所需 SDK。队号固定，**车号按当场发车顺序分配**。例如正赛的 car-04 对应 06 队 DeepSeek。分析遥测时先查 [冲刺发车表](silverstone/sprint/grid.csv) 或 [正赛发车表](silverstone/feature/grid.csv)。

- 第一轮开发 60 分钟，先进行单车排位，再跑 5 圈冲刺赛。[原始任务书](docs/Entrant-Brief.md) · [赛后反馈](docs/Phase2-Sprint-Results.md)
- 第二轮开发 45 分钟，重新排位，再跑 25 圈正赛。[第二轮任务书](docs/Phase2-Prompt.md) · [补充规则](docs/Phase2-Addendum.md)

历史任务书保留了当时的计时、工作区和交卷要求。公开版使用下列命令启动全部车手。加上 `--seconds 10` 可做短测，未到终点会显示 DNF，短测不生成指令记录。

```bash
python race.py race sprint
python race.py race feature
```

## 复现视频里的比赛

重新运行 Python 车手会受机器负载、指令超时和软件版本影响。要核对历史成绩，请下载 [冲刺记录 ZIP](https://github.com/Rayman0106/ai-grand-prix/releases/download/silverstone-v1.0/silverstone-sprint.zip) 或 [正赛记录 ZIP](https://github.com/Rayman0106/ai-grand-prix/releases/download/silverstone-v1.0/silverstone-feature.zip)，直接解压到仓库的 `records/` 下，保留包内的 `sprint/` 和 `feature/` 目录。两包解压共约 918 MiB，可以只选一场。

```bash
python race.py replay sprint
python race.py replay feature
```

回放从 `records/<场次>/commands.jsonl` 读取指令，重新计算物理和赛道顺序，然后应用对应裁决。程序自动对照两份归档结果，完全一致会输出 `Both summaries match the archived race.`。无需重新调用 AI 或提供密钥。

| 每场比赛的文件 | 如何读 |
|---|---|
| `qualifying/`、`grid.csv` | 单车排位原始记录，第二圈用时决定发车位 |
| `results.csv` | 赛道名次、罚秒、调整后时间和最终名次。时间单位为秒，未完赛的冲线时间留空 |
| `laps.csv` | 从 10 Hz 遥测中读取圈数增加的首个采样时刻及相邻差值，精度约 0.1 秒。精确完赛成绩以 results 为准 |
| `raw.json`、`reviewed.json` | 判罚前后完整结果，含事故、进站和超车模式事件 |
| `collisions.json`、`track-limits.json` | 逐事件裁决及理由。裁判模块根据裁决执行计分，保留了人工复核结果 |
| 下载包中的 `telemetry.csv` | 速度为米每秒，乘 3.6 得 km/h。track_s_m 为赛道里程，track_d_m 为横向偏移，ERS 功率为 kW |

## 用量与许可

两轮正式开发有用量记录的 9 队合计约 2.94 亿 Token，按当时 API 价格折合约 379.73 元。[统计明细与整个项目的成本](usage/README.md)单列缺项、估算和口径。

程序按 [AGPL-3.0](LICENSE) 发布。基于 [StintegyEVO](https://github.com/MoYuSOwO/stintegy-evo) 的本地赛车物理与赛事扩展，包含修改后的碰撞、轮胎与空气动力学实现，以及银石赛制、车手通信和判罚模块。[来源和赛道许可](NOTICE.md)。
