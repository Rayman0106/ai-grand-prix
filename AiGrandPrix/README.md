# AI Grand Prix 本地赛事原型

从仓库根目录用 .NET 8 SDK 运行。默认在银石安排两辆同规格赛车，比赛两圈，种子为 `42`。两辆车都以中胎发车，`car-01` 会在第一圈末申请换硬胎。

```powershell
dotnet run --project AiGrandPrix -c Release -- --laps 2 --seed 42 --output race-results
```

`summary.json` 保存完赛顺序、计时、判罚和进站事件。`telemetry.csv` 以 10 Hz 记录车辆姿态、速度、胎耗、胎温、ERS 电量和功率、尾流等数据。ERS 功率是电池侧的功率。每次运行选用新的输出目录。

## 赛事规则

- 宿主以 60 Hz 收集指令，以 120 Hz 推进物理。`IGrandPrixDriver` 读取冻结的观测并返回 `DriveCommand`。输出范围为转向 `[-1, 1]`，油门、制动和部署比例 `[0, 1]`。油门与制动同时请求时，制动优先。异常或越界命令触发统一的轻制动。
- 赛事车型按 2026 F1 校准，采用 768 kg 固定参考质量和后轮驱动。400 kW 内燃机基准输出取自 FIA 估计，ERS 可用电量窗口为 4 MJ，部署和回收的电功率上限为 350 kW。普通部署从 290 km/h 起递减，到 345 km/h 为零。银石正赛的两个指定里程区间应用 250 kW 的替代曲线上限，Overtake 使用独立功率曲线，最高部署速度为 355 km/h。
- 新赛事车型采用固定前后制动力比例，缺省前轴 52%。底盘的自动抓地力分配和联合抓地力踏板限幅关闭。轮胎仍按物理抓地力限制实际力，过度请求会损失抓地力。后轴回收计入实际后轴制动功。
- 银石的 Overtake 检测点设在计时线后 5,560 m，赛事宿主按实际通过检测点的间隔判定是否小于 1 秒，在 5,631 m 激活或撤销。每圈在计时线按当时的 Overtake 状态设定回收额度，普通圈为 8.0 MJ，获得资格的圈为 8.5 MJ。制动回收来自实际后轴制动功。控制器可用 `ers_harvest` 申请将一部分内燃机输出转入发电，共享 400 kW 基准输出和电池剩余空间。
- 干净气流中弯道模式的下压力为 `3.15 × v²` N，阻力为 `0.83 × v²` N，`v` 的单位是 m/s。主动气动在对应 FIA 标记的四段直道由宿主自动开放，制动、进站或横向载荷超限时关闭。直道模式取弯道模式的 65% 阻力和 80% 下压力。两项比例和四段窗口的本地端点是仿真标定值。ERS 模型采用固定的限功率窗口和简化的发电功率分配。
- 银石轮胎对应 Pirelli 的软 C3、中 C2、硬 C1，基础抓地系数分别为 2.15、2.05、1.96，磨损倍率分别为 1.65、1.00、0.75。倍率是仿真标定值，用于平衡 25 圈正赛中的零停和一停策略。
- 进站使用银石主直道上的标定路径。宿主接管转向与踏板，执行 80 km/h 进站道限速、2.5 秒停车换胎和并线。赛道和进站车处于同一物理世界，共享碰撞求解。共享服务位被占用时，后来者可在下一圈重试。最后一圈关闭进站申请，以便服务在终点前结算。
- 计圈要求依次正向通过间距不超过 20 m 的检查点。第 7 版规则下，三圈及以上的场次允许在检查点对应的缓冲区通过，并记录出界供裁判复核。完赛车从后续碰撞、尾流和控制器观测中移除。两圈排位采用排位计圈规则，旧版记录按其记录版本复跑。

## 碰撞裁决

原始 `summary.json` 中的 `collision_incidents` 由物理解算记录双方车辆和接触步号。同一对赛车在间隔一秒以内的接触归入同一条记录。裁判可结合遥测和逐步指令审核接触。

第一次确认恶意撞车加罚 10 秒。第二次独立的恶意撞车取消本场资格（`DSQ`）。失控事故可酌情加罚，未填罚秒时按 0 秒处理。普通比赛事故计 0 秒。失控和普通比赛事故均不计入恶意次数。

裁判将实际接触编号和责任车辆写入裁决文件。同一事故涉及多辆车时，对同一责任车的一次行为提交一条裁决。

```json
[
  {"incident_id": 1, "car_id": "car-01", "finding": "intentional", "reason": "裁判核实为恶意撞车"},
  {"incident_id": 2, "car_id": "car-02", "finding": "loss_of_control", "penalty_seconds": 3, "reason": "失控后造成可避免的接触"}
]
```

普通比赛事故使用 `racing_incident`。赛后执行下列命令生成官方分类，裁决、理由和本次罚秒写入 `collision_rulings`。更新裁决时使用原始比赛结果和本场全部裁决。

```powershell
dotnet run --project AiGrandPrix -c Release -- --review race-results/summary.json --verdicts verdicts.json --output official-results
```

## 正赛赛道边界裁决

`track_limits_incidents` 每条对应一次连续出界，记录车辆、开始和结束时刻、赛道位置、出入速度和最大越界距离。裁判结合 `telemetry.csv`、`commands.jsonl` 与接触记录核实责任和收益。用时缩短、取得位置和保住位置均可构成收益。每位车手前三次确认的违规只警告，从第四次开始每次加 5 秒。

```json
[
  {"incident_id": 1, "car_id": "car-01", "finding": "strike", "reason": "出弯越界并保留了用时优势"},
  {"incident_id": 2, "car_id": "car-02", "finding": "loss_of_control_no_advantage", "reason": "转向过度驶出赛道，损失时间且无位置收益"}
]
```

豁免还可使用 `forced_off_no_advantage` 和 `avoided_collision_no_advantage`。每条 `track_limits_rulings` 记录裁决结果、累计警告次数和新增罚时。未裁决的案件保留在原始记录，赛后以裁判复核后的结果为准。

```powershell
dotnet run --project AiGrandPrix -c Release -- --review race-results/summary.json --track-verdicts track-limits.json --output official-results
```

同一场需要同时处理碰撞和赛道边界时，在原始结果上一次传入 `--verdicts` 和 `--track-verdicts`。

## Python 控制器、故障演练与复跑

本地 Python 参赛试验使用 Python 3.12。每辆车对应一个常驻进程。同一控制步的请求并发发送，宿主收齐合法指令或统一降级结果后推进物理。默认单步墙钟超时时间为 100 ms，可通过 `--timeout-ms` 调整。超时、退出、协议错误和越界命令触发轻制动并退赛，随后车辆由主办方控制器接管。当前进程直接在宿主用户权限下运行，适用于可信脚本。对外参赛前应完成操作系统级隔离。

```powershell
dotnet run --project AiGrandPrix -c Release -- --controller python --output python-race
dotnet run --project AiGrandPrix -c Release -- --fault timeout --fault-tick 120 --output fault-race
dotnet run --project AiGrandPrix -c Release -- --replay python-race/commands.jsonl --output replay-race
dotnet run --project AiGrandPrix -c Release -- --controller python --cars 12 --benchmark-seconds 60 --no-telemetry --output python-benchmark
```

`--driver <script.py>` 可重复使用，按发车位顺序指定本地脚本。脚本可以仿照 `python/baseline.py`，调用 `serve(make_driver)`，由 `make_driver(car_id, track)` 返回一个接收 `observation` 并返回 `Command` 的函数。赛道数据和控制协议为 UTF-8 NDJSON v1。

各车可通过 `serve(make_driver, starting_compound="soft")` 在初始化时选择 `soft`、`medium` 或 `hard`。省略时用中性胎。主办方逐车在第 0 帧前安装对应轮胎。第 5 版起的指令回放记录发车位顺序下的起步胎，第 1–4 版回放用中性胎起步。

新版初始化可附带 `straight_mode_zones`，观测可附带 `race_modes`，其中包括直道模式、Overtake、限功率状态以及本圈回收额度和余量。可选命令 `ers_harvest` 的范围为 `[0, 1]`，有制动时改用自动后轴回收，同时请求部署与发电时发电优先。

观测中的 `race_laps` 是本场总圈数，`completed_laps` 是已完成圈数。连续制动时，`held_front_brake_share` 提供宿主当前锁定的前轴比例，供参赛脚本估算踏板量。

启用赛事制动规则时，初始化的 `brake_balance_zones` 按银石 T1 到 T18 的顺序提供弯角编号和各区起点。Python 控制器可以用 `serve(make_driver, brake_balance=(...))` 一次性提交对应的 18 个前轴比例，合法范围为 0.27 至 0.77。缺省时全圈用 0.52。连续踩刹车跨过区界时保留当前比例，松刹后切换。逐步指令只接受制动踏板量。裁判可从指令记录首行的 `brake_balance_plans` 读取各车设置，从遥测的 `front_brake_share` 读取当时的拨盘位置。这是 AI Grand Prix 的参赛设置方式。

正式运行输出 `commands.jsonl`，包含随机种子、车数、圈数、每步采纳的指令和降级结果。用同一构建复跑时，宿主直接读取记录来重建比赛。`--benchmark-seconds` 固定模拟时长并关闭指令记录，单独报告 `RaceSimulation.Step` 的累计时间。`--no-telemetry` 可再关闭遥测。

新比赛使用第 6 版指令记录，软胎采用 1.65 的磨损倍率。第 1–5 版记录可用 `--replay` 按各自原规格复跑，软胎磨损倍率为 1.35。`--vehicle silverstone` 为默认规格，`--vehicle fixed` 用固定气动，`--vehicle aero` 单独加入主动气动。三种新比赛都采用相同的制动规则。

[FIA 2026 技术规则第 21 版](https://www.fia.com/system/files/documents/fia_2026_f1_regulations_-_section_c_technical_-_iss_21_-_2026-10-19.pdf) · [FIA 2026 规格概览](https://www.fia.com/news/f1s-new-era-everything-you-need-know-about-how-fia-making-formula-1-more-competitive-more) · [Mercedes 公开的典型气动载荷](https://www.mercedesamgf1.com/news/feature-downforce-in-formula-one-explained) · [Pirelli 银石配方](https://press.pirelli.com/the-full-pirelli-range-for-spielberg-and-silverstone/)

## 高性能陪练

通过 `--driver AiGrandPrix/python/practice.py` 将陪练放入任意发车位。下面的配置让原基准脚本在第一位发车，新陪练在第二位发车。

```powershell
dotnet run --project AiGrandPrix -c Release -- --laps 3 --seed 7 --driver AiGrandPrix/python/baseline.py --driver AiGrandPrix/python/practice.py --output practice-race
```

陪练的银石赛车线以低曲率线起步。离线对 T1 至 T18 分别试跑提前、延后弯心和向内、向外移动的连续轨迹，再将有效修改组合并跑完整三圈，保留通过赛道限制且总用时最低的候选。逐弯 BBAL 也按整场用时选取，然后固化为赛前设置。运行时陪练从轮胎载荷和轴抓地力估计速度计划，闭环校正横摆和侧滑。它根据前车减速度提前制动，预测目标车道上的前后车辆，并在车尾留出距离后回线。高速追车时可选择有空间的车道让行，油门受限时用内燃机余量充电，进攻和防守时按电量调整部署。胎耗达到阈值时申请换中胎。

银石站的具体区间和额度见 FIA 的 [赛道图](https://www.fia.com/system/files/decision-document/2026_british_grand_prix_-_competition_notes_-_circuit_map_pit_lane_drawing_emergency_exits_map_and_red_zone.pdf) 和 [动力单元文件](https://www.fia.com/system/files/decision-document/2026_british_grand_prix_-_power_unit_information.pdf)。

运行只依赖 Python 标准库，通过 v1 协议提交指令。入口脚本与同目录的 `ai_grand_prix_sdk.py`、`baseline.py`、`silverstone_line.py` 一起使用。`--controller python` 仍运行原基准脚本。

超车走廊在离线生成（`claude-lab/corridors.py` 写入 `python/silverstone_corridors.py`）。每条走廊为对手让出一侧赛道，在剩余宽度内求最小曲率线，因此保留入弯、弯心和出弯的形状，不再是与中心线平行的固定偏移。两组走廊分别对应保持固定车道的对手（`abs`，按中心线偏移限界）和沿赛车线行驶的对手（`rel`，按赛车线偏移限界）。陪练按每辆车的横向运动判断它属于哪一类，并沿各候选走廊按时间推演所有并排车辆的间距。逼近车辆的检查窗口随接近速度加长，避免在快车前方横穿。满足间距的走廊中，选通过用时最短的一条，用时来自该走廊自身的制动包络和前向加速推算。承诺一侧后，转向、入弯制动和速度都按该走廊计算。超过一辆车后，若前方紧接着还有慢车，就沿同侧继续超越整列，不插入短间隙。只有在走廊与赛车线重合或前方是直道时才回线，回线期间沿用走廊速度，直到回线权重降到三分之一以下。

陪练用前后轴剩余抓地力估算总踏板上限。轴抓地力取自观测，估算按宿主锁定的 BBAL 或新一脚刹车所在弯区的固定 BBAL，并给后轴留 10% 余量。判断前车是否挡路时，双方按各自的路径模型比较横向位置。

电量偏低时，陪练比较当前超车线和跟车到下一条直道的预计时间。若等待代价较低，就暂缓部署，在踏板有余量时回收，并到直道重新判断超车净空。防守时按后车接近速度估算重叠时间，只在重刹区前且旁侧有空间时预选一次内线。并排时保留对手空间，出弯需要加速时提高 ERS 部署优先级。

短赛通常用起跑中胎跑完。银石长赛按剩余圈数估算软胎收益和进站损失，并检查预计出站交通和共用维修位是否繁忙。符合条件时提前减速、对齐入口，再由宿主接管停站。旧版 1.35 软胎磨损标定的 25 圈单车测试中，第 6 圈末由中胎换软胎比中胎跑到底快约 4 秒，第 12 圈末换软胎慢约 2.3 秒。用第 6 版物理评估本轮的进站窗口。

可用 `--driver AiGrandPrix/python/practice_predictive.py` 单独试跑推演版。发车后的前 12 秒用原有走廊选择处理密集车阵。此后，满足超车触发条件时，以 0.1 秒一步比较跟车和通过几何净空检查的左右走廊。单车对抗推演 2.8 秒，前方有慢车队列时推演 4.4 秒。对手预测以实测速度和加速度为起点，分别估算延续趋势和提前制动的情形。评分考虑路程、末端车速、电量、并排风险和走廊预计通过用时。设置 `AGP_PREDICT_TRACE_DIR` 为已创建的目录，可记录候选走廊、预测步数、分数和选择。
