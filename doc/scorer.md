# 回家测试评分器详细说明

本文说明 RM_SIM 当前已经实现的路线评分器，供摆局测试、解释选路结果、调整 YAML 参数和后续修改算法时使用。

**阅读约定：**“当前值”来自工程中的 [return_home_scoring.yaml](../config/return_home_scoring.yaml)，是本文编写时的配置快照。普通路径影响半径当前为 **5 m**，洞口影响半径当前为 **3 m**，二者独立配置。修改 YAML 后，以实际规划结果中的 `parameters` 为准；文档不会随运行时改参自动更新。

相关资料：[回家测试操作与接入](return_home_scoring.md)、[洞口专项机制](semantic_hazards.md)、[拓扑标点和连接](return_home_topology.md)、[ROS 与 HTTP 接口](interfaces.md)。

## 目录

1. [用途与评分范围](#1-用途与评分范围)
2. [总分公式与变量](#2-总分公式与变量)
3. [候选路线如何产生](#3-候选路线如何产生)
4. [普通路径敌我风险](#4-普通路径敌我风险)
5. [洞口危险代价](#5-洞口危险代价)
6. [完整计算示例](#6-完整计算示例)
7. [YAML 参数与校验](#7-yaml-参数与校验)
8. [规划快照与执行生命周期](#8-规划快照与执行生命周期)
9. [页面信息如何解读](#9-页面信息如何解读)
10. [输出字段与调用](#10-输出字段与调用)
11. [调参方法](#11-调参方法)
12. [边界情况与当前限制](#12-边界情况与当前限制)
13. [实现文件与复验](#13-实现文件与复验)

## 1. 用途与评分范围

评分器为单方哨兵的“回家测试”选择路线。每次规划读取同一时刻的敌我机器人状态，对候选路线逐条计算代价，再执行总分最低的路线。

| 项目 | 当前行为 |
|---|---|
| 被测机器人 | 红方 R7 或蓝方 B7，同一时间只测试一方 |
| 回家终点 | 己方补给区的已标定节点 R_HOME 或 B_HOME |
| 其他机器人 | 固定位置与云台，可保留各车自动发射设置 |
| 输入状态 | 路线几何、敌方位置、存活状态、被测队伍、YAML 参数、通行图、洞口语义图 |
| 输出 | 总分、三类代价、沿途敌人统计、洞口逐区明细、候选排名 |
| 优选规则 | 分数越低越优先 |
| 结果含义 | 在当前候选和当前权重下，兼顾风险与路程的最低代价路线 |

分数不是死亡概率，也不是预计掉血量。真实执行时的射击、命中、扣血由仿真规则计算；实际损血和行走时间用于观察结果，不反向参与本次静态评分。

```mermaid
flowchart TD
    A[暂停摆局并读取 YAML] --> B[冻结机器人状态快照]
    B --> C[将哨兵起点接入拓扑路网]
    C --> D[枚举候选简单路径]
    D --> E[按洞口切分线段并做路径采样]
    E --> F[普通与洞内放大敌方风险]
    F --> G[距离代价 + 累计风险 + 峰值风险]
    G --> H[按总分、长度、节点序列排序]
    H --> I[预览候选或执行最低分路线]
```

## 2. 总分公式与变量

对每条候选路线，评分器把三部分代价相加得到总分（**没有独立于敌人的洞口附加分**，经过洞口时只会放大该洞附近敌人的威胁倍率）：

```text
总分 (score)
  = 距离权重 (distance_weight) × 路线长度 (distance)
  + 累计风险权重 (enemy_exposure_weight) × 累计净风险 (exposure)
  + 峰值风险权重 (peak_risk_weight) × 峰值净风险 (peak)
```

| 中文名称 | 输出字段 | YAML 权重参数 | 含义 | 当前权重 |
|---|---|---|---:|---:|
| 路线长度 | `distance` | `scoring.distance_weight` | 实际候选折线总长（米） | `1.0` |
| 累计风险 | `exposure` | `scoring.enemy_exposure_weight` | 沿整条路线积分得到的敌方威胁（含洞内放大） | `8.0` |
| 峰值风险 | `peak` | `scoring.peak_risk_weight` | 沿路径所有采样点中的最大敌方威胁 | `4.0` |
| 最终总分 | `score` | — | 三项加权代价之和（越低越优先） | — |

代入当前默认权重，总分计算如下：

```text
score = distance_cost + risk_cost + peak_cost
      = 1.0 × distance + 8.0 × exposure + 4.0 × peak
```

其中三项拆分代价分别对应：
- `distance_cost = distance_weight × distance`
- `risk_cost = enemy_exposure_weight × exposure`
- `peak_cost = peak_risk_weight × peak`

洞口附近敌人的威胁放大直接作用于路径洞内采样点的敌方权重，从而自然体现在 `exposure` 与 `peak` 中。若经过的洞附近没有敌人（空洞），则额外加分为 `0`。

各项权重都是人为配置的风险偏好。它们用于比较同一场景的候选，不具备“1 分等于多少 HP”的标定关系。

## 3. 候选路线如何产生

### 3.1 路网和通行约束

路网来自 [return_home_graph.json](../src/rmcs_sim/rmcs_sim/return_home_graph.json)，当前为 46 个节点、58 条双向连接，按仿真当前地图独立标注。只参考 RMCS 的图搜索思路，没有原样沿用 RMCS 的节点坐标。

每个节点必须位于当前可通行格，每条连接必须能直线通过。发现节点在墙内或连接穿墙时，规划会报错；不会把节点自动投影到墙外，也不会在边内部偷偷生成绕行路径。

### 3.2 起点接入

1. 在路网连接上寻找距离哨兵最近、且接入线段可直线通行的投影点。
2. 将当前位置到投影点的接入段计入实际路线。
3. 投影落在边内部时，分别枚举朝两端出发的候选，并从搜索图中移除原来的整条边，避免沿该边折返。
4. 投影落在端点时，从该端点接入。

**接入段本身也参与距离、普通风险和洞口评分。**接入段按几何距离选择，不会进一步枚举所有可能的接入路段。

### 3.3 搜索范围与排序

| 配置或规则 | 含义 |
|---|---|
| max_paths: null | 枚举所选接入方式下，路网中全部不重复节点的候选路线 |
| max_paths: 正整数 | 仅保留 DFS 先收集到的指定数量候选，并在确实发现更多候选时标记 truncated |
| merge_edges: false | 按已评分的节点与逐条连接执行，不合并后重新寻路 |
| 第一级排序 | score 升序 |
| 第二级排序 | score 相同时，distance 升序 |
| 第三级排序 | 前两项相同时，按 nodes 序列的字典序稳定排序 |

“全量搜索”指当前拓扑中的简单路径，不是连续自由空间中所有可能的几何路线。截断搜索的前 N 条来自 DFS 顺序，不代表全图最好的 N 条。

候选数量随起点和接入位置变化，不固定为某个数。`display.top_routes` 不截断搜索，只影响地图同时绘制的背景候选数量。

## 4. 普通路径敌方风险

### 4.1 角色权重和参与条件

| 车号 | 角色 | enemy_weights |
|---|---|---:|
| 1 | 重装 | 0.3 |
| 3 | 步兵 | 1.5 |
| 4 | 步兵 | 1.5 |
| 7 | 哨兵 | 1.0 |

参与条件：敌方机器人存活且距离在影响半径内。己方队友（包含被测哨兵自身）均不参与评分。

权重表达评分偏好，不等于真实火力。当前仿真重装不发射，但 1 号仍有非零风险权重，这是对其区域存在的风险假设。基地和前哨站不作为这里的敌人计算。

### 4.2 距离衰减

对路径采样点与敌方车心，先计算两者的欧氏距离（米），当前默认采用两段分段线性衰减（`sampling.distance_falloff: piecewise_linear`，亦兼容 `linear`）：

```text
0 <= 距离 <= breakpoint_m (3.0 m):
  距离衰减系数 = 1 - (1 - breakpoint_factor) × (距离 / breakpoint_m)
breakpoint_m < 距离 < influence_radius_m (5.0 m):
  距离衰减系数 = breakpoint_factor × (influence_radius_m - 距离) / (influence_radius_m - breakpoint_m)
距离 >= influence_radius_m (5.0 m):
  距离衰减系数 = 0
```

当前 `sampling.influence_radius_m` 为 **5.0 m**，`breakpoint_m` 为 **3.0 m**，`breakpoint_factor` 为 **0.8**：

| 车心到采样点距离 | 0 m | 1.5 m | 3 m | 4 m | 5 m 及以上 |
|---|---:|---:|---:|---:|---:|
| 距离衰减系数 | 1.0 | 0.9 | 0.8 | 0.4 | 0 |

范围内的存活敌人统一按距离与角色权重计分，墙体不筛除敌人，也不降低其评分贡献。地图通行检查仍负责保证候选路线可行。

### 4.3 敌方威胁与局部风险

在每个采样点，直接汇总影响范围内存活敌人的加权贡献（不再做队友抵扣）：

```text
局部风险(采样点) = Σ [ 敌方角色权重(enemy_weights) × 距离衰减系数 ]
```

例如，同一采样位置附近有以下敌方机器人：

| 机器人 | 阵营关系 | 角色权重 | 距离 | 距离衰减系数 | 加权贡献 |
|---|---|---:|---:|---:|---:|
| B3 | 敌方 | 1.5 | 3 m | 0.8 | 1.2 |
| B7 | 敌方 | 1.0 | 4 m | 0.4 | 0.4 |

```text
局部风险 = 1.2 + 0.4 = 1.6
```

多个敌人直接累加；己方队友不提供支援加减分。

### 4.4 采样与梯形积分

每条直线段按配置的采样间隔划分成若干等长小段：

```text
采样分段数   = max(1, ceil(线段长度 / sampling.interval_m))
实际采样步长 = 线段长度 / 采样分段数
```

当前 `sampling.interval_m = 0.2` m，因此实际相邻采样点间距不超过 0.2 m。整条路径的起点以及每个小段的终点都参与计算：

```text
累计风险 (exposure) = Σ [ 实际采样步长 × (前点风险 + 后点风险) / 2 ]
峰值风险 (peak)     = 所有采样点局部风险的最大值
risk_cost           = scoring.enemy_exposure_weight × exposure
peak_cost           = scoring.peak_risk_weight × peak
```

例如，某段长 0.8 m 的路径按 0.2 m 等分，5 个采样点的局部风险依次为 `[0, 1, 2, 1, 0]`：

```text
exposure  = 0.2 × [(0+1)/2 + (1+2)/2 + (2+1)/2 + (1+0)/2] = 0.8
risk_cost = 8.0 × 0.8 = 6.4
peak      = 2.0
peak_cost = 4.0 × 2.0 = 8.0
```

如果这条 0.8 m 的路径不经过洞口，则总分为 `0.8 + 6.4 + 8.0 = 15.2`。

### 4.5 明细统计与实际计分的区别

| 字段 | 作用 |
|---|---|
| `enemies` | 在普通采样中进入影响范围的敌方机器人 ID，整条路线去重 |
| `exposure` | 敌方威胁沿路径的梯形积分；**实际参与总分** |
| `peak` | 局部敌方威胁在所有采样点中的峰值；**实际参与总分** |

同一个敌人只在人数统计中出现一次，但沿多个路段持续产生威胁时，会持续贡献积分。人数不是直接的加分项，零权重敌人也可能出现在统计列表中。

## 5. 洞口危险代价

### 5.1 区域与地图坐标

四个正式名称为 `red_hole`、`blue_hole`、`red_front_hole`、`blue_front_hole`。其中 `front_hole` 必须有下划线。

源语义栅格为 280×150 像素，源文件声明 0.05 m/格；导入时明确按当前仿真的 0.1 m/格进行像素对齐，覆盖 28×15 m。运行时使用打包的 [semantic_hazards.json](../src/rmcs_sim/rmcs_sim/semantic_hazards.json)，不依赖 RMCS 工程目录。

区域形状由实际栅格组成，不用外包矩形代替。仅保留与当前 `field.json` 可通行格相交的部分，路线通行仍以当前地图为准。几何距离使用这些 0.1 m 方格的边界，位于区域内部时距离为零。

区域名中的红蓝只表示地图位置。红方通过红洞、蓝方通过蓝洞都按同样规则计费。当前四区的代价参数相同，但可以分别修改。

### 5.2 敌人到区域的距离与倍率条件

洞口本身不再收取独立固定代价，也不产生任何“空洞惩罚”；洞口机制只在**采样点位于某洞口内部**且**敌人位于该洞 `3 m` 影响半径内**时，放大该敌人的威胁权重：

```text
到洞最近距离 (distance_m)      = 敌人车心到该洞口可通行部分边界的最近欧氏距离
距离衰减因子 (distance_factor) = max(0, 1 - distance_m / semantic_hazards.influence_radius_m)
```

当前洞口影响半径 `semantic_hazards.influence_radius_m` 为 **3 m**。

这是几何距离，不是敌人绕过墙体到洞口的导航距离。距离大于或等于 `3 m` 时 `distance_factor = 0`，不触发洞倍数；敌人位于洞口区域内部时 `distance_m = 0`，`distance_factor = 1`。

只考虑被测哨兵的存活敌人。洞口角色基础权重直接复用 `enemy_weights`；洞内放大后的敌方威胁直接计入局部风险，不计任何队友抵扣。

### 5.3 纯距离影响

洞口影响直接使用最近几何距离的衰减值，不做视线判断，不寻找可见点，也没有隔墙折扣或潜在威胁保留比例。

```text
有效影响 (influence) = distance_factor = max(0, 1 - distance_m / semantic_hazards.influence_radius_m)
```

因此，敌人距离洞区域越近，洞内倍率越高；距离相同、角色相同的敌人，无论中间是否有墙，其洞内倍率都相同。影响半径外（`>= 3 m`）倍率为 `1.0`。输出的 `influence` 与 `distance_factor` 数值相同。

### 5.4 洞内敌人倍率计算

对洞口 `z`，其配置的上限倍率为 `enemy_multiplier`（当前为 `3.0`）。某个存活敌人在该洞内的实际权重倍率为：

```text
洞内权重倍率 (multiplier) = 1 + (enemy_multiplier - 1) × distance_factor
洞内有效权重 (effective_weight) = enemy_weights[车号] × multiplier
```

下面假设只有一台角色权重为 `1.5` 的敌方 3 号，`semantic_hazards.influence_radius_m = 3 m`，`enemy_multiplier = 3.0`：

| 到洞距离 (`distance_m`) | 距离影响 (`distance_factor`) | 洞内倍率 (`multiplier`) | 洞内有效权重 (`effective_weight`) |
|---|---:|---:|---:|
| 区内，0 m | 1 | 3.00× | 4.50 |
| 0.5 m | 5/6 | 2.67× | 4.00 |
| 1 m | 2/3 | 2.33× | 3.50 |
| 1.5 m | 1/2 | 2.00× | 3.00 |
| 2 m | 1/3 | 1.67× | 2.50 |
| 3 m 及以上 | 0 | 1.00×（无放大） | 1.50（原权重） |

当路线不经过该洞（采样点在洞外）时，哪怕敌人就在洞内，该敌人的权重倍率也保持 `1.00×`。

### 5.5 如何并入路径风险积分

在计算某条候选路线时，评分器先按 `0.1 m` 语义栅格边界切分每一条直线段，再对每个子段按 `sampling.interval_m`（`0.2 m`）做梯形积分：

```text
若采样点位于洞外：
  局部风险(采样点) = Σ [ enemy_weights[车号] × 路径距离衰减 ]

若采样点位于洞口 z 内：
  局部风险(采样点) = Σ [ enemy_weights[车号] × 洞内权重倍率(z, 敌人) × 路径距离衰减 ]
```

由此可以看到：
1. **空洞 0 加分**：若某洞 `3 m` 内没有存活敌人（或完全没敌人），洞内局部风险为 `0`，该洞与普通平坦路面完全等价，只按实际路程计分。
2. **仅对经过的洞生效**：敌人蹲在 A 洞口（`≤ 3 m`），若路线绕行 B 洞（无敌人），B 洞内所有敌人倍率为 `1.0×`，不会把 A 洞的惩罚误加到 B 洞上。
3. **仅受敌人影响**：不包含队友支援与抵扣。
4. **累计与峰值同步生效**：在有敌人守洞的洞内行走，不仅 `exposure`（累计风险）按洞内放大倍率积分上升，`peak`（峰值风险）也会同步反映最危险采样点的放大风险。

### 5.6 穿越判定与边界行为

洞口判定对每条实际线段按 0.1 m 栅格边界切分：即便穿洞长度小于普通采样步长 `0.2 m`，也会先切成洞外段和洞内段再分别采样，确保不会漏掉短穿洞的洞内倍率放大。

| 路径行为 | 结果 |
|---|---|
| 路线经过空洞（3 m 内无敌人） | 洞内无敌人放大，额外加分为 `0` |
| 敌人距洞 ≥ 3 m | 不满足洞倍数条件，洞内与洞外同为 `1.0×` |
| 路线未经过某洞，但从洞旁经过 | 采样点在洞外，使用 `1.0×` 原权重，不触发该洞倍数 |
| 路线穿过有敌人守洞的洞（哪怕 < 0.2 m） | 线段按 0.1 m 栅格边界切分，洞内子段触发 `multiplier` 放大 |
| 零长度路径且起点在洞内 | `distance = 0`、`exposure = 0`，`peak` 按起点所在洞的倍率计算 |

## 6. 完整计算示例

假设一段 `1.7 m` 垂直穿过红洞（洞内 `1.2 m`、洞外 `0.5 m`）的路线，某敌方 3 号（基础权重 `1.5`）刚好站在洞内（`distance_m = 0`，洞内倍率 `3.0×`，有效权重 `4.5`）：

- **洞外 `0.5 m` 段**：按原权重 `1.5` × 路径距离衰减计算局部风险；
- **洞内 `1.2 m` 段**：有效权重放大至 `4.5` × 路径距离衰减，洞内采样点局部风险最高达到 `4.5`（从而 `peak = 4.5`，`peak_cost = 4.5 × 4.0 = 18.0`）；
- **无敌人时（空洞）**：洞内洞外局部风险全为 `0`，`risk_cost = 0`、`peak_cost = 0`，总分严格等于 `distance_cost = 1.7 × 1.0 = 1.7`。

再看两个假设候选对比（B 洞为空洞或敌人更远，A 洞被敌人贴守）：

| 路线 | 路线长度 (`distance`) | 累计风险 (`exposure`) | 峰值风险 (`peak`) | 总分 (`score`) |
|---|---:|---:|---:|---:|
| A：较短但经过被守洞 | 30 | 6.5 | 4.5 | `30 + 52 + 18 = 100.0` |
| B：绕走空洞（多走 10 m） | 40 | 0 | 0 | `40 + 0 + 0 = 40.0` |

B 多走 10 m，但避开了被敌人守住的洞口，因此会被优先选择；如果 A 洞也没有敌人守着，A 的总分仅为 `30.0`，则优先走更近的 A 洞。

## 7. YAML 参数与校验

### 7.1 普通评分与搜索配置

| 参数 | 当前值 | 约束与意义 |
|---|---|---|
| version | 1 | 当前支持的配置版本 |
| route_search.max_paths | null | null 或正整数；正整数会限制候选收集 |
| route_search.merge_edges | false | 当前仅支持 false，保留逐边几何 |
| sampling.interval_m | 0.2 | 有限正数；控制普通风险积分采样 |
| sampling.influence_radius_m | 5.0 | 有限正数；敌方影响半径 |
| sampling.distance_falloff | piecewise_linear | 支持 `piecewise_linear` 与 `linear` |
| sampling.breakpoint_m | 3.0 | 仅 `piecewise_linear` 必填；`(0, influence_radius_m)` 内有限数 |
| sampling.breakpoint_factor | 0.8 | 仅 `piecewise_linear` 必填；`[0, 1]` 内有限数 |
| enemy_weights | 1:0.3、3:1.5、4:1.5、7:1.0 | 必须包含字符串车号 1、3、4、7，权重有限且非负 |
| scoring.distance_weight | 1.0 | 有限且严格大于零 |
| scoring.enemy_exposure_weight | 8.0 | 有限非负数 |
| scoring.peak_risk_weight | 4.0 | 有限非负数 |
| display.top_routes | 10 | 正整数；背景绘图数量，不限制评分和列表 |

### 7.2 洞口配置

| 参数 | 当前值 | 约束与意义 |
|---|---|---|
| semantic_hazards.enabled | true | 布尔值 |
| semantic_hazards.influence_radius_m | 3.0 | 有限正数；敌人距洞 ≤ 此半径才触发洞倍数 |
| semantic_hazards.regions.区域名.enemy_multiplier | 3.0 | 有限数且 ≥ 1.0；洞内敌人权重上限倍率（`1.0` 表示不放大） |

必须完整配置四个正式区域名称。名称拼错或字段不完整时会报错，避免静默漏算。

可以显式关闭洞口机制：

```yaml
semantic_hazards:
  enabled: false
```

旧的自定义 YAML 缺少整个 `semantic_hazards` 段时，加载器会保持原有行为，洞口机制关闭。工程当前 YAML 已显式启用。旧 YAML 中的 `require_line_of_sight` 和 `occluded_multiplier` 字段会在加载时移除，不再影响评分，也不会保存到新规划的参数快照。

### 7.3 参数文件位置与生效时间

1. 指定启动参数 `return_home_config` 时，使用指定文件。
2. 未指定时，优先使用工程根目录的 `config/return_home_scoring.yaml`。
3. 工程配置不存在时，使用安装包 share 目录的副本。

配置在开启实时计算及后续 20 Hz 重算时按文件内容变化热加载。未开启实时计算且无已规划结果时不能直接开始运行。

修改 YAML 后若处于开启状态，会在下一次重算（编辑或运行步）自动生效。修改 Python、语义数据或通行图后需要重启服务；语义图与拓扑几何在进程内缓存。

## 8. 规划快照与执行生命周期

| 操作或事件 | 对评分结果的影响 |
|---|---|
| 点击开启实时计算 | 开启开关、冻结当前快照、读取 YAML 并立即计算全部候选 |
| 点击关闭实时计算 | 关闭开关、停止实时计算、清空路径与候选列表并停止哨兵运动 |
| 成功重新规划 | revision 递增，selected_id 指向新最低分；preview_id 默认跟随最低分（若主动预览了其他路径则尽量按节点序列保留） |
| 配置非法或规划失败 | 抛出错误，不覆盖之前成功的结果 |
| 点击候选 | 改变 preview_id，显示该候选，不改变执行路线 |
| 点击执行最安全路线 | 执行 selected_id 的几何路线，并在开启实时计算时每 20 Hz 步动态重算更新 |
| 暂停后继续 | 保留累计轨迹 trace、用时与实走距离，继续执行（开启状态则继续实时重算） |
| 编辑任意机器人属性 | 开启实时计算时立即自动重算更新路线（若哨兵血量设为 0 则清除当前路径）；关闭状态会清除旧规划 |
| 执行中敌人阵亡 | 开启实时计算时在当步 20 Hz 重算中立即反映敌方阵亡并重新选路 |
| 哨兵到家 | 标记 arrived 并暂停 |
| 哨兵阵亡 | 标记 dead 并停止测试 |
| 比赛结束 | 停止执行，记录结束状态 |
| 重置 | 关闭实时计算并清除本次规划，保留所选队伍策略，恢复场景出生状态 |

评分器没有随机采样或随机扣分。同一几何、机器人快照、配置和实现版本下，排序可复验。随机种子记录在结果中用于仿真实验复现，但不直接作为评分公式输入。

## 9. 页面信息如何解读

回家测试时左侧比赛日志替换为候选列表。列表按 score 升序，点击后显示三项代价（`distance_cost + risk_cost + peak_cost`）和经过洞口的敌人放大明细。明细包括各洞口内距离、上限倍率、各敌人的边界距离、距离影响、实际洞内权重倍率与放大后权重。

| 地图元素 | 含义 |
|---|---|
| 绿线 | 当前最低分路线 |
| 红线 | 点击预览的其他候选 |
| 灰线 | 排名靠前的背景候选，由 top_routes 控制 |
| 橙线 | 实际执行轨迹 |
| 洞口着色 | 当前可通行区域中的四个危险区，预览路线经过的区域加深 |
| 洞口标签数值 | 该区域的聚合威胁 `threat`，不是该路线最终洞口代价 |

普通路径的 `enemies` 与洞口敌人列表统计口径不同：前者围绕路径采样，半径当前为 5 m；后者围绕区域边界，半径当前为 3 m。同一敌人可以只在其中一类统计中出现；两类评分都不检查墙体。

## 10. 输出字段与调用

### 10.1 规划结果

| 字段 | 含义 |
|---|---|
| episode / revision / planned_tick | 对局编号、本局成功规划序号、规划发生的仿真步 |
| robot_id | R7 或 B7 |
| parameters | 本次完整评分参数快照，核对实际生效值时优先查看 |
| robot_snapshot | 规划时机器人状态快照 |
| topology | 本次使用的路网标注 |
| entry_point / entry_edge | 起点投影接入位置及所在连接 |
| total / truncated | 已评分候选数量、搜索是否被截断 |
| selected_id / preview_id | 执行路线编号、当前预览编号 |
| semantic_hazards | enabled、区域几何 map、四区威胁 threats |
| status | planned、executing、arrived、dead、finished |
| trace / distance_travelled / elapsed_s | 执行轨迹、实际走过距离、执行仿真用时 |
| hp_lost | max(0, 规划起始血量 - 当前血量)，补血可抵消，不是累计承伤 |

暂停通过比赛 `running=false` 表示，status 可以仍为 executing。候选 ID 不是排名，排名单独存储在 rank 中；重新摆局后不要仅凭 ID 判断是否同一路线，应比较 nodes 或 points。

### 10.2 每条候选

| 字段 | 含义 |
|---|---|
| id / rank | 本次候选编号、评分排名 |
| nodes / points | 节点序列、实际折线坐标 |
| distance / distance_cost | 路线长度、加权距离代价 (`distance × distance_weight`) |
| exposure / risk_cost | 累计风险积分、加权累计风险代价 (`exposure × enemy_exposure_weight`) |
| peak / peak_cost | 峰值风险、加权峰值代价 (`peak × peak_risk_weight`) |
| enemies | 普通采样影响范围中的去重敌方机器人 ID |
| semantic_regions | 实际经过洞口区域的明细（不产生单独加分） |
| score | 三类代价之和（`distance_cost + risk_cost + peak_cost`） |

`semantic_regions[]` 包含 `name`、`length_m`、`entries`、`visits`、`start_inside`、`threat`、`enemy_multiplier`、`amplified_enemies`。

### 10.3 逐敌洞口威胁

`semantic_hazards.threats.区域名` 包含区域聚合 `threat` 和逐敌 `enemies[]`：

| 字段 | 含义 |
|---|---|
| robot_id / weight | 敌车 ID、所用 `enemy_weights` 基础权重 |
| distance_m | 到区域可通行部分边界的最近距离 |
| distance_factor | 最近距离对应的衰减因子 `max(0, 1 - distance_m / influence_radius_m)` |
| influence | 有效距离影响，数值与 `distance_factor` 相同 |
| multiplier | 洞内实际权重倍率 `1 + (enemy_multiplier - 1) × distance_factor` |
| effective_weight | 洞内放大后有效权重 `weight × multiplier` |
| contribution | `weight × influence` |

### 10.4 HTTP 与 ROS 入口

| 调用 | 用途 |
|---|---|
| GET /meta | 通行图、路网、洞口几何及像素映射信息 |
| GET /state 的 return_home | 当前规划和执行结果；未规划为 null |
| GET /return_home | 完整规划结果，含全部候选折线 |
| POST /action：strategy | 选择单方 return_home |
| POST /action：home_enable / home_disable | 开启或关闭实时计算（关闭时清除路径） |
| POST /action：home_preview，附 id | 预览候选 |
| POST /action：play / pause / step / reset | 执行、暂停、单步、重置 |
| ROS /rm_sim/control 的单方 strategy | 选择 return_home |
| ROS /rm_sim/match_cmd 的 action | home_enable、home_disable、play、pause、step、reset |

HTTP `/state` 为减小体积，只给前 top_routes 条及 selected_id、preview_id 对应候选保留 points。完整导出及 `/return_home` 包含所有 points。当前没有专用的 ROS 评分结果消息；ROS 比赛分组输出继续提供机器人状态和队伍策略。

## 11. 调参方法

先固定场景与其他参数，一次修改一项，再比较同一条路线的代价分解和最终选择。开启实时计算后修改 YAML，在拖动任意车辆或推进单步/运行后会立即按新参数重算，可核对 `parameters` 和 revision。

| 观察到的行为 | 优先检查或调整 |
|---|---|
| 总是选很短但暴露严重的路线 | 提高 enemy_exposure_weight；检查敌人是否在 5 m 普通半径内 |
| 为了一点风险绕行很远 | 提高 distance_weight，或降低累计风险/洞口系数 |
| 短距离高风险路段惩罚不足 | 提高 peak_risk_weight |
| 敌人守洞但路线仍通过 | 查看该洞 threats 与 distance_m；提高对应 `enemy_multiplier`，必要时扩大洞口半径 |
| 敌人距洞 3～5 m 没有触发洞倍数 | 当前洞口半径为 `3 m`；如有需要调整 `semantic_hazards.influence_radius_m` |
| 空洞附近无敌人时总分变化 | 确认是否处于普通 `5 m` 半径内有敌人；空洞本身额外加分为 `0` |
| 修改角色权重后洞内和洞外都变化 | `enemy_weights` 是基础权重；只想加强洞口守卫影响时改区域 `enemy_multiplier` |
| 地图显示很少但左侧候选很多 | `top_routes` 只控制背景绘图，不影响搜索 |

当前 `distance_weight = 1` 时，可以用“等价多走多少米”理解代价尺度：

| 变化 | 新增分数 | 相当于增加的距离代价 |
|---|---:|---:|
| 累计风险 (`exposure`) 增加 1 | 8 | 8 m |
| 峰值风险 (`peak`) 增加 1 | 4 | 4 m |

这些换算说明权重的相对大小，不代表允许用固定距离交换真实生存概率。

建议维护固定摆局集合：空场、单敌由远到近、不同车号同位置、多敌封口、隔墙同距对照、起点在洞内、重复进入、红蓝互换。每次调参保存完整结果，比较最低分路线、三项代价、实际执行距离和净损血。

## 12. 边界情况与当前限制

| 情况 | 说明 |
|---|---|
| 机器人血量非零但很低 | 与满血机器人使用相同角色威胁；仅阵亡会被排除 |
| 敌人没有弹量、关闭自动射击或背对哨兵 | 当前仍按位置、存活和角色参与评分 |
| 基地血量、前哨血量、控制度、剩余时间变化 | 不直接作为评分公式输入 |
| 机器人移动速度、预计到达时间 | 不进入评分；暴露积分按路程，不按时间 |
| 敌人未来移动或云台转动 | 不预测；开启实时计算时可在运行步重算当前快照 |
| 车体相互阻挡或队友掩护 | 当前均不建模，队友不参与路线评分 |
| 已在己方补给区 | 使用当前位置单点候选并标记 arrived；长度、累计风险、洞口代价为零，普通峰值仍取起点风险，所以总分不保证为零 |
| 被测哨兵已阵亡 | 拒绝开始新的回家规划 |
| 分数最低仍然很危险 | 当前没有“所有路线都太危险则等待”的阈值或拒绝执行策略 |
| 直接调用 RouteScorer.score | 这是代价计算入口，不是路线通行性校验器；调用者应先校验几何 |

当前最低分结论仅对固定快照、当前候选和当前权重成立，不能当作真实比赛中的生存保证。对真实安全效果，应保留摆局、参数、实现版本与执行结果进行对照。

## 13. 实现文件与复验

| 文件 | 责任 |
|---|---|
| [config/return_home_scoring.yaml](../config/return_home_scoring.yaml) | 当前全部可调参数 |
| [return_home.py](../src/rmcs_sim/rmcs_sim/return_home.py) | 参数加载、起点接入、候选枚举、普通风险积分、总分排序、执行记录 |
| [semantic_hazards.py](../src/rmcs_sim/rmcs_sim/semantic_hazards.py) | 洞口几何与距离、敌方威胁、精确穿越计数及代价 |
| [return_home_graph.json](../src/rmcs_sim/rmcs_sim/return_home_graph.json) | 独立标定的拓扑节点与连接 |
| [semantic_hazards.json](../src/rmcs_sim/rmcs_sim/semantic_hazards.json) | 打包的四区语义栅格与坐标元数据 |
| [field.py](../src/rmcs_sim/rmcs_sim/field.py) | 通行、射线、区域判断 |
| [import_semantic_hazards.py](../scripts/import_semantic_hazards.py) | 从源 Lua 提取语义栅格，不执行 Lua |
| [test_return_home.py](../src/rmcs_sim/tests/test_return_home.py) | 搜索、可通行性、单方控制、执行和配置更新验证 |
| [test_semantic_hazards.py](../src/rmcs_sim/tests/test_semantic_hazards.py) | 区域距离、敌人远近、隔墙不影响评分、角色累加、穿越计数及选路变化验证 |

在容器的工程根目录运行下面的独立内核示例。它不连接正在运行的 ROS 比赛，也不会改动现有比赛状态：

```bash
source scripts/env.sh
python3 - <<'PY'
from rmcs_sim.engine import Match

sim = Match(strategies={"R": "return_home"})
sim.edit("R7", {"x": 24.3, "y": 8.0})
for robot_id in sim.robots:
    sim.edit(robot_id, {"auto": False})
sim.plan_home()
best = sim.home.data["candidates"][0]
parts = {key: best[key] for key in (
    "distance_cost", "risk_cost", "peak_cost"
)}
print("candidates:", sim.home.data["total"])
print("nodes:", best["nodes"])
print("parts:", parts)
print("score:", best["score"])
assert abs(sum(parts.values()) - best["score"]) < 1e-8
print("ordinary_radius_m:", sim.home.data["parameters"]["sampling"]["influence_radius_m"])
print("hole_radius_m:", sim.home.data["parameters"]["semantic_hazards"]["influence_radius_m"])
PY
```

仅运行评分相关测试：

```bash
source scripts/env.sh
python3 -m unittest discover -s src/rmcs_sim/tests -p 'test_return_home.py' -v
python3 -m unittest discover -s src/rmcs_sim/tests -p 'test_semantic_hazards.py' -v
```

语义图重新导入和像素映射说明见 [洞口专项文档](semantic_hazards.md)。重新导入数据后应检查地图叠加位置并重启服务。
