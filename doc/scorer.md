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
| 输入状态 | 路线几何、敌我位置、存活状态、被测队伍、YAML 参数、通行图、洞口语义图 |
| 输出 | 总分、四类代价、沿途敌我统计、洞口逐区明细、候选排名 |
| 优选规则 | 分数越低越优先 |
| 结果含义 | 在当前候选和当前权重下，兼顾风险与路程的最低代价路线 |

分数不是死亡概率，也不是预计掉血量。真实执行时的射击、命中、扣血由仿真规则计算；实际损血和行走时间用于观察结果，不反向参与本次静态评分。

```mermaid
flowchart TD
    A[暂停摆局并读取 YAML] --> B[冻结机器人状态快照]
    B --> C[将哨兵起点接入拓扑路网]
    C --> D[枚举候选简单路径]
    D --> E[普通路径采样与敌我风险]
    D --> F[逐格计算洞口穿越与区域威胁]
    E --> G[距离代价 + 累计风险 + 峰值风险 + 洞口代价]
    F --> G
    G --> H[按总分、长度、节点序列排序]
    H --> I[预览候选或执行最低分路线]
```

## 2. 总分公式与变量

对候选路径 P：

```text
S(P) = wL × L + wI × I + wP × Pmax + H
```

| 符号 | 输出字段 | 含义 | 当前系数 |
|---|---|---|---:|
| L | distance | 实际候选折线总长，米 | wL = 1.0 |
| I | exposure | 沿整条路线累计的净风险积分 | wI = 8.0 |
| Pmax | peak | 普通路径采样点中的最大净风险 | wP = 2.0 |
| H | semantic_cost | 所有经过洞口区域的代价之和 | 各区域独立计算 |
| S | score | 最终总分 | 越低越优先 |

因此当前总分为：

```text
score = distance_cost + risk_cost + peak_cost + semantic_cost
      = L + 8 × I + 2 × Pmax + H
```

各项权重都是人为配置的风险偏好。它们用于比较同一场景的候选，不具备“1 分等于多少 HP”的标定关系。

## 3. 候选路线如何产生

### 3.1 路网和通行约束

路网来自 [return_home_graph.json](../src/rmcs_sim/rmcs_sim/return_home_graph.json)，当前为 46 个节点、58 条双向连接，按仿真当前地图独立标注。只参考 RMCS 的图搜索思路，没有原样沿用 RMCS 的节点坐标。

每个节点必须位于当前可通行格，每条连接必须能直线通过。发现节点在墙内或连接穿墙时，规划会报错；不会把节点自动投影到墙外，也不会在边内部偷偷生成绕行路径。

### 3.2 起点接入

1. 在路网连接上寻找距离哨兵最近、且接入线段无遮挡的投影点。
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

## 4. 普通路径敌我风险

### 4.1 角色权重和参与条件

| 车号 | 角色 | enemy_weights | teammate_weights |
|---|---|---:|---:|
| 1 | 重装 | 0.3 | 0.2 |
| 3 | 步兵 | 1.5 | 1.5 |
| 4 | 步兵 | 1.5 | 1.5 |
| 7 | 哨兵 | 1.0 | 1.0 |

参与条件：机器人存活、距离在影响半径内，且满足当前视线检查。被测哨兵自身始终排除，不提供队友支援。

权重表达评分偏好，不等于真实火力。当前仿真重装不发射，但 1 号仍有非零风险权重，这是对其区域存在的风险假设。基地和前哨站不作为这里的敌人计算。

### 4.2 距离衰减与遮挡

对路径采样位置 x 与机器人位置 p，计算车心到采样点的欧氏距离 d：

```text
f(d, R) = max(0, 1 - d / R)
R = sampling.influence_radius_m，当前为 5 m
```

| d | 0 m | 1 m | 2.5 m | 5 m 及以上 |
|---|---:|---:|---:|---:|
| 距离影响 f | 1.0 | 0.8 | 0.5 | 0 |

默认 `sampling.require_line_of_sight: true`。射线使用当前仿真通行图：无遮挡时 V=1，被墙挡住时 V=0。此处没有保留 20% 威胁的机制；20% 保留只属于洞口评分。

关闭普通路径视线检查时，范围内机器人的影响直接按距离计算。

### 4.3 敌方威胁、队友支援和局部净风险

```text
E(x) = Σ敌方（角色权重 × f(d, R) × V）
A(x) = Σ队友（角色权重 × f(d, R) × V）
r(x) = max(0, E(x) - kA × A(x))
kA = scoring.teammate_discount，当前为 0.5
```

例如，同一采样位置附近有以下无遮挡机器人：

| 机器人 | 阵营关系 | 权重 | 距离 | 距离影响 | 加权贡献 |
|---|---|---:|---:|---:|---:|
| B3 | 敌方 | 1.5 | 1 m | 0.8 | 1.2 |
| B7 | 敌方 | 1.0 | 2.5 m | 0.5 | 0.5 |
| R3 | 队友 | 1.5 | 2 m | 0.6 | 0.9 |

```text
E = 1.2 + 0.5 = 1.7
A = 0.9
r = max(0, 1.7 - 0.5 × 0.9) = 1.25
```

多个敌人和多个队友分别累加。队友最多把当前位置风险抵消至零，不能使路线获得负风险分，也不会减少路线长度或洞口代价。

### 4.4 采样与梯形积分

每条长度为 ell 的直线段划分成 n 个等长小段：

```text
n = max(1, ceil(ell / sampling.interval_m))
ds = ell / n
```

当前 `sampling.interval_m=0.2`，所以实际相邻采样点间距不超过 0.2 m。起点、每段终点都参与计算。

```text
累计净风险 I = Σ [ds × (r前 + r后) / 2]
峰值风险 Pmax = 所有采样点 r 的最大值
risk_cost = scoring.enemy_exposure_weight × I
peak_cost = scoring.peak_risk_weight × Pmax
```

例如，相邻点间隔 0.2 m，净风险依次为 `[0, 1, 2, 1, 0]`：

```text
I = 0.2 × [(0+1)/2 + (1+2)/2 + (2+1)/2 + (1+0)/2] = 0.8
risk_cost = 8 × 0.8 = 6.4
Pmax = 2
peak_cost = 2 × 2 = 4
```

如果这条 0.8 m 的路径不经过洞口，则总分为 `0.8 + 6.4 + 4 = 11.2`。

### 4.5 明细统计与实际计分的区别

| 字段 | 作用 |
|---|---|
| enemies / allies | 在普通采样中进入影响范围并满足视线条件的机器人 ID，整条路线去重 |
| enemy_exposure | 原始敌方威胁 E 的路径积分，供解释结果 |
| support | 原始队友支援 A 的路径积分，供解释结果 |
| exposure | 先在各采样点抵扣队友、截断至零，再积分的净风险 I；实际参与总分 |
| peak | 净风险 r 的采样峰值；实际参与总分 |

同一个敌人只在人数统计中出现一次，但沿多个路段持续产生威胁时，会持续贡献积分。人数不是直接的加分项，零权重机器人也可能出现在统计列表中。

不能用 `enemy_exposure - 0.5 × support` 简单替代 exposure：实现是在每个位置先做 `max(0, ...)`，再进行积分。

## 5. 洞口危险代价

### 5.1 区域与地图坐标

四个正式名称为 `red_hole`、`blue_hole`、`red_front_hole`、`blue_front_hole`。其中 `front_hole` 必须有下划线。

源语义栅格为 280×150 像素，源文件声明 0.05 m/格；导入时明确按当前仿真的 0.1 m/格进行像素对齐，覆盖 28×15 m。运行时使用打包的 [semantic_hazards.json](../src/rmcs_sim/rmcs_sim/semantic_hazards.json)，不依赖 RMCS 工程目录。

区域形状由实际栅格组成，不用外包矩形代替。仅保留与当前 `field.json` 可通行格相交的部分，通行和遮挡仍以当前地图为准。几何距离使用这些 0.1 m 方格的边界，位于区域内部时距离为零。

区域名中的红蓝只表示地图位置。红方通过红洞、蓝方通过蓝洞都按同样规则计费。当前四区的代价参数相同，但可以分别修改。

### 5.2 敌人到区域的距离

普通风险看“敌人离当前路径采样点多近”，洞口风险看“敌人离整个洞区域多近”。

```text
dnear = 敌人到区域可通行部分的最近欧氏距离
q = max(0, 1 - dnear / Rh)
Rh = semantic_hazards.influence_radius_m，当前为 3 m
```

这是几何距离，不是敌人绕过墙体到洞口的导航距离。距离大于或等于 Rh 时贡献为零；区域内 dnear=0，距离影响为 1。

只考虑被测哨兵的存活敌人。洞口角色权重直接复用 `enemy_weights`；队友不降低洞口威胁。

### 5.3 洞口遮挡与有效影响

默认启用视线检查。实现检查区域可通行格中的最近内部点和格中心，使用无遮挡检查点中的最近距离计算可见影响：

```text
dvisible = 被检查点中最近的可见位置距离
v = max(0, 1 - dvisible / Rh)
没有可见检查点时，v = 0

u = max(ko × q, v)
ko = semantic_hazards.occluded_multiplier，当前为 0.2
```

| 情况 | 处理 |
|---|---|
| 关闭洞口视线检查 | u=q |
| 最近部分可见 | 通常接近按最近距离计算的满额影响 |
| 近处遮挡、远处可见 | 可见影响按较远的实际检查点距离计算，同时保留 ko×q 的下限 |
| 完全遮挡 | u=0.2×q |
| 超出洞口影响半径 | u=0 |

因此不能把“任何位置可见”理解成自动按最近边界距离满额计分。`visible_distance_m` 是本实现所检查点中的最近可见距离，不是对区域连续边界的解析可见性求解。

同一遮挡条件下，敌人越近贡献越大；隔墙贴近的敌人可能比稍远但直接可见的敌人贡献低。

### 5.4 区域威胁与角色权重

```text
某敌人的贡献 = enemy_weights[车号] × u
区域威胁 Tz = 对该区域有影响的所有存活敌人的贡献之和
```

下面假设只有一台权重为 1.5 的敌方 3 号，最近位置可见，Rh=3 m：

| 到洞的距离 | q | 区域威胁贡献 | 一次经过的敌方代价 20×T |
|---|---:|---:|---:|
| 区内，0 m | 1 | 1.5 | 30 |
| 0.5 m | 5/6 | 1.25 | 25 |
| 1 m | 2/3 | 1.0 | 20 |
| 1.5 m | 1/2 | 0.75 | 15 |
| 2 m | 1/3 | 0.5 | 10 |
| 3 m 及以上 | 0 | 0 | 0 |

多个敌人累加。同一个敌人可以同时对多个区域产生威胁，但路线只承担实际经过区域的代价。

### 5.5 进入、暴露与卡口三项代价

对某个区域 z：

```text
Hz = Nz_enter × Cz_enter
   + Lz × Cz_length
   + Nz_visit × Tz × Cz_enemy
H = Σ Hz
```

| 符号 | 字段或参数 | 含义 | 当前值 |
|---|---|---|---:|
| Nz_enter | entries | 从外部进入区域的次数 | 根据路径计算 |
| Nz_visit | visits | 连续经过区域的次数，包含起点已在区内的首次经过 | 根据路径计算 |
| Lz | length_m | 路线在该区域内部的总长度，米 | 根据路径计算 |
| Tz | threat | 区域聚合敌方威胁 | 根据敌人快照计算 |
| Cz_enter | entry_cost 参数 | 每次进入的基础代价 | 10 |
| Cz_length | exposure_cost_per_m | 区内每米代价 | 4 |
| Cz_enemy | enemy_threat_weight | 每次连续经过的敌方威胁系数 | 20 |

例如，从外部穿越一次，区内长 1.2 m、区域威胁 1.5：

```text
进入代价 = 1 × 10 = 10
暴露代价 = 1.2 × 4 = 4.8
敌方代价 = 1 × 1.5 × 20 = 30
区域代价 = 44.8
```

没有敌人时同样穿越的代价是 `10 + 4.8 = 14.8`，表示通道自身存在的基础风险。敌人距洞 1 m 且无遮挡时，T=1.0，区域代价为 `10 + 4.8 + 20 = 34.8`。同一位置完全遮挡时，T=0.2，区域代价为 `10 + 4.8 + 4 = 18.8`。

### 5.6 穿越判定和计数边界

洞口判定对每条实际线段按 0.1 m 栅格边界切分，并累计其中属于危险区的长度，不使用普通风险的 0.2 m 采样间距。

| 路径行为 | 结果 |
|---|---|
| 路线没有经过该区域 | 该区域总加分为零，即使附近有敌人 |
| 在同一区域内跨越多个拓扑节点 | 保持同一次连续经过，不重复收取进入和敌方代价 |
| 离开后再进入 | 增加进入次数和连续经过次数，重新计费 |
| 起点已经在区域内 | 首次免进入分；剩余长度与首次敌方代价仍计入 |
| 零长度路径 | 不算区域穿越，洞口代价为零 |
| 只触碰边界、没有进入半开栅格内部 | 不计穿越 |
| 队友很多 | 普通路径风险可以降低，洞口代价保持按敌方威胁计算 |

同一个敌人可能同时贡献普通路径风险和洞口威胁，这是有意的两层加分：前者描述沿途暴露，后者额外描述危险通道被卡住的程度。

## 6. 完整计算示例

假设一条路线的计算结果如下。这些数值用于说明公式，不是某场实测数据。

| 指标 | 数值 |
|---|---:|
| 路线长度 L | 40 m |
| 累计净风险 I | 3 |
| 峰值净风险 Pmax | 1.2 |
| 洞口进入次数 | 1 |
| 洞内长度 | 1.2 m |
| 该洞区域威胁 | 1.5 |

```text
distance_cost = 40 × 1 = 40
risk_cost = 3 × 8 = 24
peak_cost = 1.2 × 2 = 2.4
semantic_cost = 1 × 10 + 1.2 × 4 + 1 × 1.5 × 20 = 44.8
score = 40 + 24 + 2.4 + 44.8 = 111.2
```

再看两个假设候选：

| 路线 | 长度 L | 累计净风险 I | 峰值 Pmax | 洞口代价 H | 总分 |
|---|---:|---:|---:|---:|---:|
| A：较短但受威胁 | 30 | 5 | 1.5 | 44.8 | 117.8 |
| B：较长但更安全 | 40 | 2 | 0.8 | 14.8 | 72.4 |

B 多走 10 m，但降低的风险代价更多，因此会被优先选择。

## 7. YAML 参数与校验

### 7.1 普通评分与搜索配置

| 参数 | 当前值 | 约束与意义 |
|---|---|---|
| version | 1 | 当前支持的配置版本 |
| route_search.max_paths | null | null 或正整数；正整数会限制候选收集 |
| route_search.merge_edges | false | 当前仅支持 false，保留逐边几何 |
| sampling.interval_m | 0.2 | 有限正数；控制普通风险积分采样 |
| sampling.influence_radius_m | 5.0 | 有限正数；普通敌我影响半径 |
| sampling.distance_falloff | linear | 当前仅支持 linear |
| sampling.require_line_of_sight | true | 布尔值；普通风险的视线检查 |
| enemy_weights | 1:0.3、3:1.5、4:1.5、7:1.0 | 必须包含字符串车号 1、3、4、7，权重有限且非负 |
| teammate_weights | 1:0.2、3:1.5、4:1.5、7:1.0 | 同上，被测哨兵自身不参与 |
| scoring.distance_weight | 1.0 | 有限且严格大于零 |
| scoring.enemy_exposure_weight | 8.0 | 有限非负数 |
| scoring.teammate_discount | 0.5 | 有限非负数，作用于局部净风险；不限制必须小于等于 1 |
| scoring.peak_risk_weight | 2.0 | 有限非负数 |
| display.top_routes | 10 | 正整数；背景绘图数量，不限制评分和列表 |

### 7.2 洞口配置

| 参数 | 当前值 | 约束与意义 |
|---|---|---|
| semantic_hazards.enabled | true | 布尔值 |
| semantic_hazards.influence_radius_m | 3.0 | 有限正数；独立于普通路径 5 m 半径 |
| semantic_hazards.require_line_of_sight | true | 布尔值；独立控制洞口视线检查 |
| semantic_hazards.occluded_multiplier | 0.2 | 0～1 的有限数，完全遮挡时保留的距离影响比例 |
| semantic_hazards.regions.区域名.entry_cost | 10.0 | 每次进入代价，有限非负数 |
| semantic_hazards.regions.区域名.exposure_cost_per_m | 4.0 | 区内每米代价，有限非负数 |
| semantic_hazards.regions.区域名.enemy_threat_weight | 20.0 | 每次连续经过的威胁系数，有限非负数 |

必须完整配置四个正式区域名称。名称拼错或字段不完整时会报错，避免静默漏算。

可以显式关闭洞口机制：

```yaml
semantic_hazards:
  enabled: false
```

旧的自定义 YAML 缺少整个 `semantic_hazards` 段时，加载器会保持原有行为，洞口机制关闭。工程当前 YAML 已显式启用。

### 7.3 参数文件位置与生效时间

1. 指定启动参数 `return_home_config` 时，使用指定文件。
2. 未指定时，优先使用工程根目录的 `config/return_home_scoring.yaml`。
3. 工程配置不存在时，使用安装包 share 目录的副本。

配置在显式“计算路线”时读取。没有旧规划而直接开始时，也会先读取并规划；已有规划的继续执行会沿用旧参数快照。

修改 YAML 后暂停并重新计算即可。修改 Python、语义数据或通行图后需要重启服务；语义图与拓扑几何在进程内缓存。

## 8. 规划快照与执行生命周期

| 操作或事件 | 对评分结果的影响 |
|---|---|
| 点击计算路线 | 冻结机器人状态、读取 YAML、重新枚举和评分 |
| 成功重新规划 | revision 递增，selected_id 和 preview_id 默认指向新的最低分路线 |
| 配置非法或规划失败 | 抛出错误，不覆盖之前成功的结果 |
| 点击候选 | 改变 preview_id，显示该候选，不改变 selected_id |
| 点击执行最安全路线 | 执行 selected_id 的几何路线 |
| 暂停后继续 | 保留路线进度和规划时评分，继续原路线 |
| 编辑任意机器人属性 | 回家测试需先暂停；成功编辑会清除旧规划 |
| 执行中敌人阵亡 | 本次规划的威胁快照不自动重算 |
| 哨兵到家 | 标记 arrived 并暂停 |
| 哨兵阵亡 | 标记 dead 并停止测试 |
| 比赛结束 | 停止执行，记录结束状态 |
| 重置 | 清除本次规划，保留所选队伍策略，恢复场景出生状态 |

评分器没有随机采样或随机扣分。同一几何、机器人快照、配置和实现版本下，排序可复验。随机种子记录在结果中用于仿真实验复现，但不直接作为评分公式输入。

## 9. 页面信息如何解读

回家测试时左侧比赛日志替换为候选列表。列表按 score 升序，点击后显示四项代价和逐洞明细。洞口明细包括进入/连续经过次数、区内距离、三项加分，以及各敌人的边界距离、权重、遮挡状态和贡献。

| 地图元素 | 含义 |
|---|---|
| 绿线 | 当前最低分路线 |
| 蓝线 | 点击预览的其他候选 |
| 灰线 | 排名靠前的背景候选，由 top_routes 控制 |
| 橙线 | 实际执行轨迹 |
| 洞口着色 | 当前可通行区域中的四个危险区，预览路线经过的区域加深 |
| 洞口标签数值 | 该区域的聚合威胁 Tz，不是该路线最终洞口代价 |

普通路径的 enemies/allies 与洞口敌人列表统计口径不同：前者围绕路径采样，后者围绕区域。例如，一个隔墙靠近洞口的敌人可以在普通风险中贡献零，但在洞口中保留 20% 潜在影响。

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
| distance / distance_cost | 长度 L、加权距离代价 |
| enemy_exposure / support | 原始敌方暴露积分、原始队友支援积分 |
| exposure / risk_cost | 净风险积分 I、加权累计风险代价 |
| peak / peak_cost | 峰值净风险、加权峰值代价 |
| enemies / allies | 普通采样影响范围中的去重机器人 ID |
| semantic_cost | 洞口总加分 H |
| semantic_regions | 实际经过区域的逐区明细 |
| score | 四类代价之和 |

`semantic_regions[]` 包含 `name`、`length_m`、`entries`、`visits`、`start_inside`、`threat`、`entry_cost`、`exposure_cost`、`enemy_cost`、`cost`。

注意：区域结果中的 `entry_cost` 是“进入次数×参数”的已计算代价，不是 YAML 中的单次进入参数。类似地，结果中的 `enemy_cost` 已乘过连续经过次数和区域威胁。

### 10.3 逐敌洞口威胁

`semantic_hazards.threats.区域名` 包含区域聚合 `threat` 和逐敌 `enemies[]`：

| 字段 | 含义 |
|---|---|
| robot_id / weight | 敌车 ID、所用 enemy_weights 权重 |
| distance_m | 到区域可通行部分边界的最近距离 |
| distance_factor | 最近距离对应的 q |
| visible_distance_m | 检查点中最近的可见距离，没有可见点或未检查时为 null |
| visibility | visible、occluded 或 unchecked；范围外敌人不加入聚合列表 |
| influence | 遮挡处理后的有效影响 u |
| contribution | weight × influence |

### 10.4 HTTP 与 ROS 入口

| 调用 | 用途 |
|---|---|
| GET /meta | 通行图、路网、洞口几何及像素映射信息 |
| GET /state 的 return_home | 当前规划和执行结果；未规划为 null |
| GET /return_home | 完整规划结果，含全部候选折线 |
| POST /action：strategy | 选择单方 return_home |
| POST /action：home_plan | 暂停时重新规划 |
| POST /action：home_preview，附 id | 预览候选 |
| POST /action：play / pause / step / reset | 执行、暂停、单步、重置 |
| ROS /rm_sim/control 的单方 strategy | 选择 return_home |
| ROS /rm_sim/match_cmd 的 action | home_plan、play、pause、step、reset |

HTTP `/state` 为减小体积，只给前 top_routes 条及 selected_id、preview_id 对应候选保留 points。完整导出及 `/return_home` 包含所有 points。当前没有专用的 ROS 评分结果消息；ROS 比赛分组输出继续提供机器人状态和队伍策略。

## 11. 调参方法

先固定场景与其他参数，一次修改一项，再比较同一条路线的代价分解和最终选择。修改后暂停并重新计算，检查 `parameters` 和 revision 确认新参数已生效。

| 观察到的行为 | 优先检查或调整 |
|---|---|
| 总是选很短但暴露严重的路线 | 提高 enemy_exposure_weight；检查遮挡与敌人是否在 5 m 普通半径内 |
| 为了一点风险绕行很远 | 提高 distance_weight，或降低累计风险/洞口系数 |
| 短距离高风险路段惩罚不足 | 提高 peak_risk_weight |
| 队友聚集后路线变得过于乐观 | 降低 teammate_discount 或对应 teammate_weights |
| 敌人守洞但路线仍通过 | 查看该洞 threats 与 visibility；提高对应 enemy_threat_weight，必要时扩大洞口半径 |
| 敌人距洞 3～5 m 只有普通风险、没有洞口威胁 | 当前两个半径就是 5 m 与 3 m；如有需要调整 semantic_hazards.influence_radius_m |
| 没有敌人时仍强烈绕开洞 | 降低 entry_cost 或 exposure_cost_per_m |
| 对隔墙敌人惩罚过重 | 降低 occluded_multiplier；设为 0 时完全遮挡不贡献洞口敌方代价 |
| 修改角色权重后普通路线和洞口都变化 | enemy_weights 被两层共用；只想加强洞口时改区域 enemy_threat_weight |
| 地图显示很少但左侧候选很多 | top_routes 只控制背景绘图，不影响搜索 |

当前 distance_weight=1 时，可以用“等价多走多少米”理解代价尺度：

| 变化 | 新增分数 | 相当于增加的距离代价 |
|---|---:|---:|
| 累计净风险 I 增加 1 | 8 | 8 m |
| 峰值净风险增加 1 | 2 | 2 m |
| 多进入一次洞，其他项不变 | 10 | 10 m |
| 洞内多走 1 m | 4 | 4 m，此外总路线长度本身还增加 1 m |
| 一次经过的洞口威胁增加 1 | 20 | 20 m |

这些换算说明权重的相对大小，不代表允许用固定距离交换真实生存概率。

建议维护固定摆局集合：空场、单敌由远到近、不同车号同位置、多敌封口、队友支援、完全遮挡、起点在洞内、重复进入、红蓝互换。每次调参保存完整结果，比较最低分路线、四项代价、实际执行距离和净损血。

## 12. 边界情况与当前限制

| 情况 | 说明 |
|---|---|
| 机器人血量非零但很低 | 与满血机器人使用相同角色威胁；仅阵亡会被排除 |
| 敌人没有弹量、关闭自动射击或背对哨兵 | 当前仍按位置、存活和角色参与评分 |
| 基地血量、前哨血量、控制度、剩余时间变化 | 不直接作为评分公式输入 |
| 机器人移动速度、预计到达时间 | 不进入评分；暴露积分按路程，不按时间 |
| 敌人未来移动或云台转动 | 不预测；执行期间不自动重新规划 |
| 车体相互阻挡或队友挡弹 | 当前不建模，队友支援是风险折扣假设 |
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
| [semantic_hazards.py](../src/rmcs_sim/rmcs_sim/semantic_hazards.py) | 洞口几何、距离和遮挡、敌方威胁、精确穿越计数及代价 |
| [return_home_graph.json](../src/rmcs_sim/rmcs_sim/return_home_graph.json) | 独立标定的拓扑节点与连接 |
| [semantic_hazards.json](../src/rmcs_sim/rmcs_sim/semantic_hazards.json) | 打包的四区语义栅格与坐标元数据 |
| [field.py](../src/rmcs_sim/rmcs_sim/field.py) | 通行、射线、区域判断 |
| [import_semantic_hazards.py](../scripts/import_semantic_hazards.py) | 从源 Lua 提取语义栅格，不执行 Lua |
| [test_return_home.py](../src/rmcs_sim/tests/test_return_home.py) | 搜索、可通行性、单方控制、执行和配置更新验证 |
| [test_semantic_hazards.py](../src/rmcs_sim/tests/test_semantic_hazards.py) | 区域距离、敌人远近、遮挡、角色累加、穿越计数及选路变化验证 |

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
    "distance_cost", "risk_cost", "peak_cost", "semantic_cost"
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
