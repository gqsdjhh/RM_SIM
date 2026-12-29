# 回家路线评分参数

完整公式、参数、计算示例和调参方法见 [评分器详细说明](scorer.md)。

参数文件为 [config/return_home_scoring.yaml](../config/return_home_scoring.yaml)。洞口机制见 [语义洞口风险](semantic_hazards.md)：敌人越靠近洞区域，经过该洞的路线加分越高。

已接入 `return_home` 回家测试模式。仅选定一方哨兵移动，其余七台车辆固定位置与云台，自动发射按各车设置保留。回家目的地为己方补给区；不接模型。

## 使用

1. 在暂停状态，把红方或蓝方策略切换为“回家测试”，同一时间仅允许一方使用。
2. 摆放哨兵与敌人，修改血量、弹量和自动发射设置。
3. 左侧比赛日志替换为候选路径面板。点击“开启实时计算”，立即按总分升序列出全部候选并持续开启实时更新：此后在暂停时拖动或改属性、以及运行期间每步（20 Hz）都会自动重算全部候选；点击“关闭实时计算”则停止重算并清除当前路径与列表。
4. 点击列表中的路径，左侧显示总分、距离代价、累计风险、峰值风险、敌人数量及本次使用的权重；地图高亮该候选。点击预览不会改变执行路线。
5. 点击“执行最安全路线”，在开启实时计算状态下沿最低分路线行进并在 20 Hz 每步动态改道，可暂停继续、单步或倍速。抵达补给点、哨兵阵亡或比赛结束时停止。
6. “导出结果”下载完整 JSON，含全部路线折线和评分、规划时机器人快照、拓扑、参数快照及实际轨迹。切回其他策略后恢复日志和原控制方式。

地图绿线表示最低分，红线表示点击预览，灰线表示得分靠前的候选，橙线表示实际轨迹。左侧列表包含所有候选；`display.top_routes` 仅限制同时绘制的背景候选，选中路线始终显示。“显示路网标点与连接”可查看重新标定的点号，见 [拓扑标注表](return_home_topology.md)。

## 参考的 RMCS 路径方案

参考工程为 `Workspace/alliance/main/RMCS/rmcs_ws/src/rmcs-navigation-deps/rmcs-navigation`。

| 文件与函数 | 已有能力 | 回家测试的对应处理 |
|---|---|---|
| src/lua/map/rmuc.lua | 命名节点、有向边及导航任务 | 只参考图结构，节点坐标与连接已按当前地图独立重标 |
| src/lua/map/core.lua 的 search_routes | DFS 枚举全部简单路径，保留逐条边、距离和边数 | 生成全部回家候选 |
| search_routes 的 via | 要求经过指定节点，不规定顺序 | 当前回家测试未开放 via 约束 |
| search_routes 的 max_paths | 收集指定数量后停止 DFS | 由 YAML 的 max_paths 设置，默认 null |
| src/lua/intent/supply.lua 的 select_route | 当前选择边数最少的路线 | 替换为基于敌我和路程的路线评分 |
| Map:compile | 将原始路线编译为执行任务，可合并普通边或保留关键停靠点 | 回家测试默认逐边执行，保持评分路线与执行路线一致 |
| action:follow_tasks | 依次执行任务、更新当前节点、支持条件中断 | 执行所选路线，记录进度 |

RMCS 当前的 supply.lua 已采用 search_routes → select_route → compile → follow_tasks。评分器应放在 select_route 对应层，保留图结构和路线执行职责。

全部路径的范围为已建拓扑图中的全部无环路径。max_paths 不为 null 时，收集的是 DFS 遍历中首先找到的若干条，不能将这些候选视为最优的若干条。仅限制显示数量不会减少实际评分的路线数。

RMCS 中 MapRoute.distance 是节点间直线距离之和。仿真评分应使用每条拓扑边对应的实际可通行折线长度，并把机器人当前位置接入拓扑图的连接段计入路程与风险，防止忽略起点附近敌人。

## 评分规则

对路径上每个采样位置按两段线性距离衰减计算敌方威胁（不计队友影响）：

```text
0 <= 距离 <= breakpoint_m (3.0 m):
  距离影响 = 1 - (1 - breakpoint_factor) × (距离 / breakpoint_m)
breakpoint_m < 距离 < influence_radius_m (5.0 m):
  距离影响 = breakpoint_factor × (influence_radius_m - 距离) / (influence_radius_m - breakpoint_m)
距离 >= influence_radius_m:
  距离影响 = 0

局部风险 = Σ（敌方车号权重 × 距离影响）

累计风险 = 沿路径积分（局部风险 × 路段长度）
峰值风险 = 整条路径中最大的局部风险

总分 = distance_weight × 实际路径长度
     + enemy_exposure_weight × 累计风险
     + peak_risk_weight × 峰值风险
```

其中经过洞口且敌人距洞 ≤ `3 m` 时，该洞内采样点的敌方权重按洞口 `enemy_multiplier` 倍率放大，空洞额外加分为 `0`。

积分采用分段梯形积分，长度短于采样间距的最后一段按实际长度计算。零长度路径的距离和累计风险为零，峰值风险取起点风险。

阵亡敌人不参与计算，己方队友不参与评分，路径总分保持非负。初版将存活敌人按车号权重计入，不额外按弹量或血量折扣，便于单独验证这几项权重。

普通路径与洞口评分均不做视线判断，墙体不降低敌方影响；仍按距离和角色权重计算。地图通行检查继续用于验证路线。

分数最小的路径优先。总分相同优先选择距离较短者，再按稳定的节点序列打破平局，确保相同局面可复现。

## 参数表

| 参数 | 默认值 | 含义 |
|---|---|---|
| route_search.max_paths | null | 全量枚举简单路径，可用正整数限制候选数量 |
| route_search.merge_edges | false | 默认逐边执行 |
| sampling.interval_m | 0.2 | 路径采样间距，米 |
| sampling.influence_radius_m | 5.0 | 敌方影响半径，米 |
| sampling.distance_falloff | piecewise_linear | 两段线性距离衰减（兼容 `linear`） |
| sampling.breakpoint_m | 3.0 | 近距离折点距离，米 |
| sampling.breakpoint_factor | 0.8 | 折点处保留的距离影响 |
| enemy_weights | 1号0.3、3号1.5、4号1.5、7号1.0 | 敌方各角色威胁权重 |
| scoring.distance_weight | 1.0 | 距离代价系数 |
| scoring.enemy_exposure_weight | 8.0 | 累计风险系数 |
| scoring.peak_risk_weight | 4.0 | 峰值风险系数 |
| display.top_routes | 10 | 地图同时绘制的背景候选数量，列表仍包含全部候选 |

表中为当前 YAML 的初始值，修改后以配置文件为准。当前仿真重装不发射，因此敌方 1 号使用较低权重。该非零值是保守的区域风险假设，不表示当前仿真中存在重装射击伤害。

加载器在开始测试前检查数值有限且非负，采样间距和影响半径严格大于零，distance_weight 严格大于零，角色键完整，max_paths 为 null 或正整数，top_routes 为正整数。配置变更在重新规划时使用新版本，并在每次评分结果中保留所用参数快照。

## 显示与可复验性

每条候选记录节点序列、实际几何折线、长度、去重敌人数、累计风险、峰值风险和总分。记录搜索是否完成、总候选数和参数快照。

敌人数用于解释路线，具体得分依据距离衰减和暴露路程累计。相同敌人可在不同路段持续贡献风险，但统计人数时只记一次。


## 当前路网与执行边界

路网位于 `src/rmcs_sim/rmcs_sim/return_home_graph.json`，以当前 `field.json` 独立标注 46 个节点、58 条双向边。未沿用 RMCS 的节点坐标，也不会把落入墙内的节点自动投影出去。每个节点必须处于白色主通路，每条边必须直线可通行，违反时拒绝规划并报告具体节点或边。

当前位置投影至最近可见路段，保留朝两端出发的候选，并把接入段计入评分。投影在边内部时从搜索图移除原边，防止先走向端点再沿同边折返。世界坐标和节点编号对红蓝共用，终点分别为 `R_HOME`、`B_HOME`。

“全部路径”指该拓扑图上的全部不重复节点的路线，不代表连续自由空间里所有可能的几何轨迹。普通边不合并。开启实时计算后，每次修改机器人状态或 20 Hz 执行推进时都会重新加载/校验配置并全量重算全部候选，实时更新最低分路线与左侧列表；关闭实时计算后立即停止计算并清空结果显示。修改拓扑或地图需要重启服务。

初版按空间风险评分，不预测敌人移动和云台转动，不按血量、弹量折算威胁；机器人之间不阻挡。净损血是起始血量减当前血量，补血会抵消该指标，不能当成累计受伤量。

## 调用与结果字段

| 调用 | 用途 |
|---|---|
| POST /action，`{"op":"strategy","team":"R","strategy":"return_home"}` | 选红方哨兵测试，蓝方换 B |
| POST /action，`{"op":"home_enable"}` | 开启实时计算并立即全量评估全部候选 |
| POST /action，`{"op":"home_disable"}` | 关闭实时计算并清除路径与列表显示 |
| POST /action，`{"op":"home_preview","id":123}` | 预览指定候选，编号取本次结果 |
| POST /action，`{"op":"play"}` | 执行最低分路线（需先开启实时计算） |
| POST /action，pause / step / reset | 暂停 / 单步 / 重置 |
| GET /state 的 return_home / return_home_enabled | 列表评分与显示所需折线（未开启/未规划时为 null）及实时计算开关状态 |
| GET /return_home | 完整结果，含全部候选折线，未规划时为 null |
| ROS /rm_sim/control 的 red.strategy 或 blue.strategy | 填 return_home 进入测试；速度输入不能接管测试中的车辆 |
| ROS /rm_sim/match_cmd 的 action | home_enable / home_disable / play / pause / step / reset |
| ROS /rm_sim/match_info 的 red.strategy 或 blue.strategy | 输出 return_home，现有机器人位置、血量、弹量字段继续输出 |

结果包含 revision、semantic_hazards、robot_id、episode、planned_tick、seed、step_s、entry_edge、entry_point、status、total、truncated、selected_id、preview_id、parameters、robot_snapshot、topology、candidates、trace、elapsed_s、distance_travelled、hp_lost。`status` 为 planned / executing / arrived / dead / finished，暂停用比赛 running=false 表示。

候选包括 id、rank、nodes、points、distance、exposure、peak、enemies、distance_cost、risk_cost、peak_cost、semantic_regions、score。`/state` 中仅前 top_routes 条及选中/预览路线携带 points；完整导出包含每一条的 points。敌人列表按影响范围和存活状态统计，逐车号去重；阵亡敌人与己方车辆全部排除。

默认参数路径优先使用工程根目录 `config/return_home_scoring.yaml`，安装部署时使用包 share 目录副本。可在启动时传入 `return_home_config:=/absolute/path/scoring.yaml` 指定文件。
