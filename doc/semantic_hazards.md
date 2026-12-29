# 回家测试：语义洞口风险

完整评分体系见 [评分器详细说明](scorer.md)。本文聚焦洞口专项机制；参数以当前 YAML 和本次规划快照为准。

四个区域为 `red_hole`、`blue_hole`、`red_front_hole`、`blue_front_hole`。名字中的红蓝表示位置，不决定哪支队伍免罚。只有经过区域的路线承担该区域代价，区域依然可通行。

## 距离与敌方威胁

使用存活敌人的位置快照，计算敌人到**区域可通行部分边界**的最近欧氏距离。区域由 0.1 m 栅格方块组成，计算到方块边界的距离，不是到中心的距离；位于区域内时距离为零。阵亡敌人和己方机器人不贡献洞口威胁。1、3、4、7 号继续使用 `enemy_weights`。

```text
距离影响 q = max(0, 1 - 敌人到区域的最近距离 / 影响半径)
关闭视线检查时：有效影响 = q

开启视线检查时：
  在区域可通行格中检查最近内部点及格中心的射线
  可见影响 v = max(0, 1 - 最近可见检查点的距离 / 影响半径)
  没有可见点时 v = 0
  有效影响 = max(occluded_multiplier × q, v)

该敌人贡献 = 车号权重 × 有效影响
区域威胁 = 所有存活敌人的贡献之和
```

视线检查使用当前仿真地图。默认完全遮挡时保留 20% 潜在威胁。最近几何位置被遮挡、较远位置可见时，可见部分按较远的实际检查点距离计算，不直接把近处的满额威胁当作可见威胁。关闭遮挡检查，或遮挡条件相同时，敌人越靠近区域，贡献越大。

这里不使用敌人朝向、当前血量比例和弹量折扣；重装使用现有非零风险权重。洞口威胁按区域整体评估，不区分哨兵进入方向，也不预测敌人运动。原有队友支援减分继续作用于普通路径风险，新增洞口代价不被队友抵消。

## 路线代价

```text
区域代价
  = 进入次数 × entry_cost
  + 区内总长度 × exposure_cost_per_m
  + 连续经过次数 × 区域威胁 × enemy_threat_weight

semantic_cost = 所有经过区域的代价之和
新总分 = 距离代价 + 原累计风险代价 + 原峰值风险代价 + semantic_cost
```

采用路径线段与栅格边界的精确切分，独立于 `sampling.interval_m`。短于 0.2 m 的穿越也会计入。路径在同一危险区内跨越多个拓扑节点只算一次连续经过；离开后重新进入再次计费。路径起点已在区内时，首次经过免收进入分，但仍计算剩余区内长度及敌方威胁。零长度路线不算穿越；仅擦过边界、没有进入半开栅格内部的路径不计穿越。

例如区域内有一台敌方 3 号，权重 1.5，区域威胁为 1.5。路线从外部穿过该洞，区内长度 1.2 m，使用默认参数时：

```text
进入 10 + 暴露 1.2 × 4 + 敌方 1.5 × 20 = 44.8 分
```

这些参数是调参初值，不代表死亡概率或真实伤害。实际伤害仍由仿真射击模块计算。

## YAML 参数

文件：`config/return_home_scoring.yaml`。暂停后点击“计算路线”加载更新。运行期间沿用规划时快照，不自动换路线。

| 字段 | 当前初始值 | 含义 |
|---|---|---|
| semantic_hazards.enabled | true | 启用洞口机制 |
| semantic_hazards.influence_radius_m | 3.0 | 敌人影响半径，米；范围外贡献为零 |
| semantic_hazards.require_line_of_sight | true | 检查敌人到区域的视线 |
| semantic_hazards.occluded_multiplier | 0.2 | 遮挡时保留的影响比例，范围 0～1 |
| semantic_hazards.regions.区域名.entry_cost | 10.0 | 每次进入的基础分 |
| semantic_hazards.regions.区域名.exposure_cost_per_m | 4.0 | 区内每米代价 |
| semantic_hazards.regions.区域名.enemy_threat_weight | 20.0 | 每次连续经过的敌方威胁系数 |

四区分别配置，当前初值相同。必须使用正式名称 `red_front_hole`、`blue_front_hole`；拼成 `red_fronthole` 等会报错，避免静默漏算。半径必须为有限正数，代价必须为有限非负数。旧的自定义 YAML 缺少整个 semantic_hazards 段时保持原行为，洞口机制关闭；也可显式配置 `semantic_hazards: {enabled: false}`。

## 显示和输出

回家测试左侧保留候选列表。候选卡片显示洞口代价，点击后“洞口加分详情”列出实际经过的区域、进入/连续经过次数、长度、区域威胁和三项代价。每个敌人还显示最近边界距离、车号权重、遮挡状态和贡献。

“显示洞口危险区”控制四区叠加显示，当前预览路线经过的区域加深；地图区域标签显示该区威胁值。未经过的区域不加入该条路线分数。

| 输出位置 | 新字段 |
|---|---|
| GET /meta | semantic_hazards：与当前通行图相交后的区域几何、色彩、坐标映射说明 |
| GET /state 的 return_home | revision：成功重新规划后递增，防止同一暂停步重新规划后显示旧详情 |
| GET /state 的 return_home.semantic_hazards | enabled、map、threats（四区的聚合威胁与逐敌贡献） |
| return_home.candidates[] | semantic_cost、semantic_regions |
| semantic_regions[] | name、length_m、entries、visits、start_inside、threat、entry_cost、exposure_cost、enemy_cost、cost |
| threats.区域名.enemies[] | robot_id、weight、contribution、distance_m、visible_distance_m、visibility、distance_factor、influence |
| GET /return_home 和页面导出 | 包含上述结果、规划时机器人及参数快照，以及全部候选折线 |

`visibility` 为 visible / occluded / unchecked；范围外敌人不加入 enemies 列表。区域威胁属于规划时快照，执行过程中不会随敌方阵亡重新计算，需要暂停后重新规划。

## 语义数据来源与坐标

来源为 RMCS 的 `maps/semantic_map/rmuc2027 (2).lua`，仅提取四个名字对应的实际栅格标签，不执行源 Lua，也不从外包矩形替代区域形状。

源文件为 280×150 像素，声明 0.05 m/格；仿真为相同像素尺寸、0.1 m/格。导入明确选择像素对齐，按仿真坐标重解释为 28×15 m：原点左下，像素行从上向下。元数据保留源分辨率 0.05，并记录运行分辨率 0.1。这不是按源文件 0.05 m 原样导入。

打包文件为 `src/rmcs_sim/rmcs_sim/semantic_hazards.json`，运行时不依赖 RMCS 工程路径。原始语义栅格与当前仿真障碍有差异，因此只在当前 `field.json` 可通行格上应用风险和距离。当前有效格数为红洞 108、蓝洞 108、红前洞 321、蓝前洞 310；保留源图的实际差别，不自动镜像补齐。通行和遮挡始终由当前仿真地图决定。

如更换语义图，在宿主机工程根目录重新导入，并检查叠加位置：

```bash
python3 scripts/import_semantic_hazards.py \
  '/home/tcd/Workspace/alliance/main/RMCS/rmcs_ws/src/rmcs-navigation-deps/rmcs-navigation/maps/semantic_map/rmuc2027 (2).lua' \
  --resolution 0.1
```

`--resolution` 为必填，防止误用源文件中的 0.05。更换语义数据或通行图后重启仿真；修改 YAML 权重只需重新计算路线。
