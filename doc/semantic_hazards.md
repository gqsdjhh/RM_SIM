# 回家测试：语义洞口风险

完整评分体系见 [评分器详细说明](scorer.md)。本文聚焦洞口专项机制；参数以当前 YAML 和本次规划快照为准。

四个区域为 `red_hole`、`blue_hole`、`red_front_hole`、`blue_front_hole`。名字中的红蓝表示位置，不决定哪支队伍免罚。只有经过区域的路线承担该区域代价，区域依然可通行。

## 距离与敌方威胁

使用存活敌人的位置快照，计算敌人到**区域可通行部分边界**的最近欧氏距离。区域由 0.1 m 栅格方块组成，计算到方块边界的距离，不是到中心的距离；位于区域内时距离为零。阵亡敌人和己方机器人不贡献洞口威胁。1、3、4、7 号继续使用 `enemy_weights`。

```text
距离影响 q = max(0, 1 - 敌人到区域的最近距离 / 影响半径)
该敌人贡献 = 车号权重 × q
区域威胁 = 所有存活敌人的贡献之和
```

区域威胁只由距离、角色权重和存活状态决定，墙体不会筛掉敌人或降低其贡献。`influence` 与 `distance_factor` 都表示 q，敌人越靠近区域贡献越大。

这里不使用敌人朝向、当前血量比例和弹量折扣；重装使用现有非零风险权重。洞口威胁按区域整体评估，不区分哨兵进入方向，也不预测敌人运动；不计入任何队友影响或抵扣。

## 洞内敌人倍率放大与路径风险

不再单独收取“过洞固定分”或“洞口附加分”：空洞（附近无敌人）额外加分为 **0**。洞口只影响**路线经过该洞内部**且**敌人距洞口边界 ≤ 影响半径（当前 `3.0 m`）**时的敌方权重倍率：

```text
距离影响 q = max(0, 1 - 敌人到洞口边界最近距离 / 3.0)
洞内权重倍率 = 1 + (enemy_multiplier - 1) × q
洞内有效权重 = enemy_weights[车号] × 洞内权重倍率
```

- 敌人距洞 ≥ `3.0 m` 时，`q = 0`，洞内权重倍率为 `1.0`（不放大）。
- 敌人位于洞口内部时，`q = 1`，洞内权重倍率达到上限 `enemy_multiplier`（当前 `3.0×`）。
- 路线未经过该洞（采样点在洞外）时，所有敌人保持 `1.0×` 原权重。
- 洞内放大后的敌方威胁直接并入路径采样点的风险汇总（无队友抵扣），并通过 `exposure`（累计风险）与 `peak`（峰值风险）计入总分：

```text
总分 = distance_cost + risk_cost + peak_cost
```

采用路径线段与 `0.1 m` 栅格边界的精确切分，再按 `sampling.interval_m` 分段采样；即便穿洞长度短于 `0.2 m`，洞内子段也不会被跳过。

这些参数是调参初值，不代表死亡概率或真实伤害。实际伤害仍由仿真射击模块计算。

## YAML 参数

文件：`config/return_home_scoring.yaml`。开启实时计算时自动检测文件变更并加载，摆位编辑或 20 Hz 运行步均实时按最新配置更新。

| 字段 | 当前初始值 | 含义 |
|---|---|---|
| semantic_hazards.enabled | true | 启用洞口机制 |
| semantic_hazards.influence_radius_m | 3.0 | 敌人影响半径，米；范围外洞内倍率为 `1.0` |
| semantic_hazards.regions.区域名.enemy_multiplier | 3.0 | 洞内敌人权重上限倍率（须 ≥ `1.0`） |

四区分别配置，当前初值相同。必须使用正式名称 `red_front_hole`、`blue_front_hole`；拼成 `red_fronthole` 等会报错，避免静默漏算。旧配置中的 `require_line_of_sight` 和 `occluded_multiplier` 会在加载时移除，不再生效。半径必须为有限正数，倍率必须为 ≥ `1.0` 的有限数。旧的自定义 YAML 缺少整个 `semantic_hazards` 段时保持原行为，洞口机制关闭；也可显式配置 `semantic_hazards: {enabled: false}`。

## 显示和输出

回家测试左侧保留候选列表。候选卡片显示经过洞口数量，点击后“经过洞口敌人放大详情”列出实际经过的区域、洞内长度、上限倍率，以及 `3 m` 范围内各敌人的最近边界距离、距离影响、洞内倍率和放大后有效权重。

“显示洞口危险区”控制四区叠加显示，当前预览路线经过的区域加深；地图区域标签显示该区威胁值。

| 输出位置 | 字段 |
|---|---|
| GET /meta | semantic_hazards：与当前通行图相交后的区域几何、色彩、坐标映射说明 |
| GET /state 的 return_home | revision：成功重新规划后递增，防止同一暂停步重新规划后显示旧详情 |
| GET /state 的 return_home.semantic_hazards | enabled、map、threats（四区的聚合威胁与逐敌倍率信息） |
| return_home.candidates[] | `semantic_regions`（经过的洞口明细，无单独 `semantic_cost`） |
| semantic_regions[] | `name`、`length_m`、`entries`、`visits`、`start_inside`、`threat`、`enemy_multiplier`、`amplified_enemies` |
| threats.区域名.enemies[] | `robot_id`、`weight`、`multiplier`、`effective_weight`、`contribution`、`distance_m`、`distance_factor`、`influence` |
| GET /return_home 和页面导出 | 包含上述结果、规划时机器人及参数快照，以及全部候选折线 |

范围外敌人不加入 enemies 列表。新输出不包含 visibility 或 visible_distance_m。开启实时计算时，区域威胁在编辑和 20 Hz 运行步随敌我存活/位置实时重算；关闭实时计算时清除规划结果。

## 语义数据来源与坐标

来源为 RMCS 的 `maps/semantic_map/rmuc2027 (2).lua`，仅提取四个名字对应的实际栅格标签，不执行源 Lua，也不从外包矩形替代区域形状。

源文件为 280×150 像素，声明 0.05 m/格；仿真为相同像素尺寸、0.1 m/格。导入明确选择像素对齐，按仿真坐标重解释为 28×15 m：原点左下，像素行从上向下。元数据保留源分辨率 0.05，并记录运行分辨率 0.1。这不是按源文件 0.05 m 原样导入。

打包文件为 `src/rmcs_sim/rmcs_sim/semantic_hazards.json`，运行时不依赖 RMCS 工程路径。原始语义栅格与当前仿真障碍有差异，因此只在当前 `field.json` 可通行格上应用风险和距离。当前有效格数为红洞 108、蓝洞 108、红前洞 321、蓝前洞 310；保留源图的实际差别，不自动镜像补齐。路线通行由当前仿真地图决定；敌我评分不做遮挡判断。

如更换语义图，在宿主机工程根目录重新导入，并检查叠加位置：

```bash
python3 scripts/import_semantic_hazards.py \
  '/home/tcd/Workspace/alliance/main/RMCS/rmcs_ws/src/rmcs-navigation-deps/rmcs-navigation/maps/semantic_map/rmuc2027 (2).lua' \
  --resolution 0.1
```

`--resolution` 为必填，防止误用源文件中的 0.05。更换语义数据或通行图后重启仿真；修改 YAML 权重在开启实时计算期间会自动生效。
