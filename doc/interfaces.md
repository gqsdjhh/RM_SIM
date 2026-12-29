# RM_SIM 输入输出接口

本文依据当前工程的消息定义和实现整理。输入、输出方向均以仿真平台为参照。

## 推荐接入的两个分组

外部控制程序主要使用以下两个话题。旧的 state、events、cmd 话题保留兼容，下面第 1 节起的详细接口可用于调试。

| 分组 | 方向（相对平台） | 话题 | 消息类型 | QoS |
|---|---|---|---|---|
| 比赛信息输出组 | 输出 | /rm_sim/match_info | rmcs_sim_interfaces/msg/MatchInfo | Reliable、Volatile，深度 1，默认 20 Hz |
| 机器人控制输入组 | 输入 | /rm_sim/control | rmcs_sim_interfaces/msg/ControlInput | Best Effort、Volatile，深度 16，建议每车 20 Hz |

哨兵独立意图作为队伍策略 intent，使用方式见 [哨兵 intent 策略](sentry_intent.md)。回家测试策略 `return_home`、候选路线评分输出和操作见 [回家测试](return_home_scoring.md)。完整计分公式与调参说明见 [评分器详细说明](scorer.md)。

### 比赛信息输出组

| 层级 | 字段 | 类型 | 单位与含义 |
|---|---|---|---|
| MatchInfo | episode | uint64 | 对局编号，重置增加 |
| MatchInfo | remaining_s | float64 | 剩余时间，秒 |
| MatchInfo | red / blue | TeamInfo | 红方、蓝方信息 |
| TeamInfo | strategy / sentry_intent | string | 当前队伍策略和活动哨兵意图 |
| TeamInfo | robots | RobotInfo[4] | 固定按 1、3、4、7 排序 |
| TeamInfo | control | uint32 | 累计控制度 |
| TeamInfo | base_hp | uint16 | 基地血量，HP |
| TeamInfo | outpost_hp | uint16 | 本侧物理站位的前哨站血量，HP |
| RobotInfo | id | uint8 | 车号 1、3、4、7 |
| RobotInfo | x / y | float64 | 世界坐标，米 |
| RobotInfo | hp | uint16 | 当前血量，HP |
| RobotInfo | allowance | uint32 | 剩余允许发弹量，发 |

每条消息在同一个仿真锁内采集全部数据。暂停期间持续发布，阵亡车辆保留条目并输出 0 血量。进程重启后局次重新计数。MatchInfo 不含当前运行状态和结算结果，需要这些调试信息时可订阅原有 MatchState。

### 机器人控制输入组

| 层级 | 字段 | 类型 | 单位与含义 |
|---|---|---|---|
| ControlInput | red / blue | TeamControl | 分别控制红蓝两队 |
| TeamControl | strategy | string | 可选队伍策略，空值保留当前策略 |
| TeamControl | sentry_intent | string | 可选哨兵意图，空值保留当前意图 |
| TeamControl | robots | RobotControl[<=4] | 每队 0～4 条控制，可只填写接管的车辆 |
| RobotControl | id | uint8 | 车号 1、3、4、7，同队不得重复 |
| RobotControl | vx / vy | float64 | 世界坐标全向速度，米/秒 |
| RobotControl | yaw | float64 | 云台绝对朝向，弧度 |

整批字段先校验，再依次更新该批机器人指令。非法车号、重复车号、NaN 等无效数字会拒绝整批，避免部分执行。只有 ROS 模式且存活的车辆执行自己的指令，其他车辆保持原控制来源。省略的车辆保持此前有效指令，达到默认 250 ms 超时后停止，不会因空数组立即停车。

速度和云台限幅与原有 cmd 相同。指令覆盖按消息到达顺序执行。若同时向 control 和 cmd 发送同一台车的命令，后到的指令覆盖前一条。可在 control 中同时填写 8 台车。

### 使用示例

先启动服务，在界面将红 7 和蓝 4 切换为 ROS 2 模式。以下命令在容器终端运行。

```bash
cd /workspaces/RM_SIM
source scripts/env.sh

# 一次读取双方完整比赛信息
ros2 topic echo /rm_sim/match_info --once --no-daemon

# 一条消息同时控制红 7 和蓝 4
ros2 topic pub -r 20 /rm_sim/control rmcs_sim_interfaces/msg/ControlInput \
  "{red: {robots: [{id: 7, vx: 1.0, vy: 0.5, yaw: 1.5707963}]}, blue: {robots: [{id: 4, vx: -1.0, vy: 0.0, yaw: 0.0}]}}"
```

只控制红 7 时可以省略 blue，默认蓝队列表为空。主动停车时，为相应机器人发送 vx=0、vy=0，并填写希望保持的 yaw。

Python 中的典型数据访问如下。

```python
msg.red.robots[3].x          # 红方 7 号位置
msg.red.robots[3].allowance  # 红方 7 号允许发弹量
msg.blue.robots[1].hp       # 蓝方 3 号血量
msg.red.control             # 红方控制度
msg.blue.base_hp            # 蓝方基地血量
```

推荐闭环为订阅 match_info、计算各车动作、发布 control。目标点 goal 仍为标记接口，开始和暂停仍使用 match_cmd。

### 分组接口联调

以下脚本自行创建不带网页的测试节点，会在测试进程内部重置比赛。使用独立 ROS 域运行。

```bash
source scripts/env.sh
ROS_DOMAIN_ID=194 python3 src/rmcs_sim/tests/grouped_ros_smoke.py
```


## 1. 接口总览

节点默认全名为 `/rm_sim/arena`。消息包为 `rmcs_sim_interfaces`。

| 方向 | ROS 2 话题 | 消息 | 默认频率与 QoS | 用途 |
|---|---|---|---|---|
| 输入 | `/rm_sim/cmd` | `RobotCommand` | 建议每车 20 Hz，Best Effort，深度 16 | 全向速度与云台绝对朝向 |
| 输入 | `/rm_sim/goal` | `GoalPoint` | 按需，Reliable，深度 10 | 目标点标记，预留导航接入 |
| 输入 | `/rm_sim/match_cmd` | `MatchCommand` | 按需，Reliable，深度 10 | 开始、暂停、单步、重置 |
| 输出 | `/rm_sim/state` | `MatchState` | 默认 20 Hz，Reliable，深度 5 | 全部机器人及比赛状态 |
| 输出 | `/rm_sim/events` | `SimEvent` | 按事件，Reliable，深度 100 | 命中、阵亡、占领、补给等事件 |

发布和订阅默认采用 Volatile 持久性。事件订阅者晚接入时不会自动获得完整历史。

容器默认设置 `ROS_DOMAIN_ID=183` 和 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。同机接入程序应使用相同域号。域号可由宿主机环境变量 `RM_SIM_DOMAIN_ID` 配置。

## 2. 编号、单位与时间

| 项目 | 约定 |
|---|---|
| 坐标系 | `rm_field`，28 m × 15 m |
| 原点 | 场地左下角 |
| 正方向 | +X 向右，+Y 向上 |
| 速度 | 世界坐标系中的 m/s，与云台方向独立 |
| ROS 和 HTTP 的 yaw | 弧度，0 指向 +X，逆时针为正，内部归一化至约 [-π, π] |
| 网页角度输入 | 度，页面负责转换为弧度 |
| 红方机器人 | `R1`、`R3`、`R4`、`R7` |
| 蓝方机器人 | `B1`、`B3`、`B4`、`B7` |
| 角色 | 1 重装，3/4 步兵，7 哨兵 |
| 仿真步长 | 默认 50 ms，可通过启动配置指定 |
| 时间标识 | `episode` 为局次，`tick` 为仿真步号 |
| 消息时间戳 | `header.stamp` 为节点时钟的发布时间 |
| 暂停 | 不推进 tick，仍按定时器发布状态 |

切换队伍显示面板不改变世界坐标系。当前没有发布 `/clock` 或 `/tf`。

## 3. 机器人控制输入

### 3.1 RobotCommand

话题为 `/rm_sim/cmd`。

| 字段 | 类型 | 单位 | 含义 |
|---|---|---|---|
| robot_id | string | — | 机器人编号 |
| vx | float64 | m/s | 沿 +X 的期望速度 |
| vy | float64 | m/s | 沿 +Y 的期望速度 |
| yaw | float64 | rad | 云台期望绝对朝向 |

| 条件或限制 | 当前行为 |
|---|---|
| 控制模式 | 机器人必须处于 `ros` |
| 存活状态 | 存活且比赛尚未结束时接受 |
| 默认控制权 | 八台车默认均为 `ai`，需通过网页切换或指定 `ros_robots` |
| 速度限幅 | 默认将速度向量模长限制在 3 m/s，保持方向 |
| 云台限速 | 默认 360°/s，沿最短角度方向接近期望值 |
| 指令覆盖 | 同一机器人的新指令覆盖旧指令 |
| 指令有效期 | 默认 250 ms，按仿真时间和本机单调时钟分别检查，任一超时即停止底盘 |
| 超时后的云台 | 保持已达到的朝向 |
| 暂停、编辑 | 清除此前的运动指令 |
| 暂停期间输入 | 可用于随后单步，仍受有效期限制 |
| 动作反馈 | 通过下一帧状态判断，当前没有独立指令应答 |
| 发弹 | 平台自动判断射击条件，当前没有独立 ROS 开火指令 |

4 倍速时，250 ms 仿真有效期约相当于 62.5 ms 墙钟时间。首次联调建议使用 1 倍速。

在容器终端加载环境后，持续发送红 7 指令。

```bash
cd /workspaces/RM_SIM
source scripts/env.sh
ros2 topic pub -r 20 /rm_sim/cmd rmcs_sim_interfaces/msg/RobotCommand \
  "{robot_id: R7, vx: 1.0, vy: 0.5, yaw: 1.5707963}"
```

发送前将红 7 切换到网页中的「ROS 2」模式。上例使其向右上方移动，云台指向 +Y。

### 3.2 GoalPoint

话题为 `/rm_sim/goal`。

| 字段 | 类型 | 单位 | 含义 |
|---|---|---|---|
| robot_id | string | — | 机器人编号 |
| x | float64 | m | 目标 X |
| y | float64 | m | 目标 Y |

目标必须位于可通行区域。当前只保存目标标记并产生事件，尚未执行外部目标导航。内置 AI 的目的地由决策模块管理。后续导航程序可订阅此话题并计算 `RobotCommand`。

```bash
ros2 topic pub --once /rm_sim/goal rmcs_sim_interfaces/msg/GoalPoint \
  "{robot_id: R7, x: 11.1, y: 7.5}"
```

## 4. 比赛控制输入

话题为 `/rm_sim/match_cmd`，消息为 `MatchCommand`。

| 字段 | 类型 | 含义 |
|---|---|---|
| action | string | play、pause、step、reset |
| scenario | string | 重置场景，空字符串表示保留当前场景 |

| action | 行为 |
|---|---|
| play | 开始或继续推进 |
| pause | 暂停并清除运动指令 |
| step | 暂停时推进一个仿真步，默认 50 ms |
| reset | 新对局，清空本局编辑、命令与状态，随后暂停 |

当前唯一预设场景为 `start`。重置保留双方策略，机器人控制模式恢复为启动时配置，除 `ros_robots` 名单外默认使用 AI。

```bash
ros2 topic pub --once /rm_sim/match_cmd rmcs_sim_interfaces/msg/MatchCommand "{action: play}"
ros2 topic pub --once /rm_sim/match_cmd rmcs_sim_interfaces/msg/MatchCommand "{action: pause}"
ros2 topic pub --once /rm_sim/match_cmd rmcs_sim_interfaces/msg/MatchCommand "{action: step}"
ros2 topic pub --once /rm_sim/match_cmd rmcs_sim_interfaces/msg/MatchCommand \
  "{action: reset, scenario: start}"
```

## 5. 比赛状态输出

### 5.1 MatchState

话题为 `/rm_sim/state`。

| 字段 | 类型 | 单位 | 含义 |
|---|---|---|---|
| header | std_msgs/Header | — | 发布时间和 frame_id |
| episode | uint64 | 局次 | 每次重置增加，进程重启后重新计数 |
| tick | uint32 | 步 | 当前仿真步号 |
| running | bool | — | 是否推进比赛 |
| remaining_s | float64 | s | 比赛剩余时间 |
| red_control / blue_control | uint32 | 点 | 双方累计控制度 |
| red_base_hp / blue_base_hp | uint16 | HP | 双方基地血量 |
| red_outpost_hp / blue_outpost_hp | uint16 | HP | 红侧、蓝侧物理站位上的前哨站血量 |
| red_sentry_allowance / blue_sentry_allowance | uint32 | 发 | 双方 7 号剩余允许发弹量 |
| red_damage / blue_damage | uint32 | HP | 本局累计有效扣血伤害，超出剩余血量的部分不计入 |
| result | string | — | 未结束时为空，结束后为胜负与原因 |
| robots | RobotState[] | — | 8 台机器人的状态 |
| positions | PositionState[] | — | 4 处阵地的状态 |

前哨站重建易主后，血量字段仍按地理站位命名。实际归属需查看 `positions[].owner`。

```bash
ros2 topic echo /rm_sim/state --once --no-daemon
```

### 5.2 RobotState

`MatchState.robots` 数组元素。

| 字段 | 类型 | 单位 | 含义 |
|---|---|---|---|
| robot_id | string | — | 机器人编号 |
| x / y | float64 | m | 实际位置 |
| vx / vy | float64 | m/s | 碰撞处理后的实际速度 |
| yaw | float64 | rad | 实际云台朝向 |
| hp | uint16 | HP | 当前血量 |
| max_hp | uint16 | HP | 血量上限 |
| allowance | uint32 | 发 | 剩余允许发弹量 |
| alive | bool | — | 是否存活 |
| mode | string | — | ai、static、manual、ros |
| target_id | string | — | 当前射击候选，可为机器人或建筑，没有目标时为空 |
| shots | uint32 | 发 | 本局累计发射数 |
| hits | uint32 | 次 | 本局累计命中数 |

按 `robot_id` 查找机器人，避免依赖数组顺序。

### 5.3 PositionState

`MatchState.positions` 数组元素。

| 字段 | 类型 | 范围 | 含义 |
|---|---|---|---|
| site_id | string | R_base、B_base、R_outpost、B_outpost | 物理阵地标识 |
| owner | string | R / B | 完全控制归属方 |
| controller | string | R / B | 当前控制方，可为临时控制 |
| progress | float32 | 0～1 | 相对归属方的敌方占领进度 |
| contested | bool | — | 双方激活同一阵地，进度暂停 |
| hp | uint16 | HP | 对应建筑血量 |
| shield | bool | — | 是否受保护，主要用于基地免伤 |

`progress` 是单个阵地的进度，双方 `control` 字段是整场累计控制度。前哨站增益点和中央高地共同关联到前哨阵地，不额外生成 PositionState。图 [8] 的纯高地跨越区域不参与占领。

### 5.4 SimEvent

话题为 `/rm_sim/events`。

| 字段 | 类型 | 含义 |
|---|---|---|
| episode | uint64 | 所属对局 |
| tick | uint32 | 事件发生时的仿真步号 |
| seq | uint64 | 当前进程内递增的事件序号 |
| kind | string | 事件类型 |
| text | string | 人类可读的事件说明 |

类型包括 system、edit、move、hit、miss、down、zone、supply、decision。射手、目标等细节目前在 text 中，未拆为独立字段。事件话题不提供完整历史回放。

## 6. HTTP 与 JSON 接口

服务监听本机回环地址。首选端口默认 8765，占用时尝试后续空闲端口，绑定成功后在日志中打印实际地址。本机 VS Code 转发端口可与监听端口不同。

| 方向 | 方法与路径 | 内容 |
|---|---|---|
| 输出 | GET / | 网页控制台 HTML |
| 输出 | GET /meta | grid、cfg、sites、ros、strategies |
| 输出 | GET /state | 比赛快照，return_home 含候选评分和显示折线 |
| 输出 | GET /return_home | 回家测试完整结果，含全部候选折线 |
| 输入 | POST /action | JSON 控制请求 |

### 6.1 地图与状态数据

| 接口字段 | 含义 |
|---|---|
| meta.grid | 150 行 × 280 列，点号为通行格，其他字符不可通行，分辨率 0.1 m |
| meta.cfg | 当前仿真配置 |
| meta.sites | 红蓝区域几何，含中心、polygon 等 |
| meta.ros | 当前控制台是否由 ROS 节点托管 |
| meta.semantic_hazards | 四个洞口区域几何及像素到仿真的映射说明，见 [语义洞口风险](semantic_hazards.md) |
| meta.strategies | 策略标识到中文名称的映射 |
| state.robots | 按 robot_id 索引的完整内部机器人状态 |
| state.positions | 按 site_id 索引的阵地状态 |
| state.control / state.damage | R、B 两队控制度和有效伤害 |
| state.return_home / return_home_enabled | 回家测试结果（含洞口区域威胁与候选 semantic_regions；未规划为 null）与实时计算开关状态 |
| state.strategies | 双方策略标识 |
| state.decisions | 按车号索引的 AI action、reason、goal、zone |
| state.goals | 外部目标点标记 |
| state.logs | 最近至多 90 条事件 |
| state.tracers | 当前显示的射击连线 |
| state.speed / scenario / seed | 倍速、场景和随机种子 |

快照还包含 episode、tick、running、remaining_s、result。内部 JSON 可比 ROS 消息多出调试字段，ROS 接入应以消息定义为准。

### 6.2 POST /action

请求头使用 `Content-Type: application/json`。可以附带 `episode`，局次不匹配时拒绝执行。未提供 episode 时按当前对局处理。

| op | 其他字段 | 用途 |
|---|---|---|
| home_enable / home_disable | 无 | 开启或关闭回家实时计算（关闭会清空显示并停止哨兵） |
| home_preview | id: 候选整数编号 | 预览一条回家候选，不改变执行路线 |
| edit | id、fields | 编辑一台机器人 |
| drive | id、vx、vy、yaw | manual 模式的手动运动输入 |
| goal | id、x、y | 外部目标标记 |
| sentry_intent | id、intent | 设置该方哨兵意图，要求该方策略为 intent |
| strategy | team、strategy | 暂停或开局时修改队伍策略 |
| speed | value | 1、2、4 倍速 |
| play / pause / step | 无 | 比赛推进控制 |
| reset | 可选 scenario、seed | 重置比赛 |

edit.fields 只提交需要修改的字段。

| 字段 | 单位或值 | 约束 |
|---|---|---|
| x / y | m | 可通行位置 |
| hp | HP | 0～max_hp 的整数，0 表示阵亡 |
| allowance | 发 | 0～99999 的整数 |
| yaw | rad | 云台绝对朝向 |
| mode | ai / static / manual / ros / intent / return_home | 控制来源 |
| auto | bool | 自动射击，重装当前不支持发射 |

策略标识包括 balanced（均衡推进）、rush（集中进攻）、guard（稳守反击）、intent（单方哨兵意图）、return_home（单方哨兵回家测试）。team 使用 R 或 B。结束的比赛需先重置才能编辑机器人或修改策略。

编辑会清除该车旧运动指令。正常成功返回 HTTP 200 和 `{"ok": true}`。参数错误通常返回 HTTP 400 和 `{"error":"说明"}`，来源校验失败返回 HTTP 403。

下面在容器终端读取实际端口，将红 7 切换为外部 ROS 控制。

```bash
sim_port="$(cat "$HOME/.cache/rm_sim/port")"
curl -H 'Content-Type: application/json' \
  -d '{"op":"edit","id":"R7","fields":{"mode":"ros"}}' \
  "http://127.0.0.1:$sim_port/action"
```

## 7. 启动参数

这些参数在节点启动时读取。修改已运行节点的参数不会自动重建比赛或切换控制权。

| 参数 | 类型 | 默认 | 用途 |
|---|---|---|---|
| scenario | string | start | 初始场景 |
| seed | int | 2027 | 初始随机种子 |
| port | int | 8765 | HTTP 首选监听端口 |
| web | bool | true | 是否启动网页服务 |
| autoplay | bool | false | 启动后是否立即推进比赛 |
| config_path | string | 空 | 完整仿真配置 JSON 的路径，空值使用包内配置 |
| ros_robots | string | 空 | 逗号分隔的 ROS 接管车号，其他车默认 AI |
| red_strategy | string | balanced | 红方内置策略 |
| blue_strategy | string | guard | 蓝方内置策略 |
| return_home_config | string | 空 | 回家评分 YAML 路径，空值使用工程配置或包内副本 |

在尚无仿真节点的容器终端中，可按下列方式直接启动。

```bash
source scripts/env.sh
ros2 launch rmcs_sim arena.launch.py ros_robots:=R7,B7 seed:=42
```

正常日常启动可使用工程根目录的 `./start.sh`。

## 8. 外部控制接入顺序

1. 启动仿真，加载 ROS 环境并确认域号一致。
2. 在网页切换待测机器人至 ROS 2 模式，或通过 ros_robots 指定。
3. 订阅 /rm_sim/state，按 robot_id 取出需要的机器人状态。
4. 计算 vx、vy、yaw，并以稳定频率发布 /rm_sim/cmd。
5. 开始比赛，通过后续帧的实际位置和速度判断执行结果。
6. 发生重置时根据 episode 清理控制程序自己的历史状态。

改血量、改弹量和切换单车控制模式通过网页或 HTTP 接口完成。队伍策略和哨兵意图可通过 /rm_sim/control 分组字段设置；回家测试可通过 /rm_sim/match_cmd 的 home_enable、home_disable 和 play 等动作控制。模型控制程序尚未接入工程。

## 9. 实现位置

| 文件 | 内容 |
|---|---|
| ../src/rmcs_sim_interfaces/msg/ | ROS 消息定义 |
| ../src/rmcs_sim/rmcs_sim/node.py | 话题发布订阅和参数 |
| ../src/rmcs_sim/rmcs_sim/engine.py | 动作校验和状态 |
| ../src/rmcs_sim/rmcs_sim/console.py | HTTP 路由和操作分发 |
| ../src/rmcs_sim/launch/arena.launch.py | Launch 参数 |
| ../src/rmcs_sim/rmcs_sim/config.json | 速度、射频和超时等默认值 |
