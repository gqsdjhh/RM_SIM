# 哨兵 intent 策略

## 选择方式

现有队伍策略增加第四项 intent，与均衡推进、稳守反击、集中进攻并列。

1. 在开局或暂停时，将红方或蓝方的队伍策略选择为 intent。
2. 在右侧选择该方 7 号，在“哨兵意图”下拉框选择动作。
3. 点击开始或继续。运行中可以切换哨兵意图。

只允许单方使用 intent。该方 1、3、4 号固定为自动控制，执行均衡推进。另一方保持自己选择的队伍策略。切回其他策略时，该方四台车恢复队伍自动控制。切换队伍策略保留位置、血量、弹量，清除旧路径和运动指令。重置保留队伍策略，哨兵意图恢复默认高地巡航。

## 六种意图

| 名称 | 标识 | 执行方式 |
|---|---|---|
| 进攻前哨站 | attack-outpost | 参考进攻前哨位置，选择可通行且能看到敌方前哨的射击位置，到点持续瞄准 |
| 进攻基地 | attack-base | 前往敌方基地射击位置，到点持续瞄准，基地有保护时等待可受击 |
| 高地巡航 | cruise-at-highland | 在对方前哨附近与双台阶终点附近往返，每点停留 5 秒 |
| 守家巡航 | cruise-at-home | 按己方前哨后方、台阶起点、双台阶起点、高地起点、符点、前哨进攻位置往返巡逻，每点停留 5 秒 |
| 冲家巡航 | cruise-at-them-home | 在敌方双台阶起点、敌方后场、敌方高地起点之间循环，每点停留 5 秒 |
| 补给 | supply | 返回己方补给区，血量至少 350 且弹量至少 80，或到点等待 75 秒后恢复此前意图 |

默认意图为高地巡航。首次巡逻从列表第一个点开始。高地巡航单段导航时限为 20 秒，守家和冲家为 10 秒，超时尝试下一个巡逻点。全部时间使用仿真时间，暂停不计时。进攻意图持续到用户切换。补给条件在途中满足时也会直接恢复此前意图。

巡航与补给时优先跟踪可见目标，没有可见目标时按仿真时间旋转扫描。发射仍使用现有射程、角度、遮挡、弹量和 20% 命中率机制。意图控制不自动改选回防或补给，用户明确选择补给后才执行补给意图。

## RMCS 参考与适配

参考位置为 RMCS 工程的
`rmcs_ws/src/rmcs-navigation-deps/rmcs-navigation/src/lua/`。

| 仿真实现 | 参考文件 |
|---|---|
| 六种意图及巡逻节奏 | intent/attack-outpost.lua、attack-base.lua、cruise-at-highland.lua、cruise-at-home.lua、cruise-at-them-home.lua、supply.lua |
| 到点停留与循环 | intent/patrol.lua |
| 参考坐标 | map/rmuc.lua |

独立 Python 模块为 `src/rmcs_sim/rmcs_sim/sentry_intent.py`。它复用仿真平台的寻路、碰撞和运动执行。参考坐标在黑格或地图外时投影至当前地图最近的通行格。蓝方通过场地中心旋转 180° 得到镜像点。进攻位置额外校验对目标建筑的射程和射线。

当前实现没有三维跨台阶动作、底盘姿态、超级电容或 Lua 调度器。参考工程中进攻前哨的定时结束逻辑，在本平台适配为持续驻留，方便由外部决策明确切换意图。

## ROS 2 分组接口

继续使用 `/rm_sim/control`，不增加独立输入话题。

| 消息 | 新字段 | 含义 |
|---|---|---|
| TeamControl | strategy | 空字符串表示不修改。可为 balanced、guard、rush、intent，只能在开局或暂停时修改 |
| TeamControl | sentry_intent | 空字符串表示不修改。取上表六种标识，可在运行中修改 |
| TeamInfo | strategy | 当前该队策略 |
| TeamInfo | sentry_intent | 该队 7 号正在执行的意图，其他控制模式时为空 |

设置红方 intent 并执行进攻前哨，可在容器终端运行以下命令。

```bash
source scripts/env.sh
ros2 topic pub --once /rm_sim/control rmcs_sim_interfaces/msg/ControlInput \
  "{red: {strategy: intent, sentry_intent: attack-outpost}}"
```

比赛运行中切换红方哨兵到补给。

```bash
ros2 topic pub --once /rm_sim/control rmcs_sim_interfaces/msg/ControlInput \
  "{red: {sentry_intent: supply}}"
```

同一批次不能同时给同一个哨兵下发 sentry_intent 与速度命令。整批先校验策略、意图、车号及数字，再执行更新。若要将 intent 控制权从红方交给蓝方，可在暂停时一条消息将红方 strategy 设置为 balanced、蓝方 strategy 设置为 intent。

启动参数也支持 `red_strategy:=intent` 或 `blue_strategy:=intent`，两方同时为 intent 会被拒绝。

## HTTP 与状态

| 接口 | 内容 |
|---|---|
| POST /action | `{"op":"strategy","team":"R","strategy":"intent"}` |
| POST /action | `{"op":"sentry_intent","id":"R7","intent":"attack-base"}` |
| GET /meta | sentry_intents 提供六种标识及中文名 |
| GET /state | sentry_intents 按 R7、B7 保存选择，decisions 提供当前动作、原因和目标 |
| RobotState.mode | 增加 intent，表示该哨兵执行独立意图 |

HTTP 操作同样可附带 episode 防止旧对局操作。其他机器人不能进入 intent 控制模式。

## 验证

```bash
source scripts/env.sh
(cd src/rmcs_sim && python3 -m unittest discover -s tests -q)
ROS_DOMAIN_ID=194 python3 src/rmcs_sim/tests/grouped_ros_smoke.py
```

新增测试覆盖单方选择、非哨兵均衡推进、六种意图可达性、红蓝镜像、仿真时间停留、补给完成与超时恢复、切换清除旧运动，以及阵亡停机。
