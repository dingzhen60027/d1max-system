# SCAN 碰撞事件分流与碰撞余量恢复

日期：2026-11-08。范围：当前唯一默认包；不启动导航、不重连 SDK、不恢复旧目标、不发送运动指令。

## 已确认的问题

实际会话 `f7c1ded74dc54bf082fb8c02caaf0364`，内部会话 `c3f567bbad634faea702b9c2c8c32f9f`。
冻结的默认包 SHA256：`5274a30a93f9dfdc9ec8411ecb8a5e3fee6672d7fd1395b2034b489c4ee74a04`。

冻结日志 `experiments/early_avoidance_20261108/baseline/session/scan.log` 第 1225 行：
轨迹 77 在离采集机身位置 3.981 m 的轨迹查询位置被判占据，而同次机身位置查询 `collision=0`。
随后 FSM 强制请求侧向恢复，选择约 0.78 m 远的局部目标。
3.981 m 是轨迹查询位置到机身的距离，不是原始障碍回波到机身的精确距离。

根因是 `execFSMOwnerCallback()` 将 `blocked entry OR committed curve collision`
共用 `force_visible_side_target_=true`。下游 `getLocalTarget()` 无条件否决已选出的正常前方参考目标，
转入短距离侧向选点。事件检查了任务身份，却没有证据证明“前方碰撞”等于“起点受阻”。

## 本轮实际改动

1. 当前曲线碰撞仍立即请求原生 SCAN 重规划，但不强制选择侧向目标，保留正常前方参考。
2. 只有匹配的起步受阻事件才强制侧向恢复；正常目标确实不可用时，已有侧向回退仍保留。
3. 沿用原来的单 worker、重复事件合并、任务身份、候选退役和失败恢复分类。
   普通轨迹碰撞使用既有 `failed_current_validation`，不增加下游必须认识的新状态。
4. 恢复取消前的每侧余量：平地 0.05 m、楼梯 0.025 m。名义刚体仍为 0.93 × 0.30 × 0.50 m；
   平地查询包络 1.03 × 0.40 × 0.50 m，楼梯查询包络 0.98 × 0.35 × 0.50 m。

控制器、SDK、规划频率、地图积分、未知体素策略、自体滤除、楼梯接触模型和碰撞裁决未修改。
没有清除障碍物，也没有新增下游运动碰撞门控。

绕行连接距离及平面参考线重整的试验草稿保存在
`experiments/early_avoidance_20261108/deferred_planar_reference.patch`，未进入本轮生产代码或默认包。
`planner_manager.cpp` 与 `collision_reference.hpp` 均恢复为冻结默认包的相同字节。

## 验证与边界

- 同一个测试程序编译修改前后的真实 FSM 事件入口、`getLocalTarget()` 和原生 GridMap；只替代消息投递与资源获取。
  74 项检查：修改前 4 项失败，修改后 0 项失败。
- 同输入 4 m 参考案例：旧代码 `force_side=1`、侧向目标距离 0.790569 m；修复后 `force_side=0`、正常目标距离 4.0 m。
- 覆盖同轨迹重复碰撞不反复取消 worker、正常参考版本推进、旧任务事件隔离、取消后不复活、
  真实起步受阻仍侧向恢复、资源等待不丢事件、障碍消失恢复同一路线、楼梯支撑延迟到达。
- 配置和会话准备：92 项通过，包括实际跨层地图产物的离线会话生成，无跳过。
- 楼梯余量原生回归：4 项通过，包括上下行 A* 与 B 样条、真实墙体/高台阶/顶部障碍拒绝、
  平地包络不被楼梯范围覆盖、转角扫掠仍判碰撞。
- 相关原生回归 21 组中 20 组通过。`test_measured_start_rolling` 的同一用例存在 4 条旧断言失败：
  未标定的响应模型中，±8 cm 横向偏差未收敛到目标阈值。用相同现行测试输入编译冻结默认头文件，
  复现相同断言及全部 7 组运动输出；无新增失败。不能将其报告为全套测试通过。

以上是软件事件与组件回归，不是现场避障验收，也不是完整 rosbag 重放。
本次碰撞事件未保存完整原始回波，不能断言所有实际碰撞均由该分支或余量取消单独造成。
恢复历史余量不等于完成机身/轮腿物理标定。

## 复现

在 `/home/dndx/d1max_nav_ws` 执行：

```bash
python3 experiments/early_avoidance_20261108/build.py --full
cmake --build experiments/early_avoidance_20261108/build --target test_stair_clearance -j2
experiments/early_avoidance_20261108/build/test_stair_clearance --gtest_output=xml:/home/dndx/d1max_nav_ws/experiments/early_avoidance_20261108/stair_clearance.xml
python3 experiments/early_avoidance_20261108/verify_regression.py
```

`verify_regression.py` 对已保存的同输入前后结果、配置测试和已知旧失败执行严格对照，
部署后的旧版证据保存在 `before_fsm/`，不能拿更新后的默认源码重新冒充“修改前”。
构建、测试命令与返回值记录于 `commands.json`；定向结果位于 `before_fsm/result.log`、
`build/blocked_entry_target_no_ros/result.log`；完整分组结果位于 `regression.xml`。

部署只更新已审查文件及 `scan_planner_node`，沿用既有默认入口和 Web 选择器。
精确安装清单、原文件备份、默认包哈希及 SDK 进程身份由同目录的
`install_plan.json`、`before/`、`verification.json` 保存；不会自动重启或恢复运动授权。

## 2026-11-13：前方重规划与当前停车解耦

### 实机证据

基线默认包：`bce8467cb2d9de9e4fd94c8ee36147c60b94ff070ea7e9d2f54013a4eaeb3cb4`。
外部会话：`211d8d28d1294b14b8bc7ea911692331`；内部会话：`7fef403138d64662a62d74adba257972`。

- 本次日志共有 62 次当前曲线占据通知，涉及 53 条曲线。57 次能对应到碰撞见证，
  其中 39 次碰撞查询中心距机身超过 1 m。该距离不是原始障碍到机身的净距。
- 曲线 136：11:17:05.944，碰撞查询中心距机身 2.3745 m，同次实际机身查询 `collision=0`；
  11:17:05.965953 SDK 已收到零速，之后继续、再次归零。
- 直接原因：原生检查把整条剩余曲线压成一个布尔值。远端碰撞也发布 `valid=false`，
  跟踪器立即停，而不是保留已完成检查的当前连续可行段。11 月 8 日只分开了重规划目标选择，
  没有解决这一执行语义。
- 同一批日志也存在真实的当前/转向扫掠碰撞、局部曲线耗尽、求解超时，以及 6 次独立机身源时间
  到期的短零速。不能将所有停顿都归因于本次修改对象，也不能在没有原始回波的情况下断言全是自体。

### 实现合同

| SCAN 当前结论 | 规划行为 | 跟踪行为 |
|---|---|---|
| 全部剩余段清楚 | 原周期与事件重规划 | 原控制律不变 |
| 前方占据，但实际接入、倒退余量与连续前缀已完整检查 | 立即请求同一路线的新候选，重复事件合并 | 继续前缀，必要时按原速度/加速度/jerk 整形减速 |
| 当前机身、接入转身或倒退余量碰撞 | 保留任务并重试局部求解 | 停止当前不可行运动 |
| 新候选失败、迟到或未提交 | 不覆盖当前轨迹 | 已提交可行段继续；耗尽后等待，不冒充到达终点 |
| 新候选完整检查并提交 | 原提交交换协议 | 换轨保留限速器历史，不重新零速起步 |

使用原 `TrajectoryValidation` 消息字段表达有限前缀：
`valid=true, remaining_curve=true, whole_curve=false, reason=occupied_ahead_replanning`，
`checked_to_time` 是最后完整通过的扫掠段末端，不是第一个碰撞点。
不改 ROS 消息布局，不将预算耗尽、未知或不完整检查转为可行结论；候选仍须整段通过。

SCAN 的同一次原生检查同时产生范围和重规划事件。下游不新增地图查询，也不恢复地图证明到期门控。
控制器消费范围并负责平滑减速；Native 仅拦截“已排队速度尚未看到新缩短范围”的竞态，
不再次审批已经消费该范围的正常减速。水平弧长表在候选进入锁前一次构建，发送端只作有界查表。
前缀末端保留任务并触发一次实测起点重规划；新完整结论或新曲线解除前缀，不重置控制历史。

未改变平地/楼梯的几何、膨胀、地图、自体滤除、规划频率、SDK 速度映射和源时间期限。
急停、取消、失权与真实输入故障仍保留。没有启动服务、恢复目标或发送运动命令。

### 验证与复现

实验根目录：`experiments/executable_prefix_20261113/`。
使用生产 GridMap、ExecutionValidator、LocalFollower 和跟踪核心；隔离采集时钟及命令投递。
有限段到端点案例由上一拍控制输出驱动下一拍机身状态，不是用 rosbag 既定运动冒充闭环成功。
前进控制覆盖平地及上下楼支撑模型，逐周期检查速度变化、加速度变化、SDK 幅度的一二阶变化
和不越过可行段末端。近身碰撞、接入转身、未知、预算未完成、缩边时的旧排队指令、
迟到结果和取消作为反例保留。已完成占据裁决后诊断跨截止时间的修复做了代码复核；
没有用不确定的 sleep 测试冒充该竞态已被动态覆盖。

同输入原生对照（同一障碍体素、机身状态、曲线与跟踪器，仅切换冻结基线/修复头文件）：

| 输出 | 冻结基线 | 修复后 |
|---|---:|---:|
| 当拍前进指令，m/s | 0 | 0.035 |
| `hold` | 1 | 0 |
| SCAN 结论 | `occupied` | `occupied_ahead_replanning` |
| 可执行曲线末端/完整曲线时长，s | 无有效范围 / 4 | 2.94 / 4 |

0.035 m/s 是这组测试处于起步阶段的指令值，不是实机测得速度；关键差异为同一次前方占据
不再将正在执行的指令清零。另有控制驱动的持续运行案例验证接近可行段末端时的减速和换轨。

全量回归同时发现一条旧断言仍要求 `.75 m` 前方占据立即使整条曲线无效。
`RawSupportHeightNoiseIsNotAnotherNativeCollisionClassifier` 已按新合同改为检查有限可行段及重规划事件，
并增加 `.20 m` 近身占据仍然停止的断言；不是跳过失败，也没有删除真实障碍检查。
第一轮原始结果保存在 `native_first_*`，最终结果使用完整重跑的 `native_regression.xml`。

最终原生回归：跟踪器 12/12 组通过；SCAN 27/28 组通过，其中本轮新增原生链路 12/12 例通过。
唯一未通过组仍是 `test_measured_start_rolling`：同一未标定运动响应模型的 4 条旧断言，
与冻结基线逐字一致；没有新增失败，不能写成“全套回归全部通过”。

另用冻结实机会话 `tracker.yaml` 的真实控制参数补验 8/8：20 Hz，前进上限 0.3 m/s，
加速度 0.35 m/s²、jerk 0.7 m/s³，SDK 前进幅度上限 0.50，沿用实际转向参数。
此组仍是理想命令驱动的 TrackerCore 仿真，不是完整传感器/执行器或实机标定。

| 补验 | 命令驱动结果 |
|---|---|
| 平地有限段末端 0.7 m | 停在 0.699984 m；最大加速度 0.314909 m/s²，jerk 0.7 m/s³ |
| 安全新轨迹接替 | 保持 0.25 m/s，换轨当拍速度及加速度差为 0 |
| 上下楼支撑坡度 ±0.3，末端 0.8 m | 停在 0.799840 m；最大加速度 0.334389 m/s²，jerk 0.670478 m/s³ |
| 带轻微转向的减速/恢复 | 满足配置的指令变化边界，恢复至 0.249975 m/s |

最后一项存在 11.893313 µm 的离散积分端点偏差，仅该派生数值试验明确使用 0.1 mm 积分容差。
生产参数与源码没有因此调整；严格断言原始失败保存在 `session_profile/strict_long_curve_probe/`。
不能把离线数值边界当成物理停止精度或“绝对零越界”保证。
补验汇总、参数差异和输入哈希见 `session_profile/summary.json`。

突发近障碍边界另行检查：前进 0.3 m/s 时可行段突然缩为 1/2/3 cm，生产跟踪核心首拍分别
降至约 0.0592/0.0837/0.1025 m/s，明确记录平滑约束 override，而不是为保留 jerk 历史继续旧速度。
实际配置 20 Hz 的理想命令响应均在范围内停稳；50 Hz 也未越界；额外 10 Hz 扰动中，3 cm 案例
存在约 0.231 mm 的离散积分越界，作为边界保留，不修改生产参数或宣称所有频率均已通过。
当前机身/接入已占据仍使用原立即停止分支。此补验不包含物理制动惯性及通信延迟，
“可执行几何前缀”不等于已经完成实机紧急刹停能力验收。

```bash
python3 experiments/executable_prefix_20261113/build.py build --component tracker
python3 experiments/executable_prefix_20261113/build.py test --component tracker
python3 experiments/executable_prefix_20261113/build.py build --component native
python3 experiments/executable_prefix_20261113/build.py test --component native
python3 experiments/executable_prefix_20261113/baseline_prefix.py
python3 experiments/executable_prefix_20261113/baseline_compare.py
python3 experiments/executable_prefix_20261113/verify_frozen_session_profile.py
python3 experiments/executable_prefix_20261113/run_near_prefix_readonly_probe.py
```

最终结果及部署身份见同目录 `*_build_identity.json`、`*_regression.xml`、
`native/baseline_prefix/result.xml` 和默认包同步验证记录。
冻结基线保存在 `baseline/`，后续复现旧代码应使用该快照，不能使用已经更新的默认包冒充旧版本。
