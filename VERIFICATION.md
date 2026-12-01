# 发布整理与验证边界 — 2026-10-04

## 2026-12-01 源码与开发机默认包核对

- 正式入口 `tools/navigation_entry.sh --check-release` 核验了 10,105 个文件和 4,982 项启动依赖。开发仓本次提交的 36 份源码与测试逐文件匹配默认包快照，另一处改动为默认版本选择文件。
- 开发机上运行楼梯连接、碰撞边界、诊断及轨迹重新接入的 Python 用例，158 项通过。默认包中五组原生 C++ 测试共 76 项通过。
- 发布副本的 Web 启停测试 19 项、发布工具测试 10 项通过。私有 NUC 安装文件经 `inspect` 校验 9,521 个归档条目。

此次核验使用离线测试与归档文件。现场上下楼和导航连续性仍以实机记录为准。

## 2026-11-07 定位连续性同步验证

本次在发布副本运行四份相关定位测试：`test_navigation_estimation.py`、
`test_navigation_continuity.py`、`test_navigation_output.py`、
`test_realtime_navigation_output.py`，共 **143 项通过**。
使用本机 Humble 和已安装的接口类型；测试未创建 ROS 节点或连接 SDK。
这次没有重新编译整套导航，也没有新的实机运动验收。

复现命令（先加载 ROS 2 和相匹配的生成接口环境，在仓库根目录执行）：

```bash
PYTHONDONTWRITEBYTECODE=1 \
PYTHONPATH="$PWD/d1max_nav_ws/src/d1max_localization:${PYTHONPATH:-}" \
python3 -m pytest -q -p no:cacheprovider \
  d1max_nav_ws/src/d1max_localization/test/test_navigation_estimation.py \
  d1max_nav_ws/src/d1max_localization/test/test_navigation_continuity.py \
  d1max_nav_ws/src/d1max_localization/test/test_navigation_output.py \
  d1max_nav_ws/src/d1max_localization/test/test_realtime_navigation_output.py
```

前序同输入对照及默认包验证见
[修复报告](d1max_nav_ws/docs/reports/LOCAL_POSTERIOR_HANDOFF_20261107.md)。
其中 `experiments/` 路径指原开发机上的证据目录，不随本次源码同步发布。
近障碍绕行问题仍为已诊断、待修复，不能用定位单元测试通过代替其现场验证。

## 2026-11-06 同步的实际工作区验证

生产 GridMap 的同输入离线对照复现了两处清除链缺陷：双雷达观测在重复裁剪时丢失，
以及自体回波滤除时丢失已测量的空闲前缀。修复后测试中的占据格在第 3 轮有效穿行
观测后解除，旧版 8 轮仍占据；真实命中、自体端点及不可见区域的反例均保留。
最终工作区完成五个原生包的编译与相关 CTest，默认安装目录的 Python 投影测试
216 项通过。其他参考窗口、楼梯及控制回归的原始范围见下述交接记录。

这次发布同步不等于在发布副本重编完整工程，也不等于实机验证。现场残影未保存
逐束原始数据，不能证明上述可复现缺陷就是该次近身体素的唯一原因；当前已增加轻量
日志供下次现场核对。详细记录见
[导航交接记录](d1max_nav_ws/docs/reports/NAVIGATION_HANDOFF_DECOUPLING_20261105.md)。

## 最新性能与迁移整理

在 `b344f525` 后同步性能整改，并增加新电脑路径模板、只读依赖预检、显式隔离构建计划及部署说明。修复源码构建脚本被排除的发布规则，移除两份上游 `obj` 缓存。未构建生产 install、未封存/部署新 release，默认选择和物理验收保持原值。

先前性能验证的原始摘要和 JUnit 已审阅纳入 [20261004-performance](docs/verification/20261004-performance/)。325 项 native、160 项 tracker、14 组 SDK、2033 项 Python（另 1 地图缺项跳过）分别属于其隔离环境；相关 128 项最终复跑与全量重叠，不累计为新的用例总数。内存与时延是具体 core/缓冲区的同输入测量，不推导为整服务 RSS 或 20 ms 截止。

本次在发布副本重跑通信/参考四份测试 **101 通过**；首次未加载 ROS Python/生成消息 overlay，收集时报缺少 rclpy/interfaces，补齐 Humble 和既有隔离接口 overlay 后通过，没有初始化 ROS 或 SDK。工具 stdlib 测试 **10 通过**，覆盖 dry run 无写入、输出目录隔离、缺依赖不构建、源码复制、清理继承的生产网络设置及不冒充物理验收；其中编译器使用 fake colcon，不代表工具已在全新电脑执行真实整套构建。

迁移文档明确记录外部地图/SDK/依赖、封存路径不可直接搬用、source build 与正式 release 的区别，以及 Isaac Sim 尚未实现。新机完整构建、版本封存、整图及运动仍须另行完成。

发布副本 owner 同输入基准复跑通过，路线/窗口输出与完整 IPC packet 一致。暂存源码语法与有限凭据规则检查通过，无新增 ELF/静态库、录包、点云或超过 10 MiB 的文件；报告为审阅后选择的文本证据，不包含厂商材料。SDK JSON 仅整理一处文件尾空行，不改变原始测量值。第三方许可证保留，默认选择器字节未改。

## 前序主线整改验证

本轮发布当前 BT 导航主线及工程整改，不部署、不连接 SDK、不启动生产服务、不完整回放 bag。默认 release 选择与物理验收状态保持原值。

10-04 开发目录的验证记录已原样纳入 [docs/verification/20261004](docs/verification/20261004/)。这些是同步前对实际源码/隔离构建执行的结果，不冒充发布副本重编或实机验收：

| 范围 | 结果 |
| --- | --- |
| Python 完整回归 | 2017 通过、1 跳过（大型审计地图未安装） |
| 最后启动预算修改的相关合同复跑 | 129 通过，与完整回归部分重叠，不累加 |
| BT 原生 | 233 项、5 组通过 |
| 跟踪器原生 | 152 项、3 组通过；9 个 worker 竞态正反例另重复 100 轮 |
| 安全采集 / 射线解码 / 制动扫掠 | 分别 17 / 49 / 18 项通过 |
| SDK 纯逻辑 | 11 组通过，无 SDK 连接 |

Navigator、新接口、双雷达适配、原生 SCAN、跟踪器及 SDK bridge/mock/checker 已在隔离目录编译；源码抽查哈希与实际 ELF 哈希见 `revision_probe.json`。这不是完整发布 seal，也不证明 20 ms 截止、NUC 性能、实机停止、断网停车或自主跨层成功。

发布副本本次另行检查：129 项会话/组件健康/制动/安全/换轨合同测试通过（使用本机隔离消息与原生依赖、外置地图，无 ROS 初始化或 SDK）；290 个待提交 Python 文件语法检查、23 个 Shell 语法检查通过。16 个记录中的源码/选择器哈希与暂存字节一致；同步校验和 dry run 无待复制差异。

暂存树未发现私钥、常见 Token、AWS key、带凭据 URL 的规则命中或新增二进制、录包、点云、厂商库；这是有限规则检查，不是穷尽式安全审计。最大新增/修改文件为约 336 kB 的 Python JUnit。保留第三方已有 CRLF，空白检查按 `cr-at-eol` 执行；其他行尾空白和文件尾空行已整理。

以下为历史发布整理记录，保留各日期的原验证范围。

# 历史发布整理与验证边界 — 2026-09-26

本次整理对象是 `/home/dndx/d1max-system` 发布副本，起始提交为 `2027b71921b78df216253c25613341e4ebfa8f9e`。整理不重新部署、不启动机器人或实机节点；原导航工作区仅同步整理 `grid_map.cpp` 一行纯空白和三份历史 Markdown 文件尾空行，无行为变更。Git 提交/推送结果不作为机器人功能验收。

## 本次发布整理检查

- 源码同步完成后再次执行 dry run，无待复制差异。
- 按筛选规则保留实验源码、说明和配置，排除外部实验工作空间、运行产物及地图数据；具体缺失范围见 [来源记录](SOURCE_SNAPSHOT.md)。
- 凭据规则扫描的唯一命中为 `test_initial_pose.py:122` 中拒绝带凭据 URL 的测试字面量 `user:password`，已核实为测试输入，不是真实凭据。规则扫描不等于穷尽式安全审计。
- 本次在发布副本重跑可视化、会话和 UI 重载三个测试文件，96 项通过；使用本机 ROS 消息依赖和外置地图，不启动 ROS 节点或 SDK。首次命令遗漏导航根目录的 `PYTHONPATH`，两项导入失败；补齐入口所需路径后全部通过，未修改业务逻辑。
- 本次增量中 365 个 Python 文件通过语法编译检查、13 个 Shell 脚本通过 `bash -n`；未重测全部新增模块或重编全部第三方依赖。
- 暂存差异检查通过；没有新增二进制或超过 10 MiB 的文件。补丁文件按 unified-diff 格式保留空白上下文行，不对该格式执行源码行尾空格检查。

## 同步前的最新开发验证

以下是本次同步所依据的前序开发验证记录，**不是在发布副本重新执行的结果**；没有本次实机验收。

| 范围 | 已记录结果 | 边界 |
| --- | --- | --- |
| RViz 工具 | `d1max_pct_rviz_tools` 编译安装成功，63 项纯 Qt 离线测试通过 | 全局/局部两套布局预设，不证明实机窗口或导航验收 |
| 规划接线 | `d1max_pct_scan` 构建成功 | 构建不代表机器人可执行 |
| 可视化与生命周期 | `test_live_visualization.py`、`test_live_session.py`、`test_live_view_reload.py` 共 96 项通过 | 离线测试，不连接机器人 |

更早的 2026-09-26 开发证据见 [局部规划审计](d1max_nav_ws/docs/reports/LIVE_LOCAL_PLANNING_AUDIT_20260926.md)：包含真实被动录包的离线逐束投影/原生地图复现，以及独立 Zenoh 环境的合成场景回归。文中测试数量、进程与会话状态属于各自日期和阶段，不能与上表相加或解释为本次重测。

审计前半段的“合并点云使用单一原点”描述属于先前输入链；后续 `per_sensor_rays` 已保留双雷达来源、逐点时间和各自原点。旧快照与新逐束链均未解决近身阻塞：最新录包在 149 个有效检查周期中起点均阻塞，末次查询累计 occupied 1 / unknown 1060；这不是独立体素总数，也不是完整在线地图重建。只读 SDK 关节尝试没有 ACK、`samples=0`，不能用于动态自体点删除。

## 当前验收缺口

- 当前预览默认 `LIVE_VISUALIZATION_NO_MOTION`；`per_sensor_rays` 后端明确拒绝准备运动模式。
- 机身高度、碰撞包络、垂向包络及 SDK 速度映射仍未物理验收；双源射线接通不等于完整自由空间或地面支撑证明。
- 原生滚动地图、A*、B 样条已接入；局部路径生成、合成绕障和 PCT 全局路径不能合并为真实定位到运动跟踪闭环通过。
- SCAN 论文 V-C 的虚拟边界层死路恢复，在已核对的公开 `main` / `ros2-community` 及本地导入实现中未找到；不能作为已实现能力或现成开关。
- 本次没有重新执行实机运动、急停、关节遥测或跨楼层行走验收。具体限制见 [KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)。

以下按日期保留历史发布检查，不代表当前源码已全部重测或服务的实时状态。

# 历史提交前检查 — 2026-09-12

本次在 `/home/dndx/d1max-system` 发布副本检查当前源码，没有连接机器人、启动实机节点、改动地图或重启受管服务。
运行工作区仅同步更新浏览器回归脚本的过期文案断言，不改变业务逻辑。

## 本次结果

| 范围 | 检查 | 结果 |
| --- | --- | --- |
| Foxglove | `npm ci --ignore-scripts`、`npm test`、`tsc --noEmit` | 41 项 TypeScript 测试通过，类型检查通过 |
| 本机生命周期 / MC 健康 / PCD 禁用加载 | `python3 -m unittest discover -s tests -p 'test_*.py' -v` | 18 项通过，使用 fake system / 临时目录 |
| Web 后台 | 现有地图 venv 中 `python -m unittest discover -s tests -v` | 29 项通过；没有删除用户地图 |
| Web 状态与箭头 | `node --test scripts/test-pose-estimate.mjs scripts/test-mc-status.mjs scripts/test-localization-status.mjs` | 12 项通过 |
| Web 生产构建 | `npm ci --ignore-scripts`、`npm run build` | 通过；点云分块大于 500 kB 警告保留 |
| Web 页面回归 | 构建后 `npm run test:ui-copy` | 8 类检查通过；390–1920 px；`errors=[]`、`unsafe=[]`，无真实写请求 |
| SDK 纯逻辑 | C++17 / `-UNDEBUG` 编译运行 MC、单向急停、会话、APP 接管测试 | 4 个可执行测试全部通过，不链接厂商 SDK、不连接机器人 |
| 定位纯逻辑 / 消息边界 | `pytest -q -p no:cacheprovider test --ignore=test/test_supervisor.py --ignore=test/test_icp_fusion_bridge.py` | 93 项通过；加载 ROS 消息类型，不创建 ROS 端点 |
| Shell | 排除 planner vendor 后，项目脚本 `bash -n` | 38 个通过 |
| 源码同步 | 校验和 dry run、源/目标重叠拒绝检查 | 无待复制差异；未自动删除发布目录文件 |

浏览器脚本首次运行缺少新副本的 `dist`，构建后发现旧断言仍期待“局部里程计异常”。
现仅将断言限定到实际告警区的“局部里程计已停止”，并检查具体故障原因和初值按钮禁用；最终回归通过。
测试截图和编译产物位于忽略目录或独立 `/tmp`，不进入 Git。

## 上传范围与边界

- 暂存树扫描常见私钥、GitHub Token、AWS Key、带凭据 URL 和配置密钥赋值，没有发现匹配项；这不是穷尽式安全审计。
- 核对 SDK vendor、`manager.local.json`、地图、Web 状态、构建缓存等排除规则；暂无待提交二进制差异、外部符号链接或子模块指针。
- 全部纳入文件均小于 10 MiB；第三方既有源码、论文和许可证保留，不改写原导航仓库历史。
- 新的模块目录/配置索引、安全同步工具、已知问题清单和来源记录已纳入本仓库。
- 本次没有重编全部导航 C++ / 第三方依赖，没有跑会创建 ROS 端点的两组 Python 测试或全链路 smoke，也没有执行新的实机运动/定位/急停验收。
- 先前的 149 项 Python、C++ 构建与合成 50 Hz 测试记录保留在定位模块 `VERIFICATION.md`，不是本次重测结果。轨迹清空、协方差简化与未标定等限制见 [KNOWN_ISSUES.md](docs/KNOWN_ISSUES.md)。

以下为首次提交检查，按日期保留，不代表当前实时状态。

# 历史提交前检查 — 2026-09-10

- Foxglove：30 项 TypeScript 单元测试通过；对应运行工作区源码与本快照逐文件一致。
- PCD 发布器：3 项禁用加载测试通过，禁用时不会读取 PCD 或启动 ROS。
- 地图 Web：3 项归档删除测试通过，测试仅操作自动创建的临时目录；没有清理用户地图。
- 软件急停：独立 C++ 安全状态测试编译及运行通过，使用纯逻辑状态，不连接 SDK 或机器人。
- 本项目 33 个 Shell 脚本通过 `bash -n` 语法检查。
- 待提交内容按规则扫描私钥、GitHub Token、AWS Key、带凭据的 URL、明文密码/密钥赋值，未发现匹配项；这不是穷尽式安全审计。
- 运行数据、厂商 SDK/模型、编译产物和环境不进入 Git；单个纳入文件均小于 10 MiB。
- 当前 Foxglove 布局已独立导出；原工作区、Git 历史、PCD、实时进程未因本次整理而移动、覆盖或停止。

本次未重新编译所有导航/第三方依赖，也未执行新的实机建图、定位、运动或急停操作。导航与环境的历史实测记录以各模块文档为准，不能把源码成功提交视为导航功能验收。
