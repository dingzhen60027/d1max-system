# 源码快照记录

## 2026-12-01 开发机源码同步

导航源提交为 `3497342`。本次将楼梯连接与碰撞边界、SCAN 滚动参考与恢复、Web 及 SDK 桥接源码同步到发布仓，同时补齐 Web 调用的 Qt 遥控器。三处开发目录及同步命令见[发布工具说明](tools/README.md)。

开发机默认包清单 SHA-256 为 `7031182c239b3d33e4047a90d94adb382fd457c8e11569bdfb143b1e5ffcccbd`。NUC 部署工具保存在 `deploy/intel-nuc` 分支，含现场地图与厂商 SDK 的安装文件单独交付。离线核验结果见[验证记录](VERIFICATION.md)。

## 定位连续性修复同步：2026-11-07

从实际工作区同步定位后验接续修复、四份相关测试、修复报告和默认版本选择器，
继续使用本仓库 `main`。应用工作区与已有发布副本没有待复制的源码差异。
覆盖前副本备份于 `/tmp/d1max-source-backup-DIJWtuKd`；运行工作区和 README 视频保持原样。

当前本机默认包清单为
`d6d83a62846b2c7385f9fbacdcb68069e94a2768471505b7b1cac357f305946e`。
该包已在前序修复中更新；本次只同步 Git 源码，不重新部署、启动服务或操作机器人。
修复范围与边界见 [定位后验接续报告](d1max_nav_ws/docs/reports/LOCAL_POSTERIOR_HANDOFF_20261107.md)。
11 月 7 日晚近障碍时的转向接入、绕行和起点占据问题仍待修复，见 [当前待办](docs/KNOWN_ISSUES.md)。

沿用 `--skip-experiments`，不发布本机封存包、原始日志、地图、录包或厂商 SDK。
已有实测地图裁剪 fixture 保留在本地，并补齐与既有发布约定一致的精确排除规则。

## 导航主线与动态障碍清除同步：2026-11-06

本次从实际导航工作区与应用工作区同步当前源码、配置和测试到本发布仓库的 `main`。
发布目录同步前已有的未提交内容先作为独立提交保存；覆盖前的文件另备份于
`/tmp/d1max-source-backup-NKx2CD0X`。同步不删除发布目录中源端不存在的文件。

本机当前默认包清单为
`5268861d5f8cc148ba1af6f2b8d9ce11145a3a5630affb6afd519c84e50a9cec`。
该标识只记录原机器已核验的安装版本；Git 不包含该封存包、地图、录包和厂商 SDK，
其他电脑需要获取相应数据、成套编译并重新组装版本，不能将该哈希视为已部署。
同步覆盖定位、行为树、PCT、SCAN、跟踪、SDK 接入与 Web；本轮最新动态障碍清除
修复及验证边界见 [导航交接记录](d1max_nav_ws/docs/reports/NAVIGATION_HANDOFF_DECOUPLING_20261105.md)。
现场人离开后的具体残影因缺少原始射线仍需实测复核。

## Web 启停修复同步：2026-10-09

同步实际应用与导航主线现有源码，仍使用本仓库 `main` 和唯一默认入口。
本轮 Web 移除固定楼层、用途、内部版本及冗长启动说明；修复状态读取与操作竞态、
SDK 已断开仍误显示连接中、静态 HTML 缓存继续引用旧页面的问题。
导航启动锁在安全取得排他锁后原位修正权限；Web 等待真实启动回执再打开 RViz，
明确未创建运行组件的失败可在进程组清理后重新启动，不将物理停稳标记为已验收。

实际默认包已同步并封存，清单 SHA256 为
`bd47974471d202174e6f7fc0db91a3379d739a149d92c734597c71a8f4a3a5cb`。
实际 selector 与 Web activation 绑定该同一清单；本仓库仅保存源码和 selector，
不包含本机封存包、地图、录包或私有 activation，不能由 Git 同步推定新机已部署。
仅 Web 服务重新启动，机器人已断开；未启动导航、重连 SDK、发送初值、目标或运动。
136 项后端/静态站点回归、30 项启动器回归和 52 项前端回归通过；
这些验证不等于实际 RViz、定位或机器人导航已验收。未自动提交或 push。

## 最新整理与迁移准备

2026-10-04，在发布基线 `b344f52501851a109c5b55220e7f7b75fd638962` 上同步当日性能整改：原生 GridMap 快照及精确缓存、跟踪热循环、不可变参考、完整帧 worker IPC 和 SDK 有界遥测。仍由两处实际开发目录提供源码，发布位置为本仓库 `main`；没有移动工作区、重编生产 install、切换 release、连接 SDK 或修改物理验收。

新增新电脑路径模板、只读依赖清单、新目录显式构建工具及 [部署说明](docs/DEPLOYMENT.md)。修复源码同步规则误把 `scripts/build/` 当缓存排除的问题，补齐三个源码构建脚本；从发布树移除两份上游 GeographicLib `obj` 构建缓存，Git 历史可恢复，原运行目录不变。SDK vendor、地图/bag、封存运行包及本机凭据继续排除。

性能验证摘要、原始 JSON、JUnit 和 owner 同输入基线纳入 [性能证据](docs/verification/20261004-performance/)。它们来自先前隔离验证环境；报告中的绝对路径/ELF 是原验证身份，不是新机已经拥有的文件。仅这些审阅后的记录被复制，不上传全部 experiments、构建树、库或录包。发布副本覆盖前备份在 `/tmp/d1max-source-backup-yFe7mInF`，补齐构建脚本的备份位置 `/tmp/d1max-source-backup-PKDrn9kz`；临时备份不是长期运行包。

下文保留之前的同步记录，各版本范围以对应日期为准。

## 当前同步：2026-10-04

以发布仓库 `832a5209d962cf1194fdbfaf5d5ba72c0d15c711` 为起点，同步现有导航主线、Web 启停、SDK bridge、测试与模块说明。开发导航目录基线为 `76e1ccb5a081af13be22eac6c1d7deb31ba5ae61`，分支 `chore/project-layout-20260928`；包含在该目录后续完成的未提交修改，不能把开发 HEAD 当作这批源码的完整身份。

统一提交位置仍为 `/home/dndx/d1max-system`、`main`、`https://github.com/dingzhen60027/d1max-system`。SDK 源码由应用资料包下的 `d1max_ros2/sdk_bridge_ws/src/d1max_sdk_bridge` 同步，厂商 vendor 头文件和动态库仍排除。

使用既有同步工具的 `--skip-experiments`，本轮不复制实验会话、封存安装包和重复源码快照；既有历史实验资料保留。10-04 测试 JUnit 和抽查源码/ELF 哈希单独保存在 [docs/verification/20261004](docs/verification/20261004/)，记录中的路径为原验证环境，不代表文件已部署。原始地图、bag、大型审计地图、构建产物、厂商库和凭据不上传。

发布副本旧文件覆盖前备份到 `/tmp/d1max-source-backup-7JleBC4P`。原开发目录未移动，仅同步整理两份测试的文件尾空行和一份历史文档的段落空白，不改行为。运行服务及默认 release 指针未变；本仓库不包含指针所需的完整本机运行包。发布副本中的 39 个已迁移旧路径按源码布局核对后清理，Git 历史可恢复；不是删除运行工作区。

以下保留之前各次同步的原始范围和事实，不覆盖当前主线状态。

首次整理：2026-09-10；本次增量同步：2026-09-26（Asia/Shanghai）。

本仓库首次提交是当前工作文件的整体快照，不改变原工作区或导航仓库的提交历史。

本次以发布副本提交 `2027b71921b78df216253c25613341e4ebfa8f9e` 为起点，同步两处运行工作区截至 2026-09-26 的源码、配置、测试和开发记录。主要增量包括定位修复、原生 PCT / SCAN 接线、双雷达逐束射线预览、全局/局部 RViz 布局预设及只读关节遥测接口。
统一提交位置 `/home/dndx/d1max-system`，远程公开仓库 `https://github.com/dingzhen60027/d1max-system`，分支 `main`；公开状态已于本次整理核对。
本次整理主要更新发布副本及其项目级文档，不移动运行目录、不提交/改写原导航仓库历史，不重新部署、启动机器人或停止运行服务。原工作区仅同步整理 `grid_map.cpp` 一行纯空白与三份历史审计 Markdown 的文件尾空行，未改变行为。

当前规划预览为 `LIVE_VISUALIZATION_NO_MOTION`，配置选择 `per_sensor_rays`：保留前后雷达来源、逐点采集时间与各自射线原点，再按对应时刻投影至原生 SCAN 滚动地图。`prepare_motion` 对该后端明确拒绝运动模式。已接入滚动地图、A* 和 B 样条，不代表完整实机闭环或碰撞安全验收完成；近身 occupied/unknown 阻塞仍待解决。详见 [已知问题](docs/KNOWN_ISSUES.md) 和 [验证记录](VERIFICATION.md)。

## 原工作区

- 应用、ROS 接入：`/home/dndx/智元四足机器人D1 Max二次开发文档资料包v0.1.0/d1max_ros2`
- 导航：`/home/dndx/d1max_nav_ws`
- 原导航基线：`3751377143c50697c847bc52a88f5146ff65bab3`，分支 `feature/sc-pgo-loop-closure`。本快照另外包含该目录当前尚未提交的配置、算法适配及规划代码。
- SC-PGO：`9b18dcb34e45bb49d73ce2d404b4637f27c6bb98`，原上游 `https://github.com/taehun-kmu/SC_PGO.git`。
- PCT Planner vendor：`35cd73fd82bcd51bc538429294af7646b2a09815`，原本机 vendor 工作树另有 `COLCON_IGNORE`。
- Scan Planner 的来源保留在其目录中的 `UPSTREAM.md`。

本仓库保存实际依赖源码，不保留嵌套 `.git` 或依赖原机器绝对路径的 Git 子模块指针；第三方许可证、NOTICE 和来源文档保留。

## 不上传的内容

- 原始/处理后 PCD、PLY、rosbag、地图处理输出、归档状态、运行 PID 和日志。
- Node/Python 环境、ROS build/install、本机 Zenoh 二进制安装和扩展编译包。
- 厂商 SDK 头文件与动态库、原始 URDF/STL/模型资料包；这些外部材料需要使用者自行合法取得。
- 第三方预编译归档和点云数据压缩包。Faster-LIO 的 TBB 下载位置在 `cmake/packages.cmake` 中保留。
- 浏览器状态、GitHub 凭据、私钥和密码文件。

实验目录仅纳入筛选后的源码、脚本、说明、配置及少量审计记录；不纳入整份外部源码拷贝、实验工作空间、运行输出或临时文件。其中 LIO-SAM 实验工作空间的 `ws/src/LIO-SAM` 外置修改未包含在本快照，跨层地图 NPZ/JSON 处理证据也未上传。保留实验说明不代表相应实验可仅凭本仓库完整复现，本仓库不是自包含部署包。

Foxglove 的 `layouts/D1Max-Current.json` 是此前只读导出的保存记录；源码同步不重新读取或改写 Foxglove 缓存/云端布局。监控入口 `scripts/start_live_monitor.sh` 与定位规划预览入口职责不同；历史控制源码、运动面板或 APP 退出后的 SDK 接管逻辑，均不代表本次整理授权运动或急停解除。

本机配置包含机器人局域网地址及原始路径；它们不是跨机器自动部署配置。提交目录与运行目录相互独立，后续运行目录修改需再次同步和提交。

同步规则与流程见 [tools/README.md](tools/README.md)。本次覆盖前的发布副本备份分别位于 `/tmp/d1max-source-backup-iizObI1g`（主体）及 `/tmp/d1max-source-backup-Zp0dSdVZ`（补充三份配置）；它们不纳入 Git，也不是长期备份。

## 历史整理记录

2026-09-12 基于首次发布 `54e1e4a` 同步 Web 2D/定位、MC SDK 会话、Foxglove 生命周期、Faster-LIO 恢复及高频定位输出。该轮曾在运行工作区修正浏览器回归脚本的过期文案断言；这不是 2026-09-26 整理执行的操作。彼时记录的临时备份 `/tmp/d1max-source-backup-9DQnZBc9` 不纳入 Git，也不作为当前可用的长期备份保证。
