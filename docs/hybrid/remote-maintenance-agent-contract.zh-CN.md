# ZEROONE_X6 远程维护合同 RM01（PX4 / NX Agent）

> 2026-11-03更新：用户已选择A路线，日常APP更新只走以太网，USB仅作人工恢复。
> 当前实现是[以太网暂存/校验和只读RAM探针](remote-maintenance-route-a.zh-CN.md)，
> `app_install=0`，完整APP自更新尚未实现。下文第6节USB执行器属于历史在线升级交接方案，
> 不应作为A路线生产流程部署；它也不适用于APP已损坏时的人工USB恢复。

> 本文件描述新维护接口，不替代飞行/地面控制合同。代码基线是
> `feature/testc4-rover-tuning@f3ff97f76322d4c94752109c3b41d861f85ff50b`，
> 实现分支为 `feature/testc4-remote-maintenance`。当前是否已刷到实机必须现场读取
> `ver all`；历史 `2f04e0cf…` 不是本次回退目标。
>
> 软件构建、模拟测试、USB 实刷、带电安全验收是不同结论。实机 IP、USB 连接、
> Bootloader 版本/身份、吞吐量和 DDS 共存负载尚须现场确认。

## 1. 边界与方案选择

- 应用阶段：独立的、认证的、只读日志 TCP 协议。**不新增以太网 MAVLink**。
- 控制链不变：DDS/UDP 8888；现有串口 MAVLink/921600 保留。
- 当前A路线：NX经以太网上传应用镜像，飞控暂存并校验；独立RAM安装器尚待实现。
- 原USB在线升级交接示例保留作历史参考，不能把它当作网口更新的实现。
- 不支持网口 Bootloader 刷写、不支持通过现有 MAVLink UART 推断刷写串口。
- 不更新 Bootloader/BOOT、不写 OTP、不暴露任意地址写入/强制跨板/全片擦除。
- 不改 QGC 仓库。标准 QGC“下载日志/刷固件”按钮不会自动调用 NX 服务。

选择比较：MAVLink FTP/日志协议会走现有低速串口，不满足本次以太网数据路径；
增加以太网 MAVLink违反约束；通用 FTP/HTTP 文件服务的路径/写权限面过大。
第一版因此采用小型单客户端 TCP 服务，复用 PX4 已固定的 MAVLink SHA-256 原语
进行完整 HMAC-SHA256，**没有另造密码算法，也没有改变 MAVLink dialect**。

## 2. 部署与认证

| 项目 | 实现 |
|---|---|
| 使能 | `RM_EN=0` 默认关闭；配置后重启，由 `rc.hybrid_apps` 启动 |
| 端口 | `RM_PORT=15000`，TCP/IPv4；范围 1024–65535，重启生效 |
| 绑定 | INADDR_ANY；在专用 FC/NX LAN 使用，NX 防火墙不得把它直接暴露到公网 |
| 并发 | 一个服务任务、一个活动连接、一个打开的日志；监听 backlog=1 |
| 缓冲 | 单次数据上限 4096 字节，不把完整日志装入 RAM |
| 优先级 | 独立任务，`SCHED_PRIORITY_DEFAULT-40`；不在控制工作队列读 SD |
| 超时 | 单个收/发帧绝对预算 2 秒；客户端应及时继续请求 |
| 限速 | READ 每块至少等待 16 ms，理论上限 256 KiB/s；完整哈希扫描上限 128 KiB/s |
| 退出 | `remote_maintenance stop` 只停止服务，不解除维护锁 |

100 Mb/s 全双工不代表实际文件吞吐量。以上是软件上限，不是实测结果；小块、
SD 延迟、身份哈希首遍扫描都会降低速度。首次 OPEN 会扫描整个文件，之后才返回。
客户端已按文件大小设置长等待；取消扫描应关闭连接，禁止在 OPEN 期间流水发送命令。

第一次部署需物理/可信本地配置：

1. 为**每架飞控独立生成** 32 字节随机密钥。
2. SD 卡 `/fs/microsd/maintenance/key`：原始 32 字节，不是十六进制文本。
3. 同目录 `counter`：16 字节，`struct.pack('<QQ', 0, 0xffffffffffffffff)`。
4. NX 特权维护后端持有同一密钥；禁止下发给浏览器、QGC UI 或普通上传用户。
5. `RM_EN=1`，保存并重启。确认 `remote_maintenance status`。

提供 `Tools/remote_maintenance/provision.py` 在离线挂载的 SD 卡上创建这些文件，
拒绝覆盖已有密钥/计数器。密钥和计数器不进 Git、不进日志。

握手先验证客户端 HMAC，才递增 SD 持久计数器。计数器写入并 `fsync` 后才创建
会话；缺文件、坏互补数、溢出均拒绝，不自动“修复”为零。每个连接有新的计数器，
每个请求有严格递增序号。响应与请求使用不同操作码，防止反射。

安全前提：SD 的成功 `fsync` 必须具有正常持久化语义；**不能恢复旧 SD 镜像/克隆
旧计数器后继续沿用原密钥**，否则会破坏抗重放前提，需重新配密钥和计数器。
本协议提供认证和完整性，**不加密日志内容**，不抵御物理 SD 篡改或已获维护密钥的
恶意 NX。需要保密时在 NX 到电脑一段使用既有 TLS/VPN；不要把裸维护端口上公网。

## 3. 维护安全语义（NX 必须实现）

NX 先持久化维护任务并获得全局互斥锁，停止所有当前执行会话/任务，清除旧速度与
航点缓存，禁止 Web、ROS、自主调度器等所有生产者再启动新任务，然后签发一次性
32 字节 task-fence receipt。不要由网页随机生成一个值就声称“任务已停止”。

PX4 无法通过网络数据凭空证明 NX 内部所有会话已停；receipt 是**受信 NX 特权
监督器的承诺**，HMAC保证承诺来源与传输完整性，不替代 NX 端的执行锁。
最小客户端不会自动伪造该 receipt。所有日志与升级作业必须共用一个 NX 互斥锁。

PX4 PREPARE 独立检查以下条件，任何缺失/过期状态均拒绝：

- actuator_armed、vehicle_status、Hybrid、着陆状态、M2006、最终电机主题均不超过 1 秒；
  该窗口包含 Commander 未变化时 2 Hz 的发布节奏。
- 未解锁、未 prearm、无 ESC/传感器/遥控校准。
- 着陆确认且 `at_rest=true`，稳定 Quad 或 Rover，无 Hybrid/序列故障。
- 位置已确认，执行器在线/健康/配置核验通过；HX65 后端额外要求起落架在线健康。
- `propulsion_ready=true`；两侧轮反馈新鲜、有限且绝对转速不超过 30 转子 rpm，
  两侧电流命令为零；所有有限电机输出绝对值不超过 0.001。
- HX65序列必须已到StableQuad/StableRover，推进所有权匹配；等待离地收腿阶段不算完成。
- 最近1秒没有执行器测试；电机输出不能是无穷值，M2006无故障。
- UART后端还检查原始HX反馈：HX8未执行运动/持久写入，HX65两侧运动反馈有效且
  均已停止，采样与各自最后有效响应不超过1秒。该维护准入窗口不改变正常运行的
  `HYB_ACT_TO`；只有上层“到位”而原始运动反馈仍忙时不能进入维护。

这是保守的第一版：变形中、故障、悬空、缺少 M2006 反馈时不提供大文件导出或升级，
即使用户认为“已经停了”也不放行。不能为拿日志而自动清除故障。

PREPARE 设置只增不减的进程内锁，等待 Commander（解锁所有者）与 Hybrid 工作
任务确认，然后同步保存 `RM_LOCK=1` 和 SD 的 `maintenance/locked` 标记。
Commander 的确认在其解锁线程中完成，不把一次旧的“未解锁”采样当作安全交接。
新请求随后无法重新解锁/切模式/变形；执行器测试被清空，推进输出失能；HX 驱动
拒绝新的运动/配置写入，仍保留通讯监测及紧急 RELEASE。

通讯断开、服务停止、慢客户端、准备中失败**都不会自动解锁维护锁**。
准备失败后可能已进入锁定，必须查询后走显式恢复，不能继续擦写。
锁跨应用更新保留；启动时 Commander 同时检查参数和 SD 标记。
标准 MAVLink 重启、校准、参数存储命令和执行器测试在维护锁内拒绝。

退出采用简单保守策略：NX 确认健康并继续保持任务禁入，发送 EXIT，PX4 清除持久
锁后正常重启，运行时锁不会在当前进程清除。新启动后再次验证版本、DDS、未解锁、
稳定状态，NX 才能把维护任务标为完成；**不得自动恢复旧任务/旧 /cmd_vel**。
日志下载也会进入维护锁，下载完不是自动恢复飞控运行。

维护锁不是机械刹车。请在平地固定载具、拆桨/防意外动作后操作；PWM 后端进入
输出安全态可能失去机械保持，未完成该后端带电验收前不要在受重力负载下使用。
SD 硬件卡死可能阻塞独立维护任务的文件系统调用，软件 socket 超时无法终止底层
驱动的不可返回 I/O；此时保持锁定、拒绝升级，需本地恢复，不宣称能强制无损取消。

## 4. RM01 二进制协议

全部整数 **little-endian**。HMAC 使用完整 32 字节 SHA-256，不使用 MAVLink 的
6 字节截断签名。不使用 DDS 时间作为认证时间，不改变飞控系统时间。

### 握手

客户端发送：`'RM01'[4] + client_random[32] + HMAC(key, preceding36)[32]`。
服务端递增持久会话计数器，返回下述普通响应帧：session 为新计数器，seq=0，
op=0x8000，status=0，payload 为原样的 client_random[32]。
客户端必须验证 HMAC、随机挑战和会话号后才发送业务命令。

### 帧

| 偏移 | 长度 | 字段 |
|---:|---:|---|
| 0 | 4 | ASCII `RM01` |
| 4 | 8 | session |
| 12 | 4 | request sequence，首个业务请求为 1 |
| 16 | 2 | operation；响应为 request operation OR 0x8000 |
| 18 | 2 | 请求必须为 0；响应为 result |
| 20 | 4 | payload 长度，最多 4096 |
| 24 | 可变 | payload |
| 24+长度 | 32 | HMAC(key, header+payload) |

认证错误、长度/会话/序号错误直接断开；协议合法但操作失败返回 result：
0=OK，1=INVALID，2=UNSAFE（包含过期），3=BUSY，4=IO/CANCELLED，
5=FILE_CHANGED，6=UNPREPARED。没有无认证“清锁”命令。

| op | 操作 | 请求 payload | 成功响应 payload |
|---:|---|---|---|
| 1 | INFO | 空 | UTF-8 `key=value\n` 能力/版本/锁/安全条件摘要 |
| 2 | PREPARE | NX task-fence receipt，32 字节 | 空；表示本次连接已获得维护权限 |
| 3 | LIST | uint32 cursor，首次 0 | uint32 next_cursor + 多条日志记录 |
| 4 | OPEN | token[32] + 相对名称（无 NUL） | 内容 SHA-256[32] + uint64 size |
| 5 | READ | uint64 offset + uint32 count（1..4096） | 精确 count 个原文件字节 |
| 6 | CLOSE | 空 | 空；释放当前文件，可作为传输取消 |
| 7 | BOOTLOADER | NX 已校验应用包 SHA-256[32] | 空；仅代表接受重启，不是升级成功 |
| 8 | EXIT | NX 健康验证/退出授权 receipt[32] | 空；正常重启退出维护 |
| 9..15 | A路线扩展 | APP暂存/校验、只读RAM及SD映射探针 | 见[A路线合同](remote-maintenance-route-a.zh-CN.md) |

LIST 记录：`token[32], size:uint64, state:uint8, name_length:uint8, name:ASCII`。
state=0 可读，1 正在写入或无法安全证明已关闭；next_cursor=0xffffffff 表示结束。
cursor只是分页游标，不是文件身份。目录变化时必须重新列举，不能拼接旧 token。
仅枚举日志根目录下一层日期/会话子目录中的合法 `.ulg`，不提供任意路径接口。

token绑定会话、名称、大小、修改时间及logger打开代数；重连/重启后不能重用。
OPEN 再检查合法路径/目录/普通文件/非符号链接和logger占用，并扫描文件全哈希。
客户端断点重连后重新 PREPARE/LIST/OPEN，**只有完整内容 SHA-256 和大小都相同**
才可继续已有 `.part`。不能因大小、序号或文件名一样就继续。

logger每次打开新文件会改变代数，使已打开下载保守地失效；READ返回CHANGED。
下载期间发生文件大小/mtime变化也会拒绝。文件源身份 + 每帧HMAC + NX最后全文件
SHA-256共同防止错误拼接；最后校验失败不能发布为“成功日志”。

原文件传输一致**不等于原始 ULog 无 dropout**。是否有 logger dropout须另行分析
原始日志，返回值 `ulog_dropout_checked=false` 特意与传输校验分开。

不提供“停止 logger 并导出”网络命令，不隐式停止 logger。可以在logger仍运行时
导出此前已关闭的文件；正在写的文件明确BUSY。若现场需要结束当前日志，请先通过
独立、明确授权的运维操作结束记录，确认文件真正关闭后重新LIST。

BOOTLOADER/EXIT与打开的日志严格互斥；先CLOSE并收到确认。断开连接释放描述符，
但不清锁。A路线仅新增固定维护文件的受控APP暂存，仍无任意文件写入、Flash写入或命令执行接口。

## 5. NX 最小客户端与后端接入

代码：`Tools/remote_maintenance/nx_client.py`（仅Python标准库）。例如：

```sh
python3 nx_client.py --host <核实后的飞控IP> --key /etc/px4-maint/device.key info
python3 nx_client.py --host <飞控IP> --key /etc/px4-maint/device.key \
  --receipt /run/px4-maint/task-fence.receipt list
python3 nx_client.py --host <飞控IP> --key /etc/px4-maint/device.key \
  --receipt /run/px4-maint/task-fence.receipt download \
  --name 2026-11-01/12_00_00.ulg --out /var/lib/px4-maint/logs/flight.ulg
```

不要把本例receipt文件路径或CLI暴露为任意Web参数。NX提供固定业务接口：

- `GET capabilities` / `GET logs`：代理认证查询、必要时返回“需维护授权”。
- `POST log-jobs`：取得全局维护锁、fence任务、PREPARE、下载/校验，持久化进度。
- `POST update-jobs`：完整上传暂存后，按下节执行；不能边上传边让飞控重启。
- `GET jobs/<id>`：返回阶段及结果，Web/QGC断开不终止后台作业。
- `POST jobs/<id>/cancel`：下载关闭连接；刷写前可取消；擦写开始后只记录取消请求，
  继续完成本地写入/校验或进入明确失败恢复状态，禁止直接kill进程。
- `POST maintenance/exit`：后端校验真实状态后签发receipt，不让UI绕过资格检查。

端口管理由NX统一负责：确认 `/dev/ttyACM*` 的物理USB拓扑与MCU序列号，USB重新
枚举后重新发现，不能固定假设始终叫ttyACM0。若其他服务占用USB，应先按设备精准
释放、结束后恢复；现有串口MAVLink/router若未占USB不应被无故重启。

## 6. 历史USB在线升级交接：包准入、Bootloader 与阶段（非A路线）

源码证据（不是板上核验）：

- `boards/zeroone/x6/firmware.prototype`：board_id=5600，应用容量1966080。
- `boards/zeroone/x6/src/hw_config.h`：应用基址0x08020000；Bootloader开启USB及
  `/dev/ttyS0,1500000` USART。应用的921600串口不能据此认定是同一个物理口。
- Bootloader defconfig：USB VID0x3643/PID0x15e0，产品 `ZeroOne BL X6.x`；没有
  据此宣称已核实板上产品/协议版本，也未修改Bootloader配置。
- `platforms/nuttx/src/bootloader/stm/stm32_common/main.c`：擦除跳过
  `BOARD_FIRST_FLASH_SECTOR_TO_ERASE=1`之前区域；写入相对APP_LOAD_ADDRESS。

NX执行器 `nx_update.py` 复用本仓库 `Tools/px_uploader.py` 的 identify、应用擦除、
顺序program、CRC verify及reboot原语，**不调用通用upload()或CLI**，不调用GET_OTP，
固定 `force_erase=False`，只用应用擦除0x23，不用0x40。USB实际身份、容量/协议不符
立即停止，禁止加force继续。

上传的 `.px4` 不能自行声明自己可信。NX发布管理员须独立安装根拥有、不可由上传
服务修改的allowlist manifest。执行器检查manifest及所有父目录不能被组/其他用户
写入。manifest至少包含：

```json
{
  "board_id": 5600,
  "board_revision": 0,
  "application_base": 134348800,
  "application_capacity": 1966080,
  "maintenance_api": 1,
  "bootloader_layout_verified": true,
  "package_sha256": "实际发布的px4包SHA256",
  "firmware_commit": "该包git_hash字段中的40位小写完整提交",
  "uploader_sha256": "本次固定Tools/px_uploader.py的SHA256",
  "px4_msgs_tag": "hybrid-rover-v1.16.1-r2",
  "px4_msgs_commit": "3b569db54de24ff3e7311ccb407693975f5601f6",
  "usb_vid": 13891,
  "usb_pid": 5600,
  "usb_location": "现场采集的USB物理位置",
  "usb_serial": "现场采集的USB序列号",
  "application_usb_vid": "填写实测的应用USB VID整数，不假定与Bootloader相同",
  "application_usb_pid": "填写实测的应用USB PID整数",
  "application_usb_serial": "填写实测的应用USB序列号",
  "bootloader_protocol": 5,
  "bootloader_sn": "现场核对的12字节MCU序列号十六进制"
}
```

示例USB值来自源码，协议5只是待填写示例，**不得原样用于未commissioning的实机**。
`bootloader_layout_verified=true`只能在现场确认既有Bootloader确实按本板应用区映射
更新之后填写，不是照抄模板的确认键。普通Bootloader协议不提供应用基址查询，不能
仅因USB产品名一样就声称完成这项核验。重启之前脚本还要求应用USB端点真实存在，
不能等失去以太网后才发现NX根本没有USB连线。
板上协议仅接受实测确认的4或5，必须精确匹配manifest；不自动选第一个串口。
固件还检查有界解压、包板型/容量/commit、H7 SRAM初始栈指针及应用区内Thumb复位
向量，拒绝BOOT/bin/elf和任意地址镜像。整个镜像在NX完成验证后才发起重启；NX可
在RAM持有约2MB应用，不在飞控RAM加载完整固件。

用本地systemd job运行，不让HTTP进程持有刷写子进程生命周期：

部署模板见`Tools/remote_maintenance/nx-update@.service.example`，需由NX端适配
实际路径并校验作业ID。它不是已安装的服务；不得直接把HTTP子进程当作升级执行器。

```sh
python3 nx_update.py --host <飞控IP> --key /etc/px4-maint/device.key \
  --receipt /run/px4-maint/task-fence.receipt \
  --package /var/lib/px4-maint/uploads/application.px4 \
  --manifest /etc/px4-maint/releases/approved.json \
  --uploader /opt/px4/Tools/px_uploader.py \
  --job /var/lib/px4-maint/jobs/<唯一作业ID>.json
```

运行依赖Python3和pyserial；不需要pymavlink。所有任务目录需同属受信维护后端，
不能允许上传者修改job、partial、manifest或helper。脚本有本地flock；生产NX的
下载与升级调度器仍必须使用**同一全局锁**，不能每个作业另建一个锁目录。
USB刷写执行器要求特权NX监督器：对已确认的USB串口设置TIOCEXCL，并检查其他进程
是否仍持有该设备；若仍被占用就拒绝，不擅自杀router。uploader源文件及父目录也
必须由root拥有且不可由组/其他用户写入，其固定SHA-256为
`5cae28e8ebb0cdb1c25035034afdb44b2fc09f3893c32d54f2a31e96e0ac144c`。

记录阶段依次为：UPLOAD_STAGED_ON_NX → IMAGE_VALIDATED →
MAINTENANCE_LATCH_PERSISTED → WAITING_FOR_USB_BOOTLOADER →
BOOTLOADER_IDENTITY_VERIFIED → ERASING_APPLICATION → WRITING_APPLICATION →
VERIFYING_APPLICATION_CRC → APPLICATION_WRITTEN_AND_VERIFIED →
AWAITING_APPLICATION_AND_DDS_HEALTH。

**脚本不会把最后一项写成成功。** NX Agent必须在其现有ROS监督器中补齐：

1. 新应用维护INFO的完整commit等于manifest，仍处于维护锁。
2. 使用下节固定px4_msgs，DDS连接恢复；收到实际新鲜的VehicleStatus、
   HybridVehicleStatus、VehicleLocalPosition v1和TimesyncStatus，而非旧缓存。
3. 时间域/同步满足现有控制合同，未解锁、无活跃任务、稳定形态及执行器健康。
4. 授权EXIT，正常重启后再次核对新应用/DDS/未解锁/新鲜状态；保持任务停止。
5. 后端才记录最终SUCCESS，之后新运动必须作为一个新的用户/调度任务开始。

不能用“心跳回来”或固定等待若干秒代替这些条件。成功退出不等于自动恢复导航。
维护锁内Commander刻意报告不可解锁，**不要等待QGC Ready或
`pre_flight_checks_pass=true`才允许EXIT**，否则会形成自锁。先验证原始执行器、
估计器与DDS状态且继续保持NX任务禁入，EXIT后再检查正常运行的解锁资格。

## 7. 失败、取消与恢复

| 阶段/事件 | 处理 |
|---|---|
| 上传未完整/manifest不符/身份未知 | 不重启、不擦除，保留拒绝原因 |
| PREPARE失败/网络断开 | 不继续刷写；锁可能已置位，查询并人工/后端显式恢复 |
| 日志下载取消/慢客户端 | 关闭连接/文件；保留`.part`与内容身份；维护锁不自动清除 |
| USB重新枚举 | 在限定40秒内按commissioned VID/PID/物理位置/serial发现，再读取MCU SN |
| 未找到Bootloader/型号容量SN不符 | FAILED_BEFORE_ERASE，不强制继续 |
| 已开始擦写时浏览器断开/取消 | NX独立后台继续；SIGTERM/SIGINT只记取消，不能中断写入 |
| 写入/CRC失败 | RECOVERY_REQUIRED，不启动未校验应用，不自动擦第二次 |
| NX重启/断电 | 作业记录保留最后阶段；视为不确定，禁止自动恢复旧任务/自动认定完成 |
| 飞控掉电/应用损坏 | 确保稳定供电，在现场使既有Bootloader进入USB，再经同样身份和应用准入检查恢复 |
| 新应用不启动/DDS不恢复 | 不是成功；保持任务fence、人工确认，可授权重新写入已批准的应用包 |
| Bootloader本身不可用 | 本接口不能修复，不允许改刷BOOT/OTP；转现场维修 |

第一版NX脚本不提供“无人值守重试损坏应用”的快捷开关，也不自动清理RECOVERY_REQUIRED。
已在Bootloader中的恢复须由NX维护人员基于已保存作业，明确调用相同
`verify_bootloader()` + `write_application()` 安全原语，仍须受信manifest准入；
不要转而使用带force/full-erase的通用命令。是否具备现有Bootloader断电后可靠驻留
及USB恢复能力，要在拆桨台架验证。没有A/B分区，**不宣称自动回滚**。

升级不发参数重置命令、不盲目回灌旧参数；原参数与校准仍由现有存储机制保留。
本板源码`boards/zeroone/x6/src/mtd.cpp`将`/fs/mtd_params`映射到SPI FRAM，
`/fs/mtd_caldata`映射到I2C EEPROM，均不是应用Flash扇区；仍须现场核实实际板存储。
新增的RM参数与SD锁不要求迁移已有控制参数。发布新镜像若改SYS_PARAM_VER、
SYS_AUTOCONFIG或参数存储布局，必须另行评审迁移，不能仅靠包SHA允许刷写。
成功刷写后需比对关键参数和校准，不把“没有执行reset”说成已做了实机保留验证。

本地故障恢复：先固定载具/拆桨、确认上锁，停止维护服务并确认不再运行。只有明确
结束维护后，才可本地清除 `RM_LOCK` 和 SD `maintenance/locked` 标记并重启。
仅改参数不删除标记、或仅删除标记不清参数，都不会在正常启动后解除锁。

## 8. 与原消息协议的关系

| 接口 | 本次处理 | 消费方 |
|---|---|---|
| MAVLink hybrid_vehicle/qgc_hybrid | 不改XML、不改消息ID/CRC，不更新子模块 | 原QGC/NX私有MAVLink客户端 |
| MAVLink锚点 | `qgc-hybrid-rover-tuning-v1.16.1-r2` / `ec506d609e775035b7c8ed37f09ef05774409281` | 同上 |
| px4_msgs | 不改消息定义；保留`hybrid-rover-v1.16.1-r2` / `3b569db54de24ff3e7311ccb407693975f5601f6` | NX ROS 2 |
| DDS | 不改topics；VehicleLocalPosition仍为v1 `/fmu/out/vehicle_local_position_v1` | NX ROS 2 |
| 新RM01 | 独立TCP应用服务/协议v1 | NX特权维护后端 |
| Web/定制QGC | 调用同一个NX后端，不直连/持有飞控密钥 | UI Agent后续开发 |

本次不需要因维护功能重生成MAVLink或ROS消息绑定，也不把已有DDS旧消息兼容问题
视为自动解决。只有固件/px4_msgs合同匹配，才允许更新任务进入健康验收阶段。

## 9. 用户拆桨台架与NX验收清单

1. 核对 `ver all`、飞控真实IP、以太网双工、NX USB物理连线、Bootloader实际身份。
2. 默认RM_EN=0无监听，正常飞行/轮式/变形控制行为不变。
3. 缺key/counter、坏HMAC、重放、越界/穿越、慢读/断开均拒绝或释放资源，不清锁。
4. 未上锁、运动、变形、过期状态、活动校准不能PREPARE；锁后RC/强制arm/模式/
   QGC执行器测试/HX运动均不能绕过。急停及必要监测仍正常。
5. 导出已关闭日志，活动日志BUSY；中断续传、飞控重启、同名替换、最后SHA校验。
6. 实测有效吞吐量、SD延迟、CPU/栈水位、控制周期、DDS时延/dropout；必要时降低限速。
7. 打开文件时BOOTLOADER/EXIT被拒绝，CLOSE后才允许。
8. 错板/错SN/错容量/BOOT镜像/坏包不可擦写；用正确应用验证USB枚举、写入CRC、
   新应用commit、参数校准、维护锁、DDS、HX/M2006健康。
9. 在专门恢复测试台验证不同阶段断网/取消/NX重启/飞控掉电，不在执行飞行任务时测试。
10. 后端退出维护后保持待命，旧任务/速度缓存不能恢复。人工新发任务另行验收。
