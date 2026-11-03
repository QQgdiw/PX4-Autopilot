# ZEROONE_X6 远程维护：NX 开发交接

> 最新要求已改为A路线：日常仅以太网，保留Bootloader，USB只用于人工APP恢复。
> 请优先阅读[A路线当前能力与接入](remote-maintenance-route-a.zh-CN.md)。新增`nx_stage.py`，
> 只支持暂存校验/只读RAM探针，`app_install=0`；下文USB后台升级器是历史方案，不是完整网口OTA。

## 当前版本与边界

- PX4仓库：`QQgdiw/PX4-Autopilot`，新分支`feature/testc4-remote-maintenance`。
- 来源基线：`f3ff97f76322d4c94752109c3b41d861f85ff50b`，未回退到历史实机提交。
- 工作树：`/home/crocodile/workspaces/px4/worktrees/testc4-remote-maintenance`。
- 仅`zeroone_x6_hybrid`；不修改Bootloader、不写OTP，不增加以太网MAVLink。
- 发行提交、固件大小/FLASH/SHA-256以交付记录为准，不能把上述来源基线当作新固件版本。

## NX 接入入口

权威接口为[RM01协议合同](remote-maintenance-agent-contract.zh-CN.md)。应用阶段使用
独立HMAC认证TCP服务，默认关闭：`RM_EN=1`并重启后监听`RM_PORT=15000`。
先离线配置SD密钥和单调会话计数器；不能在设备重启后自动重置计数器或沿用克隆密钥。
默认只允许安全停车、未解锁、完整新鲜反馈、无机构运动/故障时进入维护。

最小工具位于`Tools/remote_maintenance/`：

- `provision.py`：离线SD认证材料配置，不能在飞控挂载期间修改SD。
- `nx_client.py`：能力查询、维护准备、日志列表、偏移读取、续传及SHA-256校验。
- `nx_update.py`：受信`.px4`包验证、维护交接、USB身份核验、现有Bootloader应用区刷写。
- `nx-update@.service.example`：NX本地后台任务模板，需结合实际目录部署。
- `test_nx.py`、`test_core.cpp`、`test_admission.cpp`：软件回归入口。

NX团队还需实现：一个共用的日志/升级任务互斥锁；所有ROS/Web/自主任务的停止与禁入；
32字节task-fence receipt的可信签发；上传暂存和可信发行manifest；USB端口释放/恢复；
持久作业状态与Web/QGC API；升级后的实际DDS订阅、版本和安全健康核验。
示例不是已部署的生产NX后端，不能由浏览器随机生成receipt代替任务禁入。

所有文件先完整保存并验证在NX，才可请求飞控重启。先确认实际USB应用设备与Bootloader
的身份、引脚/连线、容量和应用区布局；这些不能根据历史板级配置推定。当前不使用串口刷写。
USB操作只复用仓库固定SHA-256的`Tools/px_uploader.py`应用区原语，不调用通用强制刷写入口。

## 必须遵循的生命周期

下载与升级互斥。PREPARE将维护锁同步保存在参数与SD中；断网、关闭网页或停止服务不会
解除锁。日志下载不停止logger，正在写入的文件不可读；NX最终哈希一致不证明无logger dropout。
取消下载必须关闭文件/会话；正在擦写时取消只能记录请求，不能杀进程。
擦除后若仅进度文件写入失败，示例继续程序写入/CRC/启动尝试，再报告需要人工核对。

刷写后首先停在`AWAITING_APPLICATION_AND_DDS_HEALTH`，不能显示“升级成功”。NX需核验
新固件提交、DDS时间同步/消息版本、未解锁与机构健康；维护锁导致Not Ready是预期状态。
随后显式EXIT重启，重新确认正常安全资格，保持待命，绝不恢复旧任务和旧速度缓存。
无A/B，不承诺自动回滚；应用启动失败、断电、NX重启必须按协议文档进入人工恢复流程。

## 与其他仓库的接口

本次不变更uORB/DDS定义与MAVLink XML，无需为RM01重新生成绑定：

- `QQgdiw/px4_msgs`：`hybrid-rover-v1.16.1-r2`，提交
  `3b569db54de24ff3e7311ccb407693975f5601f6`。
- `VehicleLocalPosition v1`：`/fmu/out/vehicle_local_position_v1`，旧v0不自动兼容。
- `QQgdiw/mavlink`：`qgc-hybrid-rover-tuning-v1.16.1-r2`，提交
  `ec506d609e775035b7c8ed37f09ef05774409281`。

标准QGC“日志下载/刷写”按钮不会自动访问NX；Web与定制QGC应调用同一个NX后端。
现有DDS仍走UDP8888；飞控/NX实际IP、实机版本及USB设备属性均需现场再次确认。

## 实机验收仍待完成

拆桨固定载具，先验证维护准入/解锁拒绝/机构运动拒绝，再做日志字节与续传校验、
DDS共存负载及吞吐测试。最后在可恢复测试台验证实际Bootloader身份、应用更新、参数校准
保留、新应用DDS、退出维护与断网/断电恢复。软件构建通过不能替代以上硬件验收。

详细软件证据保存在工作树`build/remote-maintenance-evidence/`；该目录不纳入Git。
项目当前状态见`state/REMOTE_MAINTENANCE_WORK.md`，继承state文件中的旧任务不属于当前基线结论。
