# A路线：保留原Bootloader的APP网口更新（当前为第一阶段）

## 当前实现边界

2026-11-03用户确认：日常更新全部走以太网，不改Bootloader，不写OTP；发生APP损坏时
允许人工USB恢复APP，不依赖SWD。当前分支`feature/testc4-remote-maintenance`。

**本阶段不是完整OTA。** 已实现：完整包在NX校验、镜像网口上传到飞控SD、飞控独立
SHA-256/向量/边界校验、只读RAM执行探针、FAT32原始扇区映射与整镜像哈希交叉校验。
尚未实现独立RAM的SD读取和APP擦写执行器。
接口明确返回`app_install=0`，没有安装/擦除命令，不会在暂存成功后自动重启或写Flash。
不得在Web/QGC把`STAGED_AND_VERIFIED_NOT_INSTALLED`显示成“固件更新成功”。

此前`nx_update.py`是**依赖运行中APP的USB升级交接示例**，不是当前A路线；APP已损坏时
它也无法通过以太网进入维护。真正的人工USB恢复必须用已核验的原Bootloader/QGC或
uploader流程。本阶段不操作USB。

## 为什么分阶段

- 当前APP为约1.8MiB，跨两个Flash Bank；不能直接按单Bank A/B交换。
- 本板SD使用SDMMC2。当前文件读取依赖NuttX、FAT、SD驱动，均属于将被覆盖的APP。
- 仅将Flash写函数搬到RAM不足以实现安全自更新。独立更新环境还需自己的代码/常量/
  栈/异常向量、SD读取、缓存维护、看门狗及完整校验，不能回调被擦除的内核。
- 在实机原Bootloader身份/USB恢复入口、独立存储读取路径未验证前，不开放擦写。

## 已实现的A路线扩展

沿用RM01认证和帧格式，新增能力字段，不改uORB/DDS/MAVLink：

```text
update=ethernet-app-staging-only
app_stage=1
ram_probe=1
map_probe=1
app_install=0
recovery=existing-usb-bootloader
```

所有上传、校验、状态查询、RAM探针都要求本连接已PREPARE及当前安全条件满足。
日志文件打开时不能开始上传/探针；上传期间拒绝日志操作、EXIT及BOOTLOADER重启。
StageAbort始终允许释放上传资源，不因状态变旧而无法取消。断开连接删除未完成partial，
保留维护锁；本版本上传不提供断点续传，重连应重新完整上传。

| op | 名称 | 请求 | 成功响应 |
|---|---|---|---|
| 9 | STAGE_BEGIN | AP01描述符96字节 | 空 |
| 10 | STAGE_DATA | uint64偏移 + 1..4088字节镜像 | 空 |
| 11 | STAGE_VERIFY | 空 | 状态104字节 |
| 12 | STAGE_STATUS | 空 | 状态104字节 |
| 13 | STAGE_ABORT | 空 | 空 |
| 14 | RAM_PROBE | 空 | 64字节只读诊断 |
| 15 | MAP_PROBE | 空；要求同连接刚完成STAGE_VERIFY | 56字节只读存储诊断 |

所有整数小端。描述符字段：

| 偏移 | 长度 | 含义 |
|---|---|---|
| 0 | 4 | ASCII `AP01` |
| 4 | 4 | Board ID，必须5600 |
| 8 | 4 | APP起点，必须0x08020000 |
| 12 | 4 | 解压后镜像长度32..1966080 |
| 16 | 32 | 解压后镜像SHA-256，**不是.px4包哈希** |
| 48 | 40 | .px4 `git_hash`字段，40字节小写十六进制，无NUL |
| 88 | 4 | 本项目DDS合同版本代号，当前2（固定px4_msgs r2） |
| 92 | 4 | 保留，必须0 |

状态104字节：`state:uint32, received:uint32, descriptor:96`。
state=0 Idle、1 Receiving、2 Verified。状态只对当前连接有效，重启/重连不会因为
SD中存在文件而自动恢复为Verified；更不代表允许安装。

写入只发生在固定目录`/fs/microsd/maintenance/`下，不接受客户端文件名或Flash地址：

- `application.part`：顺序上传，偏移必须等于已接收长度，禁止重复/乱序/超长。
- `application.bin`：完整校验后由partial重命名。
- `application.meta`：最后写入AP01描述符；不是启动标记或擦写授权。

Hash/向量不符则拒绝并删除partial。向量栈指针必须处于本板SRAM范围，Thumb复位入口
必须在本次镜像APP区内；不会把NuttX的未8字节对齐初始栈向量误拒绝为非法。
断电可能留下未完成的文件组合，未来安装器**必须重新核验整个文件及授权**；不能用
文件存在、大小一致或上一轮Verified替代。不保证SD控制器断电持久性，不自动安装。

镜像上传限速约250KiB/s上限，整文件校验约128KiB/s上限；没有实测吞吐保证。
飞控信任经过HMAC认证的NX发行清单声明，暂存不等于固件签名认证或板型真实性的独立证明。

## RAM探针的证明范围

仅将一个小型Thumb代码块复制到RAM并执行：读取Bootloader区CRC、MCU ID、Flash容量、
APP向量、VTOR，记录实际执行PC。应用另算Bootloader区SHA-256。不会擦除、编程或写
Flash控制寄存器，不读写OTP，不切换Bootloader，不停掉正常内核/中断。

构建时检查探针无未定义符号、无重定位、无外部调用；显式存储仅限调用者结果缓冲。
缓存一致性用当前NuttX提供的`up_coherent_dcache`处理，不调用不存在的按范围I-cache接口。

响应为8个uint32 + Bootloader SHA-256[32]：
`executed_pc, boot_crc32, mcu_idcode, flash_kib, app_sp, app_reset, vtor, schema(1)`。

**它只验证该探针能从RAM执行及记录板上事实，不证明整个更新环境可独立运行，不证明
SD能在APP擦除后读取，不证明USB恢复正常，也不代表实机Bootloader与仓库二进制相同。**

### 原始SD映射诊断

MAP_PROBE只读打开本板`/dev/mmcsd0`，检查512字节扇区几何。独立FAT32解析器支持
superfloppy或单一FAT32 MBR分区，查找固定的`maintenance/application.bin`，校验
长文件名顺序/校验和、目录属性、文件大小与有界簇链，生成最多3840个扇区地址。
从这些原始扇区再计算整文件SHA-256，必须与本连接已验证的镜像完全相同。
无效/循环/越界/过长簇链、FAT16/exFAT/GPT、多FAT32分区或预分配额外尾簇均保守拒绝，
不尝试修复SD。解析和读取可因安全状态失效、客户端断开或额外输入而取消。

成功响应：`schema:uint32=1, sector_size:uint32=512, card_sectors:uint64,
image_bytes:uint32, image_sectors:uint32, image_sha256[32]`。
**该诊断仍依赖NuttX块驱动；仅解析与映射逻辑不依赖FAT文件API，不是RAM SD驱动。**
它不会把扇区映射写入Flash，不停止logger，不修改SD目录。诊断结果不得作为未来擦写的
持久授权；擦写前仍要在锁定介质状态下重新验证。

## NX最小接入与实机操作

沿用原RM01密钥、维护准入与全局作业互斥；必须先由NX真实监督器停止并禁止所有任务，
再提供32字节receipt。脚本不伪造receipt，不自动解锁。示例：

```sh
python3 Tools/remote_maintenance/nx_stage.py probe \
  --host <实际飞控IP> --key /etc/px4-maint/device.key \
  --receipt /run/px4-maint/task-fence.receipt

python3 Tools/remote_maintenance/nx_stage.py stage \
  --host <实际飞控IP> --key /etc/px4-maint/device.key \
  --receipt /run/px4-maint/task-fence.receipt \
  --package /var/lib/px4-maint/uploads/application.px4 \
  --manifest /etc/px4-maint/releases/approved.json --map-probe
```

清单结构及权限沿用主合同。仅暂存允许`bootloader_layout_verified=false`，但包SHA、
board/base/容量、完整commit及DDS清单检查一个都不少；旧USB安装路径仍要求已commissioned。
将来A路线安装必须独立检查实机commissioning，不能沿用“暂存允许”的豁免。

暂存所需最小受信清单（由NX管理员生成并保护，不能直接信任浏览器提供的清单）：

```json
{
  "board_id": 5600,
  "application_base": 134348800,
  "application_capacity": 1966080,
  "maintenance_api": 1,
  "firmware_commit": "目标包git_hash字段的40位完整提交",
  "package_sha256": "目标.px4文件的SHA-256",
  "px4_msgs_tag": "hybrid-rover-v1.16.1-r2",
  "px4_msgs_commit": "3b569db54de24ff3e7311ccb407693975f5601f6",
  "bootloader_layout_verified": false
}
```

路径及其父目录必须root所有，且组/其他用户不可写；脚本拒绝未受保护的清单。
暂存/探针不需要USB设备参数、不打开USB、不导入PX4 uploader。

测试前拆桨固定载具，确保稳定形态、上锁、无机构运动。阶段完成仍处于维护锁。
若需退出维护，NX在确认退出条件后显式EXIT，飞控重启；不得自动恢复旧控制任务。

需要回传：

1. `ver all`及上述probe的JSON完整输出。
2. 原Bootloader经USB恢复APP的板号、协议版本、应用容量与成功记录。
3. stage及storage_probe响应、传输时间、失败/断网测试结果；不得先做断电擦写试验，本版本没有擦写功能。

## 下一阶段（未完成）

1. 根据实机身份和SD布局实现独立RAM存储读取，先只读比对整个镜像。
2. 验证所有函数/常量/向量/缓存/看门狗依赖不再位于可擦APP区。
3. 实现仅APP扇区写入、完整校验及末尾提交启动资格；禁止修改BOOT/OTP/选项字节。
4. 在可USB恢复的测试条件下做失败注入，再开放显式安装命令。
5. NX接入新应用版本、实际DDS健康核验和最终退出维护流程。

上述步骤未完成前，不能把本分支宣传为已支持全以太网OTA。
