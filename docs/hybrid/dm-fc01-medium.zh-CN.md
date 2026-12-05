# DM-FC01 中机台架固件

本版基于 PX4 官方稳定标签 `v1.18.0`，对应提交 `935addf1d6bec6e955b155494a52e7eb4b750eb3`。中机目标为 `make damiao_dm-fc01_medium`，板号为 7140，机架号为 22003。上一版中机源自 `2f04e0cf2a`（PX4 v1.16.1 系列）。[上游发布记录](https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0)

## 从上一版中机升级

刷写前导出旧参数，单独记下 `SP15_*` 端点和串口、RC 通道、轮序、机体安装方向、电池与传感器标定。首次启动按本文件核对 22003 机架及八路参数。从 v1.16.1 跨版时，按参数在新版中的用途逐项核对。上游的 `Tools/migrate_param_file.py` 以 v1.17 导出的文件为输入。使用 ROS 2 或外部控制的设备，须核对 v1.18 的消息定义及对应控制量。旧版自定义的 `rover_velocity_setpoint` 单消息在新版对应 `rover_speed_setpoint` 和 `rover_rate_setpoint`，两端需适配并联调。[PX4 升级说明](https://github.com/PX4/PX4-Autopilot/releases/tag/v1.18.0)

地面手动沿用俯仰杆前后行驶、横滚杆转向，俯仰杆回中才允许遥控解锁。变形、失去地面到位确认和不满足解锁条件时，轮口发送停机值。新版使用定时器分组参数选择普通 DShot 或带回传的 DShot，中机三组需统一使用普通 DShot300 或 DShot600。

交付包 SHA-256 为 `3e01d5e91c1a3154f7e3bd9603377a28ea6d8d420b3ff2912757d8655f2c1979`。应用 Flash 占用 1,579,768 / 1,835,008 字节，余量 255,240 字节。12 月 3 日修复版比首个 v1.18 中机包多 120 字节。包内 Git 标识对应上游发布提交，本地中机移植尚未提交。

## QGC 参数检查表

已实机确认 USB 修复包可连接 QGC。先在 QGC 参数页保存当前参数到文件，再对照板上当前值。下表的默认值取自此包的 22003 机架、板级启动脚本和参数元数据。执行器测试前拆桨、架空车轮。

| 顺序 | 在 QGC 搜索 | 本机检查内容 |
|---|---|---|
| 1　机型 | `SYS_AUTOSTART`、`MAV_TYPE`、`CA_AIRFRAME`、`CA_ROTOR_COUNT` | 依次为 **22003、200、0、4**。前两项由中机启动脚本设置。 |
| 2　输出功能 | `PWM_MAIN_FUNC1` 至 `PWM_MAIN_FUNC8` | OUT1–8 依次为 **101–108**。默认旋翼顺序为右前、左后、左前、右后；轮子顺序为右前、左前、右后、左后。逐口对照接线和实物。 |
| 3　协议与可逆 | `PWM_MAIN_TIM0`、`PWM_MAIN_TIM1`、`PWM_MAIN_TIM2`，以及 `DSHOT_3D_ENABLE`、`CA_R_REV` | 三组默认均 **−4**（普通 DShot300），对应 OUT1–4、5–6、7–8。使用 DShot600 时三组均 **−3**，旋翼电调和 Lite 板均须支持所选速率。后两项均为 **0**。中机模块单独给 Motor5–8 设置可逆位，Lite 板自身保存的油门模式须为 **3D**。 |
| 4　舵机总线 | `SP15_PORT`、`SP15_1WIRE`、`SP15_L_ID`、`SP15_R_ID` | 端口默认 **0**（关闭），按实际空闲接口选择，例如 TELEM3 为 **103**。检查 `MAV_0_CONFIG` 等串口分配，避免重复占用。半双工转换器选 **0**，原生 TX 单线选 **1**。左右 ID 默认 **1、2**，分别与舵机内设置核对。 |
| 5　机臂标定 | `SP15_L_AIR`、`SP15_R_AIR`、`SP15_L_GND`、`SP15_R_GND`，以及 `SP15_TOL`、`SP15_MOVE_MS` | 四个端点默认 **−1**。接通总线、重启后，在 MAVLink 控制台运行 `medium_hybrid status`，分别记录两臂在飞行位和陆地位的实际读数（500–2500）。容差默认 **20**，每侧两端之差须大于两倍容差；行程时间默认 **1500 ms**。写入后重启，核对两臂读数及双向到位。 |
| 6　遥控 | `RC_MAP_TRANS_SW`、`RC_TRANS_TH` | 默认通道 **7**，阈值 **0.75**。核对独立两档拨杆，OFF 飞行、ON 陆地。飞控确认着陆并锁定后测试切换。地面手动用俯仰杆前后、横滚杆转向，核对回中。 |
| 7　安装与旋向 | `SENS_BOARD_ROT`、`CA_ROTOR0_KM` 至 `CA_ROTOR3_KM` | 按飞控实际朝向设置并核对 QGC 姿态显示，完成传感器与遥控校准。默认四个 KM 依次为 **+0.05、+0.05、−0.05、−0.05**，对应 Motor1–4 从上看逆、逆、顺、顺。拆桨逐个确认位置和实际旋向；KM 描述力矩方向，修改它不会改变电机接线或电调旋向。 |
| 8　电源与失控保护 | `BAT1_N_CELLS`、`BAT1_V_DIV`、`BAT1_A_PER_V`、`BAT1_V_EMPTY`、`BAT1_V_CHARGED`、`COM_LOW_BAT_ACT`、`COM_RC_LOSS_T`、`NAV_RCL_ACT` | 电芯串数按实物填写。板级电压分压比 **10.1**、电流比例 **17 A/V**、空/满单芯电压 **3.2/4.2 V** 为起始值。用仪表校对显示值，按电池规格和允许的失控动作核对。 |
| 9　地面闭环 | `RD_WHEEL_TRACK`、`RO_MAX_THR_SPEED`、`RO_SPEED_LIM`、`RO_YAW_RATE_LIM` | 做地面闭环前填写左右轮中心间距（m）、实测全油门车速（m/s），核对速度上限（m/s）与偏航角速度上限（°/s）。先在台架确认轮序、正反和回中停车，再测车速。 |

## 默认接线与拨杆

| DM-FC01 输出 | 逻辑电机 | 用途 |
|---|---|---|
| 1、2、3、4，TIM1 | Motor1、2、3、4 | 单向四旋翼，默认 X 构型依次为右前、左后、左前、右后，须按实际机体核对桨位和旋向 |
| 5、6，TIM3 | Motor5、6 | 默认右前轮、左前轮 |
| 7、8，TIM2 | Motor7、8 | 默认右后轮、左后轮 |

飞行时 1–4 驱动旋翼，陆地时按右、左、右、左向 5–8 分配差速指令。四轮有独立逻辑编号，可逐路做执行器测试。旧配置若将后轮显式设为 105、106，升级后仍会同侧联动。采用表中线序时，将 `PWM_MAIN_FUNC7`、`PWM_MAIN_FUNC8` 分别改为 107、108，可独立测试后轮。

`RC_MAP_TRANS_SW` 默认 7，可按接收机映射更改。拨杆 OFF 选飞行，ON 选陆地。上电先读姿态，首次收到拨杆位置只建立初值。变形要求飞控确认着陆、处于锁定状态、有有效遥控信号且双臂位置与工作模式回读有效。被拒绝的拨杆请求立即消费，落地后需要重新拨动。变形期间两组动力均关闭。舵机行程时间结束、左右目标都获得多次新鲜回读后，对应动力才可解锁。已解锁飞行时舵机回读中断会反映在健康状态上，旋翼继续接收飞行控制器指令；陆地模式丢失到位确认将撤销轮驱输出。变形故障锁存。排查反馈、机械阻滞和接线后，在锁定状态重启再试。

## Lite 四路轮驱协议

DM-FC01 的 OUT5–8 依次接 Lite 的 `J_DC_CTRL` 1–4 脚，第 5 脚接信号地。两板独立供电时第 6 脚 VPORT_DC 留空。默认三组定时器均为 DShot300（`PWM_MAIN_TIM0/1/2=-4`）。改用 DShot600 时三组均设为 -3，Lite 同步选择 600。保持飞控 `DSHOT_3D_ENABLE=0`，Lite 端选择 **3D** 模式。用板端 `DSHOT STATUS` 核对已保存的模式、速率和控制权，尤其注意旧板可能保存了 FWD。

轮口持续以 1 kHz 为调度目标发送普通极性 DShot，停车时也发帧。每帧按高位在先发送，遥测请求位固定为 0，使用普通异或校验。0 位、1 位的高电平分别占位周期的 3/8、3/4。轮口仅发送停车与油门帧，Lite 没有轮速或故障回传。

| 轮驱指令（‰） | −1000 | −500 | −1 | 0 | +1 | +500 | +1000 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 线上原始值 | 1047 | 547 | 48 | 0 | 1048 | 1547 | 2047 |

每个物理轮口单独计时。启动、飞控已知故障解除、或本地发帧间断超过 50 ms 后，先连续发 1100 ms 零帧。正反换向先实际发出零帧，至少 10 ms 后才发送反向油门。飞控锁定时持续发送 0，Lite 可以保持就绪。若只在驱动板端断线或报错，飞控无法从 DShot 察觉。恢复后先回中或锁定至少 1.1 秒，再给车轮指令。

首板联调先拆桨、断开轮电机。用 Lite 配置口的 `DSHOT STATUS 1` 到 `DSHOT STATUS 4` 核对各路 ARMED、RAW、OUT 及 BAD、DROP 计数。在地面输出允许的条件下，逐路核对上表。单独断开一路并保持其余三路工作，预期约 100 ms 后该路 ARMED 和 OUT 归零；RAW 可能保留。用逻辑分析仪测量线上帧周期、换向零窗和掉线停车时间。协议对应 `DCMotorDriver/firmware/Lite/DSHOT_FLIGHT_CONTROLLER.md`，已核对的 Lite APP SHA-256 为 `c81741e7f1516f74b8d80c3f3f5b5e2e75461ab2cb1a62f728860c9b3ac54e27`。

## 首次标定

1. 拆桨、架空车轮，先确认飞控、电池与舵机各自的供电、共地和信号电平。核对电池串数 `BAT1_N_CELLS`、电压电流比例以及飞控安装方向。中机供电与旋翼调参需要实测。DM-FC01 板级定义只有电池电压及电流 ADC，没有独立 5 V 电源轨读数。
2. 将左右 SP-15D 分开接入厂家调试工具。两只出厂 ID 都为 000，分别设成不同 ID。固件默认左 001、右 002，可以改 `SP15_L_ID`、`SP15_R_ID`。确认两只均为位置模式 1–4。
3. 将 `SP15_PORT` 设为实际空闲串口，默认 0 表示关闭。举例，实接 TELEM3 时选 103。通过兼容的双线 UART 转单线舵机适配器时使用 `SP15_1WIRE=0`。经电平和上拉核对，使用 STM32 原生 TX 单线半双工时选 1。通信固定为 115200 8N1。上述设置及机臂标定参数在模块启动时读取，修改后重启。
4. 以机械允许的方式分别摆到陆地位和飞行位，用 `medium_hybrid status` 读两臂原始位置。填写 `SP15_L_AIR`、`SP15_R_AIR`、`SP15_L_GND`、`SP15_R_GND`。四项出厂为 -1，协议位置单位在 500–2500 之间；舵机安装方向可相反。每侧两端的间距应大于两倍 `SP15_TOL`。到位容差默认 20，指令行程时间 `SP15_MOVE_MS` 默认 1500 毫秒，两者均须按机构实测。
5. 在锁定状态完成双向变形。核对两臂实际位置、单臂失联及超时故障、空中误拨拒绝逻辑。随后在拆桨台架用逻辑分析仪确认八路线序、DShot 速率、两组动力互斥、轮驱中立与锁定码 0，测量断信号停车行为。接实物驱动板后分别核对四轮正反转。测试普通油门路径与执行器测试功能时应区分其控制来源。
6. 地面手动差速可以先核对轮序与极性。地面速度和角速度闭环还需要实际轮距、速度及控制参数。大机的 C610 轮速闭环参数不适用于中机。

## 上电后机臂自行回位

厂家指令表第 16–18 项区分了工作模式 PMOD 和开机模式 PCSM。在厂家上位机分别查询左右舵机 `#001PCSM!`、`#002PCSM!`。模式 1 上电到启动位置（默认 1500），模式 2 在有效角度范围内保持上电时的实际位置，模式 3 上电释力。选用模式 2 时，分别写 `#001PCSM2!`、`#002PCSM2!`，确认应答后断电再上电并读回模式。支撑机臂并放在已标定的陆地位进行冷启动验证。

飞控在启动时查询位置和工作模式。用 `medium_hybrid status` 比较左右位置与各自的陆地端点。两侧都在容差内并持续有效回读后，预期状态为 2（陆地）。若初始位置在两组端点之间，状态可为 3（未知）；满足变形条件时，拨杆切换可从未知状态请求已标定的目标位。

SP-15D 诊断包 `damiao_dm-fc01_medium-sp15-diag.px4` 在 `medium_hybrid status` 中显示累计 UART 计数。间隔 2 秒取两次结果。queries 为完整写入串口驱动的查询数，rx_bytes 为应用实际读到的字节数。echoes 为查询格式的回显，late 为与当前查询相符、但处理时已超过或达到 20 ms 的完整回复，positions 和 modes 分别为已接受的位置和模式回复。last 显示最近一条缓冲区能容纳的完整帧。诊断包 SHA-256 为 `23e91a7137a8ad61521b3d7f2aacb42e48b3b2d115a5616a757284bd27651c60`。

## 软件验证

在仓库根目录先构建中机目标，再运行主机回归。测试复用固件状态机、串口收发器、动力路由和生成的 uORB 消息定义。Linux 伪终端模拟两只舵机的串行应答。

```sh
make damiao_dm-fc01_medium > /tmp/dm-fc01-medium.log 2>&1
c++ -std=c++14 -O1 -Wall -Wextra -Werror -fsanitize=undefined -D__EXPORT= \
  -Iplatforms/common -Ibuild/damiao_dm-fc01_medium \
  src/modules/medium_hybrid/test/ArmBusTest.cpp src/modules/medium_hybrid/Sp15Bus.cpp \
  -lutil -o /tmp/dm-fc01-arm-test
/tmp/dm-fc01-arm-test
```

本次核验了发布标签、编译进镜像的版本字符串，以及包内的机架参数和串口启动脚本。固件包解压后的应用镜像与 .bin 逐字节相同。双臂在台架上的实际到位、车轮极性、四路并发坏帧率和飞行性能仍需实物验证。

轮驱回归用飞控的波形生成代码和 Lite 生产接收器交叉验证，覆盖两种线速、全部 2001 个指令及四路解锁、换向、失联恢复。可在中机仓库根目录复现，将 `LITE` 指向驱动板 Lite 源目录。

```sh
LITE=/mnt/e/hardware/DCMotorDriver/firmware/Lite
cc -std=c11 -Wall -Wextra -Werror -fsanitize=undefined -I"$LITE/include" -c "$LITE/src/dshot_frame.c" -o /tmp/lite-rx.o
c++ -std=c++14 -Wall -Wextra -Werror -fsanitize=undefined -Isrc -I"$LITE/include" src/modules/medium_hybrid/test/LiteWheelTest.cpp /tmp/lite-rx.o -o /tmp/lite-rx-test
/tmp/lite-rx-test
```

## 第二阶段固件与 30 cm 降落收臂

烧录文件为 `build/damiao_dm-fc01_medium/damiao_dm-fc01_medium-stage2-morph-flip.px4`。中机从仿真分支 `feat/amphibious-morph-flip-v1.18` 的 `498d6e39` 移植了变形起降和翻滚。板号为 7140，机架为 22003。软件回归、ARM 交叉编译和包内配置检查已完成，整机传感器、带载舵机和飞行验证待做。

| 项目 | 中机配置 |
|---|---|
| 降落折叠完成目标 | `MORPH_END_RNG=0.30` m，以 SDAM 光学窗口到地面的垂直距离计。控制器依据实测臂角、下降速度和折叠速率提前启动。|
| 高度源 | `SENS_SDAM_CFG=103`，TELEM3 / UART4 / `/dev/ttyS3`，921600 8N1。量程 0.20–20 m，窗口离地安装高度需实测。模块需 3.3 V 供电、上电时 GPIO 下拉、TX/RX 交叉和共地。|
| 臂角 | 两个 SP-15D 使用已有独立端点标定。展开 0°，折叠 45°，`MORPH_LIFT=0.78539816` rad。|
| 功能选择 | 默认 `MORPH_MODE=0`，CH7 继续控制地面上锁变形。启用变形起降需 `CA_AIRFRAME=16`、`MORPH_MODE=2`，保存并重启。起降指令为 `commander morph_takeoff`、`commander morph_land`，前者会请求解锁。启用后普通导航起降也会按条件进入变形流程。|
| 翻滚输入 | 默认 `MC_FLIP_AUX=0`。1–6 选择已映射的 RC AUX，7 对应 QGC 自定义 Flip 按钮。进入要求机臂展开、下视距离有效且达到 `MC_FLIP_MIN_ALT`。中机固件默认值为 3.0 m，Commander 准入下限为 2.5 m。|

用 `sdam status`、`listener distance_sensor` 检查回包和距离，用 `listener morph_arm_feedback` 检查两臂的角度及 `valid_mask=3`。已有参数优先于固件默认值。若 `param show MORPH_END_RNG` 显示旧值，执行 `param set MORPH_END_RNG 0.30` 和 `param save`。

启用分配器 16 后，核对 QGC 中四个旋翼的位置（机体前、右、下为正，单位 m）。若旧机曾单独保存 `CA_ROTOR*_P*`，参数中的旧值仍然生效。中机沿用确认的仿真安装位置及一期旋翼转向系数，物理输出对应关系仍须核对。

| 旋翼 | 位置 | X | Y | Z |
|---|---|---:|---:|---:|
| 1 | 右前 | 0.1131835 | 0.095340 | 0.003153 |
| 2 | 左后 | -0.1068165 | -0.097564 | 0.003153 |
| 3 | 左前 | 0.1131835 | -0.097564 | 0.003153 |
| 4 | 右后 | -0.1068165 | 0.095340 | 0.003153 |

以 0.25 m/s 恒速下降、理想舵机跟踪运行中机状态机回归，0.675 m 开始最终折叠，0.300 m 时目标到 45°。实机应使用日志中的 `distance_sensor`、`morph_arm_feedback`、`morph_arm_setpoint` 对照实际完成高度。

烧录包 SHA-256 为 `319f4b3f41ccb65ec959025a85017a559a5ecade2431b490e0022d36724dd545`。

## SDAM 5 cm 近距调试版

烧录 `damiao_dm-fc01_medium-stage2-sdam-5cm.px4`，SHA-256 为 `ea8ee216efede35db4464f4e32024d5afbfbd9c31ca2f46192337ba450df3ebf`。驱动接收含端点的 50–20000 mm，并向 uORB 和 MAVLink 发布相同量程。原始值 110 mm 对应 0.110 m；小于 50 mm 的帧仍标记无效。SDAM 手册标称下限为 200 mm，5–20 cm 的精度需用标尺核验。

重启后用 `listener distance_sensor` 查看 `min_distance=0.05000`，QGC MAVLink Inspector 的 `DISTANCE_SENSOR.min_distance` 为 5 cm。
