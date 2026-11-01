# Local Project Instructions — Remote Maintenance

【人类编写区域】

- 本工作树承接ZEROONE_X6远程日志导出和应用固件更新；禁止更新Bootloader/BOOT/OTP。
- 基线为`feature/testc4-rover-tuning@f3ff97f76322d4c94752109c3b41d861f85ff50b`。
- 原分支及其他Agent工作树不得改写。本地功能分支为`feature/testc4-remote-maintenance`。
- 仅构建`zeroone_x6_hybrid`；保存原两栖、HX、M2006、DDS与MAVLink语义。
- 构建日志重定向，只返回摘要；维护`state/README.md`、`TODO.md`、`LOG.md`。

【客观事实区域】

- 未连接实机：真实IP、USB连线、板上Bootloader身份、吞吐及断电恢复尚待用户验证。
- PX4固件使用`-fno-threadsafe-statics`；跨任务首次构造的函数局部static存在初始化竞争。
- 本仓库NuttX工具链不提供普通`<atomic>`；现有PX4原子封装可用。
- Commander未变化的状态/armed主题按2Hz发布；新鲜度窗口不能小于正常发布节奏加调度余量。
- 新协议见`docs/hybrid/remote-maintenance-agent-contract.zh-CN.md`；维护功能默认关闭。

【项目规范区域】

- 共享维护锁必须常量初始化、锁自由并只增不减；网络失联或服务退出不得清除安全锁。
- 维护准备必须取得Commander解锁线程确认；不能用一次未解锁快照代替并发安全交接。
- 日志身份/续传不能仅凭文件名/大小；必须校验完整内容身份和最终SHA256。
- 更新包哈希与解析必须针对同一次读取的字节，防止NX上传路径被替换造成TOCTOU。
- NX必须先停止并fence所有执行会话；Web按钮/任意随机receipt不构成任务停止证据。
- 写入CRC成功不等于应用或DDS健康；无硬件证据不得报告刷写/飞行验收成功。
- 不允许以force、全片擦除、禁用安全门控、改写BOOT或删除测试解决集成问题。
