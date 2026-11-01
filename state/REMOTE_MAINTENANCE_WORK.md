# 远程维护开发记录

- 独立工作树：`/home/crocodile/workspaces/px4/worktrees/testc4-remote-maintenance`
- 分支：`feature/testc4-remote-maintenance`
- 起点：`f3ff97f76322d4c94752109c3b41d861f85ff50b`，已与远端核对一致。
- 原工作树及其他 Agent 工作树不修改。
- 实机版本、IP、Bootloader USB 身份及版本尚未在线核验；不执行实机重启或刷写。
- 应用阶段独立 TCP，不增加以太网 MAVLink，不改变现有 DDS 消息。
- 仅现有 USB Bootloader 应用区刷写；禁止 Bootloader/OTP/全片擦除。
- 维护锁跨应用更新保留；退出需显式确认并重启，不在当前进程恢复缓存控制。
- NX 需实现任务暂停/互斥与升级后 DDS 健康验证；网页禁用按钮不构成安全锁。
- 代码、协议、最小NX工具已完成；交接见`docs/hybrid/remote-maintenance-nx-handoff.zh-CN.md`。
- 33项Python测试、两组原生C++测试通过。`make tests`最终177/177通过，
  `/tmp/remote-maint-tests-final.log`；首次全量的`sitl-dataman`超时，单独重跑与最终全量均通过。
- Linux HX8编译遇到基线已有的EAGAIN/EWOULDBLOCK相等导致重复表达式错误，
  用条件编译保留原错误判定语义解决，没有跳过测试或关闭警告。
- `make zeroone_x6_hybrid`通过，提交前FLASH为1,884,060/1,966,080字节。
  提交后再次构建，最终交付hash以`build/remote-maintenance-evidence/release.json`为准。
- 执行系统为本机WSL/Linux；`make tests`使用隔离Windows工具的Linux PATH。
- 本次未连接SSH/NX/实机，也未执行刷写或重启；无在线硬件证据。
- 原分支历史和submodule版本保持，不包含其他工作树改动。新分支按用户授权发布。
- 实现提交2241898c6e已发布；随后的包校验修订使用真实`.px4`验证：完整提交号
  应读取`git_hash`而非描述串`git_identity`；NuttX本板750字节idle stack的向量值
  不保证8字节对齐，只校验SRAM范围及应用区Thumb复位地址，不虚构包格式限制。
- 最终发布提交与固件哈希见本工作树`build/remote-maintenance-evidence/release.json`。
