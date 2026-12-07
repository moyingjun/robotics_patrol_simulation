# W2.70.3-D Windows 全局句柄核查操作指南

本指南用于对三批待释放 C 盘源目录执行**只读、可审计的 Windows 全局句柄核查**。

## 1. 工具核验状态（已实测通过）

- **工具路径**：`D:\Tools\handle64.exe`（同目录另有 `handle.exe`、`handle64a.exe`、`Eula.txt`）
- **文件版本 / 产品版本**：`5.0`
- **数字签名**：`Valid`（签名主体：`CN=Microsoft Corporation, O=Microsoft Corporation, L=Redmond, S=Washington, C=US`）
- **核查脚本**：[Invoke-W2703HandleAudit.ps1](../../../tools/Invoke-W2703HandleAudit.ps1)

## 2. 核查目标范围（严格限定 C 盘源目录）

1. **W2.60 Patrol Manager**：`C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs`
2. **W2.67-17-B**：`C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs`
3. **W2.68.2 single**：`C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single`

> 脚本严格按完整 C 盘路径前缀过滤，不会把 `D:\robotics_patrol_archive`、`D:\毕业设计_归档` 或恢复副本的句柄误报为 C 盘源目录占用；也不会关闭句柄或结束进程。

## 3. 管理员会话执行步骤

1. 以**管理员身份**打开 PowerShell（右键「以管理员身份运行」）。
2. 确认当前会话已获得真实提升令牌：
   ```powershell
   ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
   ```
   输出必须为 `True`。
3. 运行只读核查脚本：
   ```powershell
   cd C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github
   powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\Invoke-W2703HandleAudit.ps1
   ```
4. 查看输出与证据文件：
   - 结构化 JSON 报告与三批原始输出默认保存于 `D:\毕业设计_治理恢复点\W2.70.1\handle-audit\`。
   - **判定规则**：
     - 仅当 `is_admin = true`、工具退出码 `0` 且原始输出明确包含 `No matching handles found.` 时，该批次才判定为 **`HANDLE_VERIFIED`**。
     - 权限不足、工具报错、输出无法识别或存在任何匹配进程句柄时，一律判定为 **`HANDLE_BLOCKED`**（绝不误判为 0 占用）。

## 4. 如需手工逐条复核（只读）

```powershell
D:\Tools\handle64.exe -accepteula -nobanner -a -u "C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs"
D:\Tools\handle64.exe -accepteula -nobanner -a -u "C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs"
D:\Tools\handle64.exe -accepteula -nobanner -a -u "C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single"
```
