# 开发、测试与发布

1. 在现有 GitHub 检出查看 `git status --short --branch` 和 `git log -1`。从核对过的 `origin/main` 在同一目录开任务分支，保留其他改动。
2. 从 [项目地图](ARCHITECTURE.md) 找入口与调用方。触及业务边界先评审。运行产物写到既有运行目录，大型历史材料登记到 Git 外归档。
3. 在 Ubuntu 24.04 或 WSL 运行 `python3 -B -m unittest discover`。这些用例覆盖绑定、准入、报告、轮次、货位与日志读取。用 `python3 -B serve_session.py --help` 验证入口导入。依照 [安装说明](INSTALL.md) 启动仿真，并在有授权时检查 READY、STOP 和收栈。
4. 提交前核对 `git diff --check`、受影响文件、调用方和证据等级。只暂存明确路径并核对暂存差异。提交标题使用 `refactor:`、`fix:`、`docs:` 或 `test:` 加具体动作。
5. 审核通过后在 GitHub `main` 合并。正式版以 `vMAJOR.MINOR.PATCH` 标签标识，更新 [CHANGELOG](CHANGELOG.md) 和 Release 说明，记录两个平台的发布提交和许可差异。

## Gitee 镜像与校验

先读取 GitHub `main` 和 Gitee `master` 的远端提交，从核准的 GitHub 提交生成发布文件清单。Gitee 在自身最新 `master` 历史上同步核准文件，保留核准的 LICENSE 署名差异。按仓库相对路径和 Git blob 内容核对两端，忽略两个平台使用不同对象格式造成的提交与对象 ID 差异。先核验两端发布提交，再由用户授权打标签。Gitee 同步失败时单独重试该端。

## 生成物和 SHA256

运行目录、缓存、日志和证据留在 Git 外。归档保存来源、目标、文件数、字节总数及按相对路径排序的 SHA256。校验目标与来源的路径、大小和逐文件哈希后才移出源文件，恢复时按相同清单验证。跳过目录联接和符号链接。便携发布包的清单放在包外或排除自身。现有冻结清单保留原样。

仓库只提交产品需要的可分发资产、依赖来源、许可和经审阅的版本校验清单。CI 拒绝被忽略的已跟踪路径及超出 10 MiB 的单文件。当前 Nav2 源码和安装压缩包是启动依赖，许可和版本见 [覆盖层说明](packages/nav2/README.md)。


## 使用历史证据

正式源码只在 GitHub 检出开发。从 `origin/main` 创建任务分支前核对当前工作区、暂存区和 worktree。旧克隆、发布暂存与交接快照皆按 **ARCHIVED / READ ONLY / NOT FOR DEVELOPMENT** 管理。档案路径和旧联接见 [治理记录](docs/governance/W2.70.md)。

在正式仓库根目录用 PowerShell 7 运行 `./tools/New-EvidenceWorkspace.ps1 -SourceArchive '<D 盘 W2.70 下的物理归档目录>'`。脚本检查目录祖先的重解析点，拒绝把旧联接作为源参数，并为分析分配唯一的本地空输出目录。

| 路径角色 | 使用规则 |
| --- | --- |
| `SOURCE_ARCHIVE` | D 盘归档原件，用于查阅、校验和恢复 |
| `READ_ONLY_EVIDENCE` | 同一原件是只读输入。分析工具只能打开并读取它 |
| `WORKING_COPY` | 工具需要写入输入树时，先将所需证据复制到这里并核验 |
| `OUTPUT_DIRECTORY` | 每次分析显式指定输出文件落在此目录。历史说明中的归档输出参数需替换 |

分配脚本约束本流程的路径。归档 ACL 写保护仍需独立授权配置，未经约束的旧进程仍可能通过 C 盘联接写入原件。清理仅限本任务创建并确认归属的普通输出目录。检查每层目录的重解析点，禁止递归清理联接及其目标。安全恢复使用空的临时普通目录，比对文件数、字节和 SHA256，再执行离线用例。

## 历史资产迁移标准与架构重构纪律

- 历史资产盘点、清单、预检、复制（默认 dry-run）、SHA256 核验、独立恢复与释放门禁统一使用 `tools/archive_migration.py`（单测 `test_archive_migration.py`），禁止复制与删除耦合、禁止穿透重解析点。
- W2.71 架构重构按 [W2.71-00 架构基线](docs/governance/W2.71-00_ARCHITECTURE_BASELINE.md) 与 [导入 ADR](docs/governance/IMPORT_ARCHITECTURE_DECISION.md) 分批推进（W2.71-01 = P0+P1，W2.71-02 = P2 首批，W2.71-03 = P2 续批/P3）。新代码统一使用仓库根显式包导入（`backend.*`、`modules.*`、`tools.*`），禁止新增 `sys.path` 修改、禁止新增非必要动态加载；每批须通过 `python3 -B tools/check_import_architecture.py` 与 `python3 -B -m unittest discover`。
