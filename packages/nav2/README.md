# Nav2 覆盖层

`install-jazzy-x86_64.tar.gz` 是本轮用于仿真的三个 Nav2 包，适用于 Ubuntu 24.04 x86_64 上的 ROS 2 Jazzy。原构建目录不可用时，启动器用 `prepare.sh` 将它解包到 Ubuntu 用户缓存目录。

`source-revision.txt` 记录上游 Navigation2 提交，`overlay.patch` 与 `added-source.tar.gz` 保存该提交之上的项目差异及新增源码。上游许可随包保存于 `LICENSE`。
