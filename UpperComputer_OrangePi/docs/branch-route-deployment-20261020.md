# 2026-10-20：独立分支选路已部署至香橙派

## 网络恢复后的最终独立复核：通过

用户确认IP未变后，电脑无线地址恢复为`10.70.14.147/24`，重新连接`10.70.14.209`成功。已下载原始板端部署报告，并逐项重新读取正式目录19个安装文件的SHA256，全部与部署报告一致；其中16个源码/配置/测试/文档文件也与本机打包源文件一致。备份存在，没有`icar`运行进程，默认`motion_enabled=false`。本次仍未启动车轮，实际入弯效果待用户手动测试。

最终原始证据：`outputs/vehicle-validation-20261020/branch-route-pi-deployment.json`与`branch-route-pi-post-install-verification.json`。下文记录此前的部署和短暂掉线经过。

主机`10.70.14.209`的SSH主机密钥与此前`10.53.78.209`一致，主机名`orangepi5`，架构`aarch64`。本机SSH工具默认地址已更新。

正式目录：`/home/orangepi/icar-competition-20261018/UpperComputer_OrangePi`。

部署前该主机运行文件仍是10月18日版本，没有`icar`进程。此次先在`staging/branch-route-20261020`独立复制、应用16个源码/配置/测试/文档文件，使用Release、YOLO CPU和板端ONNX Runtime原生编译。原生5/5 CTest通过。67帧历史录像复算最大34.061ms，前35帧左右选择中的左转及直行两个候选均有效；完整YOLO与控制器保存视频回放41/41帧有效，最大23.720ms，进入`parking_enter`，无错误，serial_enabled=false、acks=0。

提升脚本持有`.competition-test.lock`并再次确认没有`icar`进程，核对所有活动文件未在编译期间改变，备份到`backups/before-branch-route-20261020`，原子替换16个源文件及3个原生可执行文件。脚本逐项核验19个安装文件哈希，`icar --help`和手动启动脚本的`--check-only`均通过，打印`deployed=true`。未打开实时摄像头或串口，未启动车轮，实车入弯结果未验证。

当前主程序SHA256：`ae5d94ee1c106f5e22b74eb0dce0f8768ae49f6c585bdb87b2ad6bdf24b8a4f0`。

当前配置SHA256：`e546940883462f1555d02c6de19c8db21c6fccbb31f119d74497ec0f4f1142169`。入口舵量上限650→860，入口任务方向增益为1.3；其余配置与部署前一致，包含速度、硬件舵机750/830/910限制和默认motion_enabled=false。

部署成功之后，下载部署JSON及独立重读检查时SSH连接中断；重连10秒超时。此时电脑WLAN地址为`10.61.234.239/16`，给定香橙派地址`10.70.14.209`不可达。不能把中断后的独立复核记为通过。完整部署报告仍位于板端`records/branch-route-deployment-20261020.json`，恢复网络后应首先下载该文件并重新核验活动文件及运行状态，不能重复运行已经完成的提升脚本。

本机保留原生编译日志、原生预验证JSON、视频回放CSV及基于提升脚本已打印结果整理的`outputs/vehicle-validation-20261020/branch-route-pi-deployment-observed.json`。后者不是下载得到的原始板端部署报告。
