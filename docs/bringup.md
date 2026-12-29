# K1 部署、标定和遥控

整车已装好并按[电机总线说明](../hardware/INTERFACES.md#12-电机总线can)设置了四个电机的 ID 后，推荐[直接在 K1 上安装](#直接在-k1-上安装)。已有 SpacemiT Robotics SDK 的用户可以用 [SDK 构建](#sdk-构建)，也可以从电脑通过 SSH [独立部署](#独立部署)。三种方式选一种即可，都使用预训练权重，无需安装 MuJoCo、PyTorch、Node.js 或 CAD 工具。

以下示例假设板端以 root 登录，SSH 别名为 `k1`。先核对是车上那台设备。K1 系统需提供 `/usr/bin/python3`（3.10 以上）和 NumPy（1.24 以上）。网页可直接控制电机，只在隔离的可信局域网内使用。WebSocket 要求同源且拒绝缺少来源的连接，不能代替登录鉴权。

**先断开电池 XT30 检查接线。** 标定和首次测试前固定机身，给腿和轮子留出活动空间。更新已部署的系统前，先让机器人回到待机并停止旧服务。下列构建和部署命令不会使能电机或启动服务。

## 1. 安装运行包

### 直接在 K1 上安装

在联网的 K1 上打开终端。以下示例适用于 Bianbu 2.3.5，已经是 root 时跳过第一行。

```bash
sudo -i
apt update && apt install -y git curl python3 python3-pip
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
git clone https://github.com/spacemit-robotics/microchick.git && cd microchick
```

Bianbu 2.3.5 上的 `python3-spacemit-ort` 可提供 NumPy 2.5.1。另装 `python3-numpy` 会让 Python 优先加载 apt 的 1.26.4。上面的命令只在导入失败时安装。可用 `/usr/bin/python3 -c 'import numpy; print(numpy.__version__, numpy.__file__)'` 核对版本和路径。

如果使用 ZIP 源码包，跳过 `git clone`，解压后进入包含 `build.sh` 的源码目录。在该目录执行以下命令。

```bash
PREFIX=/opt/microchick bash build.sh
```

脚本下载并校验四份权重，把 dm-imu 和 pyserial 安装到应用私有目录。系统 Python 的包管理保护保持开启。安装成功后，在当前终端和以后每个新开的 root 终端中执行以下命令。

```bash
export PATH="/opt/microchick/bin:$PATH"
export CHICK_APP=/opt/microchick/share/microchick
microchick-check status
```

首次看到 `missing:` 列出待标定项，说明程序已安装。直接继续[接线和标定](#2-接线和标定)。如果新终端找不到命令，也可直接运行 `/opt/microchick/bin/microchick-check status`。

标定文件为 `/var/lib/microchick/calib.json`，运行遥控后的控制日志为 `/var/lib/microchick/front.log`。更新程序会保留这些文件。

### SDK 构建

在已有 SDK 工作区确认存在 `application/native/microchick` 和 `target/k1-muse-pipro-microchick.json`。在空目录可以按需同步：

```bash
repo init -u https://github.com/spacemit-robotics/manifest.git -b main -g core,microchick
repo sync -j4
```

在 SDK 根目录用 Bash 执行：

```bash
source build/envsetup.sh
lunch k1-muse-pipro-microchick
m
```

首次构建会下载并校验四份权重，将锁定哈希的纯 Python 依赖装入应用私有目录。主机上的 NumPy 不会复制到板端。已有权重校验通过时直接复用。离线构建可预置这四份权重，并将 `PIP_NO_INDEX=1` 和 `PIP_FIND_LINKS` 导出到环境中，后者指向含 [K1 依赖清单](../scripts/k1-requirements.txt)所列通用 wheel 的本地绝对路径。单包开发时在应用目录运行 `mm` 可更新 `output/staging`，发布运行目录前在 SDK 根目录重新执行 `m`。

构建结果中的 `bin/microchick*` 和 `share/microchick` 需要一起部署。已在 K1 本机构建时，可在 SDK 根目录执行：

```bash
install -d /opt/microchick/bin /opt/microchick/share
cp -a output/rootfs/bin/microchick{,-check,-run} /opt/microchick/bin/
cp -a output/rootfs/share/microchick /opt/microchick/share/
```

若在 Linux 电脑构建，在电脑的 SDK 根目录用以下命令传输，替代上面的本机复制：

```bash
tar -C output/rootfs -cf - bin/microchick{,-check,-run} share/microchick |
  ssh k1 'mkdir -p /opt/microchick && tar -xf - -C /opt/microchick'
```

在 K1 上先检查运行时依赖。只有导入 NumPy 失败时才需要安装。

```sh
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
```

在 K1 终端选择 SDK 安装目录。每次新开终端重新执行：

```sh
export PATH="/opt/microchick/bin:$PATH"
export CHICK_APP=/opt/microchick/share/microchick
```

SDK 版和直接在 K1 安装的版本都使用 `/var/lib/microchick` 保存标定和日志。继续到[接线和标定](#2-接线和标定)。

### 独立部署

在 K1 上确认已安装 `python3-pip`，再检查 NumPy 并安装 [dm-imu](https://pypi.org/project/dm-imu/1.0.0/) 和 pyserial。Bianbu 2.3.5 的系统 Python 由发行版管理，`--target` 将依赖装到应用的 `pylib` 目录，无需解除系统保护。

```sh
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
/usr/bin/python3 -m pip install --upgrade --target "$HOME/microchick/pylib" 'dm-imu==1.0.0' 'pyserial>=3.5'
```

在电脑的 Microchick 仓库根目录执行：

```sh
sh scripts/download_models.sh v5 v9a v10bc v13p4
K1=k1 bash scripts/deploy_k1.sh
```

部署脚本先检查板端 Python、NumPy、dm-imu 和 pyserial，缺少依赖时在传输前退出。若需单独提供 pyserial，可设置 `WHEEL=/path/to/pyserial-3.5-py2.py3-none-any.whl`。只想在电脑上检查文件时运行 `LOCAL=build/k1 bash scripts/deploy_k1.sh`，该命令不连接设备，也不包含外部驱动。

在 K1 上每次新开终端执行：

```sh
export CHICK_APP="$HOME/microchick"
export PATH="$CHICK_APP/bin:$PATH"
```

独立部署的标定和日志保存在 `~/microchick/state`，更新程序时会保留。

## 2. 接线和标定

先运行 `microchick-check status` 查看缺项。它只读取标定结果，实际标定需按下面的步骤操作。`calib.json` 只适用于对应的实物。在 `/opt/microchick` 和 `~/microchick` 两种安装目录之间切换前备份原文件，更换传感器、改变安装方向或调整电机零位后重新标定。每台车只运行一套服务。

对照[接口说明](../hardware/INTERFACES.md)和[接线图](../hardware/wiring/out/)。四个电机共用 1 Mbps CAN 总线，两端各接 120 Ω 终端电阻。左髋、右髋、左轮、右轮的 ID 依次是 1、2、3、4，Master ID 依次是 0x11、0x12、0x13、0x14。使用 MIT 模式，检查电机通信超时设置，目标约 50 ms。程序读取 PMAX、VMAX、TMAX。超时为零时会拒绝启动。

逐项运行下面的命令，按终端提示操作。标定阶段不使能电机。`webpad` 会临时占用 8080 端口，标定结束前保持正式服务停止。

```sh
microchick-check ports
microchick-check motors
microchick-check latency
microchick-check imu
microchick-check signs
microchick-check zero
microchick-check webpad
microchick-check live
microchick-check status
```

- 检查 USB2CAN、IMU 和四个电机是否应答。IMU 先立直静止，再向前低头 30–60°。需要校正陀螺零偏时，保持静止运行 `microchick-check gyro-cal`。
- `signs` 检查方向。架空车身，确认电机未使能。按提示先把指定的腿拉长，扶稳后按回车记录起点。再把车轮向机身推，收腿约 30°，保持不动并按回车。左右腿分别做一次，再依次将左右车轮向前转约半圈。提示“没检测到动作”时，检查是否已经收到底，重新拉长再试。
- `zero` 标定髋关节零位。按[零位图](../hardware/wiring/out/zero.png)量髋电机轴心到轮轴中心的直线距离。每条腿先调到约 100 mm，再把腿拉到约 140 mm。每次都要先移动腿、扶稳、按回车记录角度，然后保持姿势，用尺子量并输入实际读数（毫米）。**100 和 140 只用于摆姿势，不能照抄。** 两次实测距离至少相差 15 mm。
- `webpad` 检查网页遥控。将摇杆依次向前、后、左、右推到底，再松手归零。然后长按“上电”，依次点“急停”“站高”“蹲低”。标定时只检查按键，不使能电机。使用实体手柄时用 `pad` 代替 `webpad`，控制程序单独运行 `microchick-run --policy "$CHICK_APP/models/v9a/policy.npz"`，不要同时启动网页服务。
- 在 `live` 确认低头时俯仰角（pitch）为正、左侧低时横滚角（roll）为正、前推时轮速为正。按 Ctrl+C 结束 `live`。确认 `status` 显示“标定已完成”（`missing: nothing`），标定缺项或方向不符时先修正。

操作出错时，按终端给出的原因调整，再执行提示的重试命令。已成功保存的标定数据会保留。

## 3. 启动单页遥控

首次可前台运行 `microchick serve`。打开 `http://<K1 地址>:8080/`，核对所选权重和待机状态。首次使用默认的 v9a，先架空验证上电和急停。落地后扶正，长按上电进入 HOLD，待髋关节到站立角，再长按一次进入 RUN。先验证静止平衡和低速松杆。急停会退出平衡，测试时要防止机身倾倒。

控制程序运行时，只有控制端在 IDLE 时才能切换。点 **RL ▾** 选择 v9a 或 v13p4，模仿学习和 LQR 在旁边。确认切换后等待新的控制程序报告待机。选中高速策略不会自动上电。

**v13p4 高速模式禁用跳跃。** 高速松杆制动可能失稳摔倒。请在封闭空旷场地使用，留足制动距离，详见[速度测量方法与制动限制](../models/README.md#实机速度与制动限制)。软件急停依赖通信和控制循环，现场应能独立断电。

前台验证结束后，先用 Ctrl+C 停掉前台进程。需要随系统启动时再安装服务。

```sh
install -m 0644 "$CHICK_APP/services/chick-front.service" /etc/systemd/system/chick-front.service
systemctl daemon-reload
systemctl enable --now chick-front
microchick status
```

`journalctl -u chick-front -f` 查看服务日志，状态目录中的 `front.log` 记录当前控制进程输出。每次运行的 `logs/run-*.json` 包含参数、策略哈希与列名，配套 `.f32` 为采样数据，`.txt` 为事件记录。更换控制策略会重启控制进程。

## 故障恢复

- 网页提示先运行 `microchick-check status` 时，控制程序已停止自动重试。先按 Ctrl+C 退出前台遥控，或运行 `systemctl stop chick-front` 停止系统服务，释放 8080 端口。完成[接线和标定](#2-接线和标定)后，再运行 `microchick serve` 或 `systemctl start chick-front`。
- 默认权重缺失或控制进程已经退出时，旁观端可以接管。控制端可在同一页选择 LQR，也可在 K1 上运行 `microchick mode lqr`。检查状态目录中的 `front.log`，确认新进程报告待机后再上电。
- 页面每秒发送一次心跳。控制页连续 2.5 秒没有消息，新连接的页面可以取得控制权。策略切换期间仍处理急停和心跳，不缓存或补发驾驶指令。电机控制独立判断失联，0.3 秒无驾驶数据时摇杆归零，2 秒无驾驶数据时按失联处理。
- 超过 1.5 秒没有收到当前控制进程的状态时，服务拒绝行驶和上电指令，仍转发急停。失联时先固定机器人并独立断电，网页无法确认电机是否已经停转。
- 连续失联 15 秒后，服务尝试停止旧进程。确认进程退出后才允许手动恢复常规策略。切到 v13p4 仍需有效的待机状态和高速风险确认。
