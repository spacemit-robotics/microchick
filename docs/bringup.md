# K1 部署、标定和遥控

推荐在 MUSE Pi Pro（K1）上用 [repo 同步 SDK 并构建](#sdk-构建)。只下载 Microchick 可选[单仓安装](#直接在-k1-上安装)，也可以[从电脑通过 SSH 部署](#独立部署)。三种方式选一种即可。

**断开电池 XT30 后检查接线。** 标定前先[设置四个电机的 ID](../hardware/INTERFACES.md#12-电机总线can)，固定机身，架空车轮，给双腿留足活动空间。更新前先让机器人回到待机并停止旧服务。构建不会启动服务或使能电机。

## 1. 安装运行包

### 新机准备

以下命令适用于联网的 K1（Bianbu 2.3.5、Bash、root 权限）。单仓安装可省略 `repo` 和 `jq`。

```bash
apt update
apt install -y repo jq git curl python3 python3-pip
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
```

运行环境需要 Python 3.10+ 和 NumPy 1.24+。Bianbu 2.3.5 的 `python3-spacemit-ort` 可提供 NumPy 2.5.1。若同时安装 apt 版 1.26.4，Python 会优先加载后者，因此只在导入失败时安装。

### SDK 构建

在 K1 上创建工作区，只同步 `core,microchick` 两组。已有完整 SDK 工作区可直接构建。

```bash
mkdir -p spacemit_robot
cd spacemit_robot
repo init -u https://github.com/spacemit-robotics/manifest.git -b main \
  -g core,microchick
repo sync -j4
```

在 SDK 根目录选择目标并构建。在电脑上构建时只执行到 `m`，将运行包传到 K1 后再检查标定状态。

```bash
source build/envsetup.sh
lunch k1-muse-pipro-microchick
m

output/rootfs/bin/microchick-check status
```

首次构建会下载并校验四份策略权重，把 dm-imu 和 pyserial 安装到应用私有目录。后续构建会复用校验通过的权重。可直接从 `output/rootfs` 运行，接下来按[接线和标定](#2-接线和标定)检查 `missing:` 中的项目。

<details>
<summary>部署到 /opt/microchick 或从电脑传到 K1</summary>

若要脱离工作区运行或配置开机启动，需同时部署 `bin/microchick*` 和 `share/microchick`。在 K1 本机构建时，从 SDK 根目录执行以下命令。

```bash
install -d /opt/microchick/bin /opt/microchick/share
cp -a output/rootfs/bin/microchick{,-check,-run} /opt/microchick/bin/
cp -a output/rootfs/share/microchick /opt/microchick/share/
```

在 Linux 电脑上构建时，先在 K1 上完成[新机准备](#新机准备)，然后在电脑的 SDK 根目录执行以下命令。`k1` 为车载板的 SSH 别名。只在 K1 上运行标定命令。

```bash
tar -C output/rootfs -cf - bin/microchick{,-check,-run} share/microchick |
  ssh k1 'mkdir -p /opt/microchick && tar -xf - -C /opt/microchick'
```

</details>

<details>
<summary>单包开发与离线构建</summary>

在 `application/native/microchick` 下运行 `mm` 更新 `output/staging`。发布前在 SDK 根目录重新执行 `m` 更新 `output/rootfs`。

离线构建需预置 v5、v9a、v10bc 和 v13p4 的[权重](../models/README.md)，并设置 `PIP_NO_INDEX=1`，将 `PIP_FIND_LINKS` 指向包含 [K1 依赖清单](../scripts/k1-requirements.txt)所列通用 wheel 的本地绝对路径。构建不会复制主机上的 NumPy。

</details>

### 直接在 K1 上安装

单仓安装与 SDK 使用同一个构建脚本。使用源码包时，直接在解压后的项目根目录执行第二段。

```bash
git clone https://github.com/spacemit-robotics/microchick.git
cd microchick
```

```bash
PREFIX=/opt/microchick bash build.sh
/opt/microchick/bin/microchick-check status
```

SDK 和单仓安装都将标定文件保存在 `/var/lib/microchick/calib.json`，控制日志保存在 `/var/lib/microchick/front.log`。更新程序会保留这些文件。

### 独立部署

在 K1 上完成[新机准备](#新机准备)后，安装 [dm-imu](https://pypi.org/project/dm-imu/1.0.0/) 和 pyserial。Bianbu 2.3.5 的系统 Python 由发行版管理，`--target` 将依赖装到应用的 `pylib` 目录，无需解除系统保护。

```sh
/usr/bin/python3 -m pip install --upgrade --target "$HOME/microchick/pylib" 'dm-imu==1.0.0' 'pyserial>=3.5'
```

在电脑的 Microchick 仓库根目录运行部署脚本。

```sh
sh scripts/download_models.sh v5 v9a v10bc v13p4
K1=k1 bash scripts/deploy_k1.sh
```

部署脚本先检查板端 Python、NumPy、dm-imu 和 pyserial，缺少依赖时在传输前退出。若需单独提供 pyserial，可设置 `WHEEL=/path/to/pyserial-3.5-py2.py3-none-any.whl`。只想在电脑上检查文件时运行 `LOCAL=build/k1 bash scripts/deploy_k1.sh`，该命令不连接设备，也不包含外部驱动。

独立部署的标定和日志保存在 `~/microchick/state`，更新程序时会保留。

## 2. 接线和标定

后续命令使用短名称。在 K1 上按实际运行位置选一行，将命令目录加入当前终端的 `PATH`。

| 运行位置 | 命令 |
| --- | --- |
| SDK 根目录 | `export PATH="$PWD/output/rootfs/bin:$PATH"` |
| 安装到 `/opt/microchick` | `export PATH="/opt/microchick/bin:$PATH"` |
| SSH 独立部署 | `export PATH="$HOME/microchick/bin:$PATH"` |

`microchick-check status` 只读取标定结果。`calib.json` 只适用于对应的实物。在 `/opt/microchick` 和 `~/microchick` 两种安装目录之间切换前备份原文件，更换传感器、改变安装方向或调整电机零位后重新标定。每台车只运行一套服务。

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
- `webpad` 检查网页遥控。将摇杆依次向前、后、左、右推到底，再松手归零。然后长按“上电”，依次点“急停”“站高”“蹲低”。标定时只检查按键，不使能电机。使用实体手柄时用 `pad` 代替 `webpad`，见下方的手柄启动方式。
- 在 `live` 确认低头时俯仰角（pitch）为正、左侧低时横滚角（roll）为正、前推时轮速为正。按 Ctrl+C 结束 `live`。确认 `status` 显示“标定已完成”（`missing: nothing`），标定缺项或方向不符时先修正。

操作出错时，按终端给出的原因调整，再执行提示的重试命令。已成功保存的标定数据会保留。

## 3. 启动单页遥控

只在隔离的可信局域网内使用遥控。WebSocket 的同源检查不能代替身份验证。完成[标定](#2-接线和标定)后，在同一终端启动服务。

```sh
microchick serve
```

手机打开 `http://<K1 地址>:8080/`，核对所选权重和待机状态。首次使用默认的 v9a，先架空验证上电和急停。落地后扶正，长按上电进入 HOLD，待髋关节到站立角，再长按一次进入 RUN。先验证静止平衡和低速松杆。急停会退出平衡，测试时要防止机身倾倒。

控制程序运行时，只有控制端在 IDLE 时才能切换。点 **RL ▾** 选择 v9a 或 v13p4，模仿学习和 LQR 在旁边。确认切换后等待新的控制程序报告待机。选中高速策略不会自动上电。

**v13p4 高速模式禁用跳跃。** 高速松杆制动可能失稳摔倒。请在封闭空旷场地使用，留足制动距离，详见[速度测量方法与制动限制](../models/README.md#实机速度与制动限制)。软件急停依赖通信和控制循环，现场应能独立断电。

<details>
<summary>使用实体手柄</summary>

完成 `pad` 标定后，单独运行 `microchick-run`，不要同时启动网页服务。根据上面的运行位置选择策略路径。

| 运行位置 | 命令 |
| --- | --- |
| SDK 根目录 | `microchick-run --policy output/rootfs/share/microchick/models/v9a/policy.npz` |
| 安装到 `/opt/microchick` | `microchick-run --policy /opt/microchick/share/microchick/models/v9a/policy.npz` |
| SSH 独立部署 | `microchick-run --policy "$HOME/microchick/models/v9a/policy.npz"` |

</details>

### 开机启动（可选）

先用 Ctrl+C 停止前台进程。SDK 用户先将运行包部署到 `/opt/microchick`。单仓安装和已部署的 SDK 使用以下命令。

```sh
install -m 0644 /opt/microchick/share/microchick/services/chick-front.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable --now chick-front
microchick status
```

SSH 独立部署时，将第一行的源文件改为 `$HOME/microchick/services/chick-front.service`（服务默认使用 `/root/microchick`）。

用 `journalctl -u chick-front -f` 查看服务日志，状态目录中的 `front.log` 记录当前控制进程输出。每次运行的 `logs/run-*.json` 包含参数、策略哈希与列名，配套 `.f32` 为采样数据，`.txt` 为事件记录。更换控制策略会重启控制进程。

## 故障恢复

- 网页提示先运行 `microchick-check status` 时，控制程序已停止自动重试。先按 Ctrl+C 退出前台遥控，或运行 `systemctl stop chick-front` 停止系统服务，释放 8080 端口。完成[接线和标定](#2-接线和标定)后，再运行 `microchick serve` 或 `systemctl start chick-front`。
- 默认权重缺失或控制进程已经退出时，旁观端可以接管。控制端可在同一页选择 LQR，也可在 K1 上运行 `microchick mode lqr`。检查状态目录中的 `front.log`，确认新进程报告待机后再上电。
- 页面每秒发送一次心跳。控制页连续 2.5 秒没有消息，新连接的页面可以取得控制权。策略切换期间仍处理急停和心跳，不缓存或补发驾驶指令。电机控制独立判断失联，0.3 秒无驾驶数据时摇杆归零，2 秒无驾驶数据时按失联处理。
- 超过 1.5 秒没有收到当前控制进程的状态时，服务拒绝行驶和上电指令，仍转发急停。失联时先固定机器人并独立断电，网页无法确认电机是否已经停转。
- 连续失联 15 秒后，服务尝试停止旧进程。确认进程退出后才允许手动恢复常规策略。切到 v13p4 仍需有效的待机状态和高速风险确认。
