# Microchick · 小鸡轮腿机器人

Microchick 是进迭时空（SpacemiT）开发的双轮足机器人。两台髋电机带动四连杆腿，两台轮电机负责平衡和行驶。MUSE Pi Pro（K1）直接运行 Python 控制程序和 NumPy 策略，无需外接推理设备。

| 前侧 · 眼盖和小嘴 | 后侧 · 出线口和尾巴 |
| :---: | :---: |
| ![前侧视图](docs/assets/stand_34.png) | ![后侧视图](docs/assets/stand_side.png) |

[浏览器仿真](#先跑仿真) · [打印与装配](hardware/print/README.md) · [整机互动装配](hardware/assembly/chick_explode.html) · [外壳安装特写](hardware/assembly/shell.html) · [拼装图源码](hardware/assembly/README.md) · [接线与接口](hardware/INTERFACES.md) · [K1 部署](docs/bringup.md)

**实机目前最高达到 4 m/s**，按 0.1 秒平均轮速折算的 3.97 m/s 取整。0.5 秒平均最高 3.71 m/s。高速松杆制动可能失稳，详见[速度测量方法与制动限制](models/README.md#实机速度与制动限制)。

## 已有实物

整车已装好、四个电机的 ID 已设置时，可以直接在联网的 K1 上安装。以 Bianbu 2.3.5 为例，先进入 root 终端，再执行以下命令。

```bash
sudo -i
apt update && apt install -y git curl python3 python3-pip
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
git clone https://github.com/spacemit-robotics/microchick.git && cd microchick
PREFIX=/opt/microchick bash build.sh
export PATH="/opt/microchick/bin:$PATH"
export CHICK_APP=/opt/microchick/share/microchick
microchick-check status
```

使用源码包时，解压后进入含 `build.sh` 的目录，跳过 `git clone`。构建会下载权重并安装驱动，无需训练或仿真。新开 root 终端后重新执行上面两行 `export`。

首次运行时 `missing:` 会列出待标定项。按[接线和标定](docs/bringup.md#2-接线和标定)逐项检查。方向标定时先把腿拉长再收腿。零位标定时要实际改变腿长，输入尺子的实测值。确认方向正确且显示“标定已完成”（`missing: nothing`）后，再运行 `microchick serve`。网页标定和遥控共用 8080 端口，不能同时运行。

其他安装方式见 [Robotics SDK 构建](docs/bringup.md#sdk-构建)和[从电脑独立部署](docs/bringup.md#独立部署)。

## 先跑仿真

在仓库根目录执行。推荐 Python 3.12，浏览器仿真另需 Node.js 22 和 npm。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[sim,test]'
sh scripts/run_web.sh
```

首次启动会下载并校验仿真所需的三份权重，安装前端依赖并导出场景，随后自动打开浏览器。如果页面没有打开，请在运行脚本的电脑上访问终端显示的地址。

浏览器仿真不连接机器人。用方向键行驶，按 `Q` / `E` 调整高度，按 `B` 切换整机和骨架。

- **跳跃**　常规模式下按 `J` 或点“跳跃”可原地起跳。按住 `W` 或 `S` 再按 `J`，可以前进跳或倒车跳。起跳前会自动减速，落地后按住方向键继续行驶，松开减速。高速模式禁跳。
- **高速行驶**　站稳后按 `2` 选 v13p4，再按住 `Shift + W` 约 6 秒，前进指令会逐渐升到 4 m/s。松键减速，停稳后按 `1` 回到常规 v5。
- **后倒起身**　整机站稳后按 `F`，观察小鸡收腿后倒、尾巴触地、车轮发力起身。按 `T` 可切换慢动作，按 `R` 可直接重置姿态。

松开方向键后，双轮仍会前后微调，让小鸡保持直立。我们会持续优化平衡控制，减小站立时的摆幅，让小鸡在刹停和落地后更快站稳。

[浏览器仿真操作说明](web/README.md) · [站立平衡与仿真数据](web/README.md#站立平衡) · [打包静态站点](web/README.md#打包静态站点)

要验证和实机共用的控制循环、传感器协议、状态机与保护逻辑，运行 `bash scripts/run_sim.sh`。在 MuJoCo 窗口按两次 Enter 进入平衡，方向键行驶，空格归零，E 急停，退格扶起。加 `--build skeleton` 可单独查看骨架。

## 遥控实机

先完成 [K1 部署与标定](docs/bringup.md)。服务启动后，手机和机器人接入同一个可信局域网，打开 `http://<机器人地址>:8080/`。所有策略都在这一页切换。控制程序运行时，只有控制端能在待机状态换策略。旁观端也能急停。控制程序未启动或已经退出时，可先选 LQR 恢复，详见[故障恢复](docs/bringup.md#故障恢复)。

| 页面入口 | 策略 | 用途 |
| --- | --- | --- |
| RL ▾ → v9a | 强化学习，100 Hz | 默认，支持调高和跳跃 |
| RL ▾ → v13p4 · 4 m/s | 强化学习，100 Hz | 高速试跑，需确认制动风险，禁用跳跃 |
| 模仿学习 | v10bc，200 Hz | 锁定髋关节，轮子控制平衡 |
| LQR | skeleton-robot-firm | 锁定髋关节，使用线性反馈控制 |

[查看手机遥控界面](docs/assets/remote.png) · [权重和实测数据](models/README.md) · [电气和机械接口](hardware/INTERFACES.md)

## 制作机器人

按[采购清单](hardware/bom/bom_purchased.csv)准备零件。髋电机为 DM-J3507-2EC，轮电机为 DM-H3510，姿态来自 DM-IMU-L1。四个电机共用一条 CAN 总线。

1. 按[骨架打印说明](hardware/batches/01-skeleton/README.md)制作公差试块和骨架，参照[装配图](hardware/wiring/out/assembly.png)安装电机、托板和电控。
2. [外壳共七件](hardware/shell-front-rear/README.md)。前后壳、两片翼内定位片用同一种黄色，眼盖用黑色，小嘴用橙色。尾巴与后壳一体打印。
3. 下载[整机互动装配图](hardware/assembly/chick_explode.html)，用浏览器离线查看底盘、四连杆、车轮、电气、走线和合壳共 19 步。[外壳安装特写](hardware/assembly/shell.html)单独展示翼内定位片和六颗螺丝的安装方向。断电检查接缝、线束和双腿行程后再标定。

![前后壳、翼内定位片和轮腿骨架](docs/assets/assembly.png)

[仿真模型](resources/README.md)显示同一套外壳。浏览器整机另加了尾部接地碰撞体。质量、摩擦和接触均为仿真参数，实车能否起身仍需实测。

## 开发与验证

| 目录 | 内容 |
| --- | --- |
| [src/microchick](src/microchick/) | 控制循环、驱动、标定、策略、实机遥控与仿真。共用几何参数在 [geometry.py](src/microchick/geometry.py) |
| [config/lqr](config/lqr/) · [models](models/) | 控制增益、权重说明与 SHA-256 校验值 |
| [hardware](hardware/print/README.md) · [resources](resources/README.md) | 打印文件、电气接口和仿真参数 |
| [training](training/README.md) · [tools](tools/) | 训练、评估、记录分析与单项硬件实验 |
| [web](web/README.md) | 独立的浏览器仿真与轨迹对照测试 |
| [scripts](scripts/) · [services](services/) | 下载、启动、测试、K1 部署与 systemd 单元 |
| [tests](tests/) | 无需连接实机的回归测试 |

```sh
sh scripts/download_models.sh
python -m pytest -q
sh scripts/prepare_web.sh
sh scripts/test_web.sh
LOCAL=build/k1 bash scripts/deploy_k1.sh
```

[互动拼装图与接线图的构建说明](hardware/assembly/README.md)列出了重绘命令、依赖版本和中文字体配置。修改外壳后，请先[同步打印模型和仿真外观](hardware/shell-front-rear/README.md#从源码重建)，再生成配图。

页面测试需要 Chrome 或 Chromium，可用 `CHROME` 指定可执行文件。K1 打包测试会在本地生成 `build/k1`，不会连接设备。`state/` 保存单台机器的标定和运行日志，`runs/` 保存训练产物，两者均不纳入版本控制。

代码与结构设计采用 [Apache-2.0](LICENSE)。第三方文件来源见 [NOTICE](NOTICE)。
