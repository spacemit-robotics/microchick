<h1 align="center">Microchick</h1>

<p align="center">进迭时空（SpacemiT）开源轮腿机器人</p>

<p align="center">
  <img src="docs/assets/stand_34.png" width="34%" alt="小鸡整机前侧渲染图">
  <img src="docs/assets/stand_side.png" width="34%" alt="小鸡整机后侧渲染图">
</p>

<p align="center">
  双轮保持平衡，四连杆腿带动小鸡起跳。<br>
  <strong>实机目前最高达到 4 m/s</strong>（<a href="models/README.md#实机速度与制动限制">短时轮速估算</a>）
</p>

<p align="center">
  <a href="https://spacemit-robotics.github.io/microchick/"><strong>在线仿真</strong></a> ·
  <a href="hardware/print/README.md">3D 打印</a> ·
  <a href="hardware/assembly/README.md">互动装配</a> ·
  <a href="docs/bringup.md">K1 部署</a>
</p>

## K1 快速开始

推荐用 `repo` 同步 [SpacemiT Robotics SDK](https://github.com/spacemit-robotics/manifest)，在 MUSE Pi Pro（K1）上构建。

<details>
<summary>新机准备 · Bianbu 2.3.5</summary>

板端命令使用 root 权限。单仓安装可跳过 `repo` 和 `jq`。

```bash
apt update
apt install -y repo jq git curl python3 python3-pip
/usr/bin/python3 -c 'import numpy' 2>/dev/null || apt install -y python3-numpy
```

</details>

**同步源码**　只拉取应用和 SDK 核心组件。

```bash
mkdir -p spacemit_robot
cd spacemit_robot
repo init -u https://github.com/spacemit-robotics/manifest.git -b main \
  -g core,microchick
repo sync -j4
```

**构建与检查**　自动下载权重和驱动。

```bash
source build/envsetup.sh
lunch k1-muse-pipro-microchick
m

output/rootfs/bin/microchick-check status
```

<details>
<summary>单仓安装 · 不使用 SDK</summary>

```bash
git clone https://github.com/spacemit-robotics/microchick.git
cd microchick

PREFIX=/opt/microchick bash build.sh
/opt/microchick/bin/microchick-check status
```

</details>

首次使用请架空车轮，完成[接线与标定](docs/bringup.md#2-接线和标定)。确认方向正确且显示 `missing: nothing` 后，再启动[手机遥控](docs/bringup.md#3-启动单页遥控)。

<details>
<summary>开发与验证</summary>

[仿真指南](web/README.md) · [控制代码](src/microchick/) · [仿真模型](resources/README.md) · [策略权重](models/README.md) · [训练与评估](training/README.md)

在仓库根目录执行。推荐 Python 3.12，浏览器测试还需要 Node.js 22、npm 和 Chrome 或 Chromium。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[sim,test]'
sh scripts/download_models.sh
python -m pytest -q
sh scripts/prepare_web.sh
sh scripts/test_web.sh
LOCAL=build/k1 bash scripts/deploy_k1.sh
```

最后一条命令只在本地打包，不连接设备。运行 `bash scripts/run_sim.sh` 可在 MuJoCo 中验证实机控制循环。按两次 Enter 进入平衡，方向键行驶，空格归零，`E` 急停，退格键扶起。

</details>

[Apache-2.0](LICENSE) · [第三方声明](NOTICE)
