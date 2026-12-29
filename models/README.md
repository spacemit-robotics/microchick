# 控制策略与实机速度

在仓库根目录运行 `sh scripts/download_models.sh` 下载全部五份权重，或运行 `sh scripts/download_models.sh v13p4` 只下载高速策略。脚本从 [SpacemiT 模型库](https://archive.spacemit.com/spacemit-ai/model_zoo/rl/microchick/) 下载到 `models/<名称>/policy.npz`，逐份核对 [SHA256SUMS](SHA256SUMS) 后才替换本地文件。`CHICK_MODELS_URL` 可指定相同目录结构的镜像。

| 名称 | 输入 | 策略频率 | 用途 |
| --- | ---: | ---: | --- |
| v5 | 19 | 100 Hz | 浏览器常规行驶、基准轨迹对照与底层命令行默认策略 |
| v9a | 21 | 100 Hz | 浏览器跳跃策略、实机遥控默认 RL。先模仿 LQR，再用 PPO 训练 |
| v10bc | 21 | 200 Hz | 模仿学习，髋关节固定 |
| v12c | 21 | 100 Hz | −1 到 2 m/s 的对照实验，供离线测试使用 |
| v13p4 | 21 | 100 Hz | 浏览器仿真和实机遥控的高速策略，指令范围 −1 到 4 m/s，禁用跳跃 |

[推理实现](../src/microchick/policy/spec.py)使用 NumPy 读取 float32 网络。三层隐藏层宽度依次为 256、128、64。输入包括重力方向、角速度、关节角和速度、轮速、指令和上一拍动作。21 维模型增加了前进和偏航位置误差。四个输出分别控制两个髋关节的位置和两个轮子的力矩。

## 实机速度与制动限制

**实机目前最高达到 4 m/s**。使用 v13p4 直行并开启航向保持时，最高指令为 4.00 m/s，连续 0.1 秒轮速折算的平均速度最高为 3.97 m/s，取整为 4 m/s。把窗口放宽到 0.5 秒，最高为 3.71 m/s。这里记录的是轮速估计的短时峰值，未测得持续 4 m/s 的对地速度。

高速松杆制动时，机器人可能打转或摔倒。请在封闭空旷场地使用并预留制动距离。仿真中从 4 m/s 松杆会滑行约 6 m，1.9 m/s 以上的轮阻和采样误差用了外推值，不能据此确定实机制动距离。

## 实机遥控参数

在 8080 遥控页待机状态下选择 **RL ▾ → v13p4 · 4 m/s**，阅读提示并确认。切换只加载策略，仍需手动上电。高速控制进程异常退出后，服务回到常规 RL。预设保存在 [front.py](../src/microchick/teleop/front.py)。

```text
--policy models/v13p4/policy.npz --pitch-trim-deg 2.3
--vx-lim 4:1 --vx-acc 0.7 --vx-brake 1.5 --a-lat 2
--late-wheel-angles --yaw-hold 2
```

[控制配置](../src/microchick/control/config.py)按权重文件的 SHA-256 匹配高速策略，超过 2 m/s 还需启用轮角延迟处理。此模型默认的速度跟随参数为 4 m/s²。实机遥控禁用跳跃，`microchick-run` 也会拒绝将这份权重与 `--jump-key`、`--jump`、`--jump-vmax` 或 `--hip-thrust` 一起使用。

LQR 独立使用 [skeleton-robot-firm.json](../config/lqr/skeleton-robot-firm.json)。各组文件的用途和频率见 [LQR 增益说明](../config/lqr/README.md)，计算方法见 [lqr_design.py](../tools/analysis/lqr_design.py)。
