# 训练与评估

在仓库根目录安装 `python -m pip install -e '.[sim,train]'`。环境在 [microchick.simulation.env](../src/microchick/simulation/env.py)，观测与动作映射在 [microchick.policy.spec](../src/microchick/policy/spec.py)，实机复用同一套映射。

下面以 v9 训练环境、100 Hz 教师和骨架模型为例，示范先模仿再做 PPO。输出目录使用新名称，避免覆盖先前的训练记录。

```sh
CHICK_PROFILE=v9 CHICK_BUILD=skeleton python -m training.train \
  --envs 1024 --threads 16 --iters 1500 --teacher config/lqr/teacher_gains.json \
  --bc-iters 100 --out runs/example
bash training/eval_builds.sh runs/example/policy.npz runs/evaluation
```

训练参数和环境设置会写入输出目录。`policy.npz` 是 NumPy 推理权重，`model_*.pt` 用于保存训练状态。上述命令用于展示流程，不能据此复现已发布权重的完整训练历史。

评估会分别对骨架和整机运行指令跟踪、线速度冲击、角速度冲击和延迟测试。查看输出目录中的八个日志和 `done` 或 `failed` 标记。若权重文件不含环境名称，需显式设置，例如 `CHICK_PROFILE=v5 bash training/eval_builds.sh models/v5/policy.npz runs/v5-eval`。评估 v13p4 时使用 `CHICK_PROFILE=v9`。

`tools/analysis/` 提供记录分析、抓地力仿真和 LQR 增益计算。`tools/hardware/` 中有直接操作设备的实验程序，请先阅读各文件的使用说明。部分单项程序从 `MICROCHICK_CAN` 读取 USB2CAN 路径，记录保存在 `state/calib-logs/` 或命令行指定的位置。默认测试不调用实机实验。
