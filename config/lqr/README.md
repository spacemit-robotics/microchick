# LQR 增益

8080 遥控页选择 LQR 时，K1 加载 [skeleton-robot-firm.json](skeleton-robot-firm.json)，控制频率为 200 Hz。[部署脚本](../../scripts/deploy_k1.sh)只复制这一份增益。选择 LQR 无需加载神经网络权重。

| 文件 | 用途 |
| --- | --- |
| `skeleton-robot.json`、`skeleton-robot-stiff1.json` 至 `stiff3` | 与实机预设对照的基准和刚度实验 |
| `skeleton.json`、`skeleton-firm.json`、`skeleton-stiff1.json` 至 `stiff3` | 骨架模型的对照实验 |
| [teacher_gains.json](teacher_gains.json) | [训练示例](../../training/README.md)使用的 100 Hz 教师 |
| [teacher-100hz.json](teacher-100hz.json) | 另一组 100 Hz 教师参数，数值与训练示例不同 |
| [teacher_gains_200.json](teacher_gains_200.json) | 200 Hz 教师参数 |

[教师策略](../../src/microchick/policy/teacher.py)从策略观测计算动作，读取增益时若未指定 `hz` 则使用 100 Hz。训练前确认教师频率与仿真步长匹配。实机预设与教师参数的计算见 [lqr_design.py](../../tools/analysis/lqr_design.py)。
