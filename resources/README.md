# Microchick 仿真模型

URDF、MuJoCo 和浏览器显示[黄色前后分壳](../hardware/shell-front-rear/README.md)。五个打印文件组成七个外观零件。`full` 模式显示所有外壳零件，`skeleton` 模式隐藏这七件并切换至骨架动力学参数。

外观网格在 MuJoCo 中不参与碰撞，也不计入质量。质量、惯量与碰撞模型采用[带屏参考结构](../hardware/reference/README.md)的参数，以保持训练、评估和部署前验证使用同一套动力学。表中质量是仿真值。前后壳的可见模型省略了参考结构中合并示意电源开关与降压板的方块，降压板接法见[电气接口](../hardware/INTERFACES.md)。训练模型保留原有碰撞体。只有[浏览器仿真](../web/README.md)的整机模式会在导出时为尾巴增加一条横向胶囊碰撞体，轴心位于髋轴后方 120 mm、下方 70 mm，半径 10 mm。仿真不能判定实车后仰起身角度。

| 文件 | 内容 |
| --- | --- |
| `urdf/chick.urdf` | 机器人描述：9 个连杆的惯性、12 个碰撞体、14 个关节（含四连杆闭环的参考坐标系） |
| `mjcf/chick.xml` | MuJoCo 模型：惯量、碰撞体、执行器、IMU 传感器、四连杆闭环约束 |
| `meshes/` | 参考结构网格和以 `cover_` 开头的五份打印网格，单位毫米，导入时缩放到米 |
| `mass_props.json` | 整机总质量、站立质心、各关节限值 / 阻尼 / 摩擦 / 电枢、各连杆质量与质心 |
| `drop_skeleton.json` | 26 个外壳 / 外露件的质量和惯量，用于裸骨架（不含外壳）仿真 |
| `rviz/` | RViz 配置 |
| `package.xml` | ROS 2 包描述（`chick_description`） |

## 坐标系和姿态

- 原点：两个髋关节轴线的中点；x 向前，y 向左（左腿在 +y），z 向上，单位米。
- 全部关节为 0 就是站立姿态：髋轴离地 132.5 mm，轮轴在髋轴下方 100 mm。
- 轮半径 32.5 mm、宽 17.7 mm，轮距 161 mm。
- 质量以 `src/microchick/geometry.py` 为准，零件材料密度来自 `hardware/reference/manifest.json`。

| 连杆 | 质量 kg | 说明 |
| --- | --- | --- |
| base_link | 1.07787 | 机身 + 外壳 + 电机定子 + 电池 + 电控，含全部固定件 |
| thigh_l / thigh_r | 0.01824 | 大腿（J3507 转子侧） |
| calf_l / calf_r | 0.10826 | 小腿 + H3510 |
| wheel_l / wheel_r | 0.08499 | 轮毂 + 轮胎 + H3510 转子 |
| link_l / link_r | 0.00733 | 四连杆的细连杆 |
| **合计** | **1.51551** | 站立质心 (−0.01131, 0.00004, −0.01311) m |

## 关节

| 关节 | 类型 | 范围 rad | 力矩 N·m | 速度 rad/s | 阻尼 | 摩擦 | 电枢 kg·m² |
| --- | --- | --- | --- | --- | --- | --- | --- |
| hip_l / hip_r | 主动铰链（位置伺服） | −0.675942 … 0.317202 | 3.0 | 42.15 | 0.01 | 0.02 | 0.0004263 |
| knee_l / knee_r | 被动铰链 | −0.334799 … 0.898802 | — | 100 | 0.002 | 0.005 | 0 |
| shoulder_l / shoulder_r | 被动铰链 | −0.940359 … 0.445842 | — | 100 | 0.002 | 0.005 | 0 |
| wheel_l / wheel_r | 主动连续旋转 | 不限 | 0.45 | 155.77 | 0.0005 | 0.003 | 0 |

每条腿是四连杆：髋电机驱动大腿，膝盖和肩关节被动，细连杆（link）和膝盖之间闭合。
- **MJCF** 用 `<connect>` 等约束闭合（`loop_l` / `loop_r`，`solref="0.002 1"`）。
- **URDF** 不能表达闭环，只给出两对参考坐标系：`loop_*_link` 与 `loop_*_calf` 应重合；合法关节状态由
  [hardware/cad/leg_states.py](../hardware/cad/leg_states.py) 或 `params.leg_pose` 给出。
  关节为 0 是站立姿态（脚轮在髋下 100 mm）。

## 执行器（MJCF）

| 执行器 | 关节 | 控制范围 |
| --- | --- | --- |
| hip_l / hip_r | hip_l / hip_r | ±3 N·m |
| wheel_l / wheel_r | wheel_l / wheel_r | ±0.45 N·m |

MJCF 里的关节上限（42.15 / 155.77 rad/s）来自电机空载转速；实机 H3510 的转矩-转速线在
[src/microchick/simulation/env.py](../src/microchick/simulation/env.py) 里限幅。

## 碰撞体（MJCF，`class="col"`）

| 名称 | 形状 | 尺寸 | 位置 / 备注 |
| --- | --- | --- | --- |
| c_body | 椭球 | 半轴 82.5 × 82.5 × 105 mm | (−15, 0, 25.5) mm；包住机身和外壳 |
| c_calf_l / c_calf_r | 胶囊 | 半径 8 mm，K 到轮轴 122 mm | 小腿内侧轮廓 |
| c_wheel_l / c_wheel_r | 圆柱 | 半径 32.5 mm，半长 8.85 mm | 轴沿 y；`friction="0.9 0.01 0.001"`，`solref="0.004 1"` |

地板 `floor` 摩擦 0.9。其余 `<geom class="v_*">` 只用于显示，`contype=0 conaffinity=0`，不参与碰撞。
碰撞体是包络近似，不是零件网格的精确碰撞。

## 积分与传感器

- 时间步 0.5 ms，`implicitfast`，重力 9.81 m/s²。训练环境用 1 ms 步长（`src/microchick/simulation/env.py`）。
- 传感器：`imu` 站点在 (−3, 0, −42.5) mm；`imu_quat`（四元数）和 `imu_gyro`（角速度）。
- 实机 IMU 方向由标定设置成与机身对齐。

## 重新生成与检查

从仓库根目录执行，需 Linux、FreeCAD 1.1 AppImage 和 ROS 2 Humble 的 check_urdf。

```sh
python -m pip install -e '.[sim,cad]'
FREECAD=/path/to/FreeCAD.AppImage PY=python bash hardware/cad/all.sh
```

[构建脚本](../hardware/cad/all.sh)生成参考结构并检查关节、紧固件和打印方向，随后计算质量参数。最后由 [visuals.py](../hardware/shell-front-rear/visuals.py)将七件前后壳外观装入 URDF 和 MJCF。只更新外观时可单独运行该脚本，附加 `--check` 可核对打印网格和姿态。
