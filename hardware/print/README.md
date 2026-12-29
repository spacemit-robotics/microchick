# 制作 Microchick

![整机与外壳的装配关系](../../docs/assets/assembly.png)

[采购清单](../bom/bom_purchased.csv) · [骨架安装图](../wiring/out/assembly.png) · [接线与接口](../INTERFACES.md) · [整机互动装配](../assembly/chick_explode.html) · [外壳安装特写](../assembly/shell.html)

打印文件的单位为毫米。导入切片软件时保持原有尺寸和摆放方向。使用 0.4 mm 喷嘴，建议层高 0.20 mm。不同材料和颜色分开打印。

| 部位 | 文件 | 数量 | 材料和颜色 |
| --- | --- | ---: | --- |
| 公差试块 | [孔板和圆环](../batches/01-skeleton/README.md) | 2 | 与底盘相同的 PLA |
| 骨架 | [底盘、托板、腿和轮毂](../batches/01-skeleton/stl/)（03–13） | 11 | PLA |
| 轮胎 | [左右轮胎](../batches/01-skeleton/stl/)（14、15） | 2 | TPU 95A |
| 带鸡冠的前壳 | [front.stl](../shell-front-rear/stl/front.stl) | 1 | 黄色 PLA |
| 带尾巴的后壳 | [rear.stl](../shell-front-rear/stl/rear.stl) | 1 | 黄色 PLA |
| 翼内定位片 | [key.stl](../shell-front-rear/stl/key.stl) | 2 | 黄色 PLA |
| 黑色眼盖 | [eye_x2.stl](../shell-front-rear/stl/eye_x2.stl) | 2 | 黑色 PLA |
| 小嘴 | [beak.stl](../shell-front-rear/stl/beak.stl) | 1 | 橙色 PLA |

## 安装顺序

1. 按[公差表](../batches/01-skeleton/README.md)试装台阶螺丝、热熔铜螺母和电机止口。确认配合后再打印骨架。
2. 按[骨架螺母位置图](../wiring/out/inserts.png)装入 14 枚 M3×4 热熔铜螺母。
3. 两半底盘分开时，先把每台髋电机的 8P 和 3P 线从套筒下方引出，再从内侧向外拧入 M3×8 沉头螺丝，每侧 4 颗。确认螺丝头沉入、线束避开接合面后，用 5 颗 M3×10 圆柱头螺丝和六角螺母合拢底盘。
4. 按[骨架安装图](../wiring/out/assembly.png)安装 IMU、连杆、轮组及转接板。
5. 先固定[托板底面的降压板和 USB2CAN](../assembly/chick_explode.html#12)，从上方拧好托板的四颗沉头螺丝，再装 K1。
6. 拔下电池 XT30，试装线束。确认合壳后仍能从后口直接拔插 XT30，再按[外壳装配图](../shell-front-rear/README.md)安装两枚鸡冠螺母、两块定位片和六颗半圆头螺丝。合壳前检查 USB、供电和电池线。
7. 断电手动检查两条腿和轮子的全行程。按 [K1 部署与标定](../../docs/bringup.md)检查电机方向、零位和急停功能。

整机共 20 件打印件，另有两件公差试块。眼盖和定位片的 STL 均只含一件，切片时分别设为两份。翅膀、尾巴和鸡冠随壳体打印。
