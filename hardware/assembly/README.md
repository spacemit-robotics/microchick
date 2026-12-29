# Microchick 整机装配

下载 HTML 后用浏览器直接打开。两份文件均包含模型、样式和脚本，可各自离线使用。

| 文件 | 用途 |
| --- | --- |
| [整机互动装配 · 19 步](chick_explode.html) | 查看黄色前后分壳整机。拖动滑块展开零件，点选查看名称。可隐藏外壳、切换紧固件、剖切，或从指定章节连续播放 |
| [外壳安装特写 · 8 步](shell.html) | 查看翼内定位片、前后壳对合、龙骨和鸡冠的螺丝轴线与剖面 |

## 整机安装顺序

| 步骤 | 章节 | 安装检查 |
| --- | --- | --- |
| 01–04 | 底盘 | [铜螺母位置](../wiring/out/inserts.png)。两台髋电机先从内侧固定，再合底盘、安装 IMU |
| 05–06 | 四连杆 | 先装 U 轴连杆和垫片，再装大腿 |
| 07–09 | 车轮 | [骨架安装图](../wiring/out/assembly.png)。在桌面装好左右轮组，再把小腿接到 K、C 轴 |
| 10–13 | 电气 | [电机转接板叠放方向](../wiring/out/boards_layout.png)。先装托板底面的降压板和 USB2CAN，再固定托板、安装 K1 |
| 14–15 | 走线 | [轮电机线束](../wiring/out/leg_route.png)、[髋电机线束](../wiring/out/hip_route.png)和[电源与通信接口](../INTERFACES.md)。保持断电，检查两腿行程 |
| 16–19 | 合壳 | [前后壳装配图](../shell-front-rear/README.md)。确认能直接拔下电池 XT30，再检查 USB、电池线和两翼接缝 |

**[第 12 步 · 托板底面](chick_explode.html#12)**　点「板底特写」，从电池一侧向上看。左后方是给 K1 供电的小降压板，右侧蓝色件是 USB2CAN。退出特写后，拖动进度条看托板如何落到桅杆上。四颗沉头螺丝从顶面拧入，必须先于 K1 安装。

**[第 15 步 · 电源与通信](chick_explode.html#15)**　先拔下电池 XT30。点选 K1 供电、电机供电、髋电机线、CAN 通信或 IMU 数据。每次只突出当前线路的相关部件。橙线表示供电，蓝线表示通信。可拖动进度条复看，或从当前线路连续播放。

**[第 15 步 · 髋电机线](chick_explode.html#15-hip)**　两侧都从 J3507 下方的窗口引出。选[左髋](chick_explode.html#15-left)看蓝线沿机身前侧上行，接左侧板组前端。选[右髋](chick_explode.html#15-right)看紫线从电池右侧上行，接右侧板组后端。选[四束同看](chick_explode.html#15-all)，浅蓝色的两束轮电机线也会显示。转动模型核对插头位置，点「重播本路」从电机端重新观看。

![两侧髋电机走线](../wiring/out/hip_route.png)

电机用一根 XT30 一分四电源线，各分支可以互换。每台电机接一块转接板，标定时按电机 ID 和安装位置核对。第 14 步以轮电机接内层板为例，显示站立时的线束走向。

髋电机线和轮电机线按三维路径绘制，其余线路只表示电气连接关系。小降压板的外形、接头和转接板均为示意，装配时请按实物检查工具空间和线束余量。关闭 WebGL 时仍能查看静态分解图与步骤。

两块黄色定位片各插入一侧翼槽，无需螺母。外壳特写中用绿色突出显示定位片。鸡冠内装两枚铜螺母，底部四颗螺丝拧入龙骨。

## 从源码构建

在仓库根目录使用 Python 3.12、Node.js 22 和 npm 运行以下命令。

```sh
python -m pip install -c hardware/cad/constraints.txt -e '.[cad]'
npm ci --prefix hardware/assembly
python -m hardware.assembly.build --check
```

构建时按三个顶点的索引对三角面排序，保留每个面的顶点绕序。`--check` 在内存中重新生成页面，逐字节比对两个发布文件。需要更新页面时去掉此参数。模型、脚本或依赖有改动时，按以下顺序操作。

1. 修改壳体后先[重新生成并校验打印网格](../shell-front-rear/README.md#从源码重建)，同步 URDF、MJCF 和外观网格。
2. [装配几何](../wiring/wlib.py)读取 [MJCF](../../resources/mjcf/chick.xml) 中的可见零件和七个壳件的安装姿态。[构建脚本](build.py)加入六组紧固件，生成翼内槽和三组螺丝的剖面。孔位变动时检查螺丝轴线与剖面的位置。
3. [整机数据](machine.py)按装配部件选择骨架共用紧固件，复用转接板外形、[轮电机路径](../wiring/leg_route.py)和[髋电机路径](../wiring/body_route.py)。[整机动画](machine.js)定义步骤、移动方向和紧固件安装顺序，[接线与标注](connections.js)定义五路连接和部件名称，[整机模板](machine.html)和[样式表](machine.css)定义布局。
4. 在 [viewer.js](viewer.js) 中修改八步动作、文字或相机，在 [page.html](page.html) 中修改布局。无 WebGL 时使用[静态分解图](../../docs/assets/assembly.png)，造型变化时一并更新。
5. 执行 `python -m hardware.assembly.build` 后，在浏览器检查整机分解、各章动画、定位片特写、三组螺丝的旋入方向和窄屏显示。

展示网格按各零件的包围盒量化，顶点各坐标误差需小于 0.003 mm。打印直接使用 [STL](../shell-front-rear/stl/)。Three.js 与 OrbitControls 的版本由 [npm 锁文件](package-lock.json)固定，构建时将完整 MIT 许可嵌入单文件页面。

## 重绘骨架与接线图

安装上述 Python 依赖和中文字体后执行以下命令。可将环境变量 `MICROCHICK_CJK_FONT` 设为本机中文字体文件路径。

```sh
cd hardware/wiring
python insert_fig.py
python assembly_fig.py
python boards_fig.py
python body_views.py
python views.py
python leg_route.py
python route_fig.py
python body_route.py
python hip_fig.py
```

图和四束电机线的间隙数据输出到 [hardware/wiring/out](../wiring/out/)。核对[螺母数量和采购清单](../bom/bom_purchased.csv)、[转接板摆放和走线](../INTERFACES.md)，并检查机身剖面与两腿活动范围。更新髋线后请重新构建整机 HTML，同步三维路径和无 WebGL 时显示的静态图。图中的轮廓颜色用于区分前后壳。
