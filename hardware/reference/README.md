# 带屏参考结构

本目录提供带圆屏、独立翅膀和磁吸头盖的 FreeCAD 结构。它与[黄色前后分壳整机](../print/README.md)共用轮腿骨架，壳件、面部安装方式和紧固件不同。制作黄色小鸡时，请使用[整机互动装配图](../assembly/chick_explode.html)和[外壳安装特写](../assembly/shell.html)。

| 文件 | 用途 |
| --- | --- |
| [整机 STEP](step/chick_assembly.step) · [单件 STEP](step/) | CAD 设计、安装孔和接口尺寸 |
| [带屏结构爆炸图](assembly/screen_explode.html) | 拆分查看带屏结构及紧固件 |
| [零件表](manifest.json) | FreeCAD 零件、密度、安装位置与螺丝规格 |
| [采购清单](bom_purchased.csv) · [打印说明](print/README.md) | 带屏结构使用的零件和装配顺序 |

[动力学模型](../../resources/README.md)以这套结构的质量分布为参考。主页前后壳的几何由[独立脚本](../shell-front-rear/generate.py)生成，按 STL 发布。
