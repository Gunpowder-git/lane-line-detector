# 用 OpenCV 检测道路照片中的车道线

<div align="center">
<img alt="C++" src="https://img.shields.io/badge/C%2B%2B-00599C">
<img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-4-blue">
<a href="LICENSE"><img alt="Apache License 2.0" src="https://img.shields.io/badge/License-Apache--2.0-green"></a>
</div>

[编译与运行](#编译与运行) / [查看结果](#查看结果) / [换一张照片](#换一张照片) / [许可](#许可)

这份课程实验从一张道路照片中提取线段，再把属于同一侧的线段拟合成一条直线。结果图中，蓝色细线是霍夫变换找到的线段，红色和黄色粗线分别是拟合出的左、右车道线。

| 输入照片 | 标记结果 |
| --- | --- |
| ![原始道路照片](lane.jpg) | ![车道线标记示例](after%20marking.png) |

## 编译与运行

需要 C++ 编译器和 OpenCV 开发库。仓库里的 `code.cpp` 和 `代码.cpp` 内容相同，编译时只选一个，否则会重复定义 `main`。若已安装 OpenCV 4 且 `pkg-config` 能找到 `opencv4`，在仓库根目录执行以下命令。

```bash
g++ -std=c++17 code.cpp -o lane_detector $(pkg-config --cflags --libs opencv4)
./lane_detector
```

使用 Visual Studio 时，将 `code.cpp` 加入已配置 OpenCV 的项目，把调试工作目录设为 `lane.jpg` 所在目录。程序直接读取工作目录下的同名图片，无需命令行参数。原始实验的文件命名和兼容性说明保留在 [readme.txt](readme.txt) 中。

## 查看结果

终端会分别打印两侧车道线的标准方程 `Ax + By + C = 0`。若某侧没有足够的候选点，会显示 `not found`。程序同时在当前目录写入下列图片。

| 默认文件名 | 保存失败时的备用名 | 内容 |
| --- | --- | --- |
| `canny_result.png` | `canny.png` | 灰度转换、高斯平滑和 Canny 检测后的边缘 |
| `XuanZeQuYuKeShiHua.png` | `roi_vis.png` | 用绿色标出的梯形搜索区域 |
| `JianCeJieGuo.png` | `lane_result.png` | 原图、候选线段和拟合直线 |
| `result.png` | `equations.png` | 左右车道线方程 |

## 换一张照片

在单独的工作目录里放入自己的 `lane.jpg`，从该目录启动程序。先检查绿色梯形是否覆盖路面。若相机高度或视角差异较大，可在 [`apply_roi`](code.cpp) 中调整四个顶点。`fit_lane_line` 按斜率和线段中点筛选候选线段，每侧只拟合一条直线，急弯和遮挡都可能影响结果。

提交参数改进时，请附上可公开使用的测试照片和调整前后的标记图，便于复现。

## 许可

代码采用 [Apache License 2.0](LICENSE)。
