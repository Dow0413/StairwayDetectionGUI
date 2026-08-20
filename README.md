# StairwayDetectionGUI — 楼梯检测与可通行区域提取工具

基于 **Qt5 + VTK + PCL** 的交互式点云楼梯检测 GUI 工具。加载室内（多楼层）点云地图后，可以：

- 自动检测楼梯（踏面 / 踢面 / 扶手），并输出分色点云；
- 通过 Z 直方图交互式提取各楼层高度（Extract Floors），并用"液位计"式 Z 标尺在地图上核对（Show Z）；
- 提取地面与可通行区域（地面 + 楼梯），并用盒式裁剪清理噪声区域；
- 将检测结果、可通行区域导出为 PCD。

![GUI](pics/StairDetectionGUI.png)

---

## 目录

1. [环境依赖](#1-环境依赖)
2. [编译](#2-编译)
3. [运行](#3-运行)
4. [界面总览](#4-界面总览)
5. [快速上手：完整工作流](#5-快速上手完整工作流)
6. [功能详解](#6-功能详解)
   - [6.1 加载点云](#61-加载点云)
   - [6.2 参数面板与 Settings.txt](#62-参数面板与-settingstxt)
   - [6.3 楼梯检测（Stair Detection）](#63-楼梯检测stair-detection)
   - [6.4 楼层 Z 值获取（Extract Floors）](#64-楼层-z-值获取extract-floors)
   - [6.5 Z 值可视化核对（Show Z）](#65-z-值可视化核对show-z)
   - [6.6 显示配置（Cloud Config）](#66-显示配置cloud-config)
   - [6.7 地面与可通行区域（Ground）](#67-地面与可通行区域ground)
   - [6.8 盒式裁剪（Box Remove）](#68-盒式裁剪box-remove)
   - [6.9 PCD 导出汇总](#69-pcd-导出汇总)
7. [键盘快捷键](#7-键盘快捷键)
8. [性能与多线程](#8-性能与多线程)
9. [调参建议与常见问题](#9-调参建议与常见问题)

---

## 1. 环境依赖

| 组件 | 要求 | 开发验证环境 |
|---|---|---|
| 操作系统 | Linux (Ubuntu) | Ubuntu (kernel 6.x) |
| 编译器 | 支持 C++14 的 GCC | GCC 13 |
| CMake | ≥ 3.10 | 3.x |
| Qt | Qt5 (Widgets, Core) | Qt 5.15.13 |
| VTK | ≥ 8.x（含 GUISupportQt） | VTK 9.1 |
| PCL | ≥ 1.10（common / io / visualization / filters / features / sample_consensus / segmentation / octree / search / kdtree） | PCL 1.14.0 |
| OpenMP | 可选（强烈建议） | 系统自带 |

Ubuntu 下安装依赖（参考）：

```bash
sudo apt install build-essential cmake qtbase5-dev \
                 libvtk9-dev libpcl-dev libomp-dev
```

> `libpcl-dev` 版本较老（如 1.12）也能编译，只要满足 CMakeLists 中的最低版本要求。

## 2. 编译

```bash
cd StairwayDetectionGUI
mkdir -p build && cd build
cmake ..
make -j          # 或 make -j$(nproc)
```

编译成功后生成可执行文件 `build/pcl_visualizer`。

说明：

- 默认 `CMAKE_BUILD_TYPE=Release`（未指定时自动设置）。
- UI 文件 `src/pclviewer.ui` 与头文件会分别由 `QT5_WRAP_UI` / `QT5_WRAP_CPP` 自动处理，无需手动生成。
- 修改 `src/*.ui` 或 `include/stairs/*.h` 后直接 `make` 即可重新生成对应代码。

## 3. 运行

```bash
cd build
./pcl_visualizer
```

可选环境变量：

| 变量 | 作用 | 默认 |
|---|---|---|
| `STAIR_THREADS` | 楼梯检测算法使用的线程数（见[第 8 节](#8-性能与多线程)） | 机器全部核心 |

```bash
STAIR_THREADS=8 ./pcl_visualizer    # 限制 8 线程
STAIR_THREADS=1 ./pcl_visualizer    # 单线程（调试对比用）
```

程序启动时会从可执行文件同目录读取：

- `Settings.txt` — 参数面板的初始值（见 6.2）；
- `filePos.txt` — 上次打开点云的目录（文件对话框的起始位置，自动维护）。

`examples/` 目录内附带了示例点云（`25_Depth.pcd` 等）可用于快速体验。

## 4. 界面总览

![流程](pics/stairGraph.png)

窗口左侧自上而下分为四个区域：

1. **文件与视图按钮**
   - `Load File` — 加载 PCD；
   - `View Orig` / `Cloud Config` — 查看原始点云 / 显示配置（颜色、透明度、点径、显示降采样）；
   - `Stair Detection` — 一键执行完整检测流程；
   - `Extract Floors` — 楼层 Z 值直方图提取。
2. **算法分步可视化**（Preprocessed / Segmented / Plane Finder 三组）
   - `Region Map` / `Normal Map`：预处理阶段（PRE）与分割阶段（RG）的区域图 / 法线图；
   - `Show step like planes`：平面筛选后的类楼梯平面（候选踏面/踢面）。
3. **结果**
   - `Show Solution` — 显示检测出的楼梯（各部件分色）；
   - `Show Stairs Only` / `Save Stairs PCD` — 仅显示 / 导出楼梯点云。
4. **参数面板（Tab 页）**
   - `Preanalysis` — 预处理参数（降采样、法线估计、鬼点过滤等）；
   - `Segmentation` — 分割参数（Region Growing / Voxel SAC / Split+Merge 三个子页，以及检测输入方式选择）；
   - `Plane finder` — 类楼梯平面筛选参数（平面宽/高/深范围、角度裕度）；
   - `Stair detection` — 楼梯识别参数（步高、步深、平行滤波等）；
   - `Ground` — 地面与可通行区域提取；
   - `Box Remove` — 盒式裁剪。

检测结果颜色约定（全工具通用）：

| 部件 | 颜色 |
|---|---|
| 踢面（riser，楼梯竖面） | 🔴 红色 |
| 踏面（tread，楼梯水平面） | 🔵 蓝色 |
| 扶手（rail） | 🟢 绿色 |
| 地面（ground） | 黑色 |

## 5. 快速上手：完整工作流

一个典型的"从加载到导出"流程：

```text
① Load File          加载 PCD（必要时先用 Cloud Config 调显示，降采样让交互流畅）
② Stair Detection    一键检测；观察终端输出的各阶段耗时与 Stair Treads/Risers 数量
③ Show Solution      查看检测出的楼梯（红=踢面，蓝=踏面，绿=扶手）
④ Extract Floors     直方图取楼层 Z 值 → 复制（加载后即可做，顺序也可提前）
⑤ Ground 页          粘贴 Z 值 → Show Ground / Show Traversable Region
⑥ (可选) Box Remove  盒式裁剪删掉噪声区域
⑦ Save Traversable PCD / Save Stairs PCD / Save Result PCD   导出结果
```

> 如果检测漏了踢面/踏面，先看[第 9 节](#9-调参建议与常见问题)的调参建议，不要急于改算法参数之外的代码。

## 6. 功能详解

### 6.1 加载点云

- 点击 `Load File`，选择 `.pcd` / `.ply`（建议 PCD）。
- 加载后终端会打印 `Loading took: ...` 与点数；上次打开的目录会被记住（`filePos.txt`）。
- 加载后**显示的是原始点云**（`View Orig`）；预处理（Preanalysis）在按下 `Stair Detection` 时作为流程第一步执行。
- 加载后即可使用：`View Orig`、`Cloud Config`、`Extract Floors`、`Stair Detection`；其余按钮（Region Map、Show Solution、Ground、楼梯导出等）在完成一次 `Stair Detection` 后解锁。
- **大点云提示**：如果点数很多（百万级以上），旋转/缩放会卡，请打开 `Cloud Config` 开启"显示降采样"（默认已开，0.02 m 体素）。它只影响显示，检测、保存永远用原始点，见 6.6。

### 6.2 参数面板与 Settings.txt

所有算法参数都在左侧 Tab 页中，修改后**下一次**按下对应执行按钮时生效。

启动时从可执行文件目录的 `Settings.txt` 读取初始值，格式为按控件名组织的纯文本：

```text
DOUBLESPINBOXES
dsResolution 0.01
rgAtAngle 4.0
...
SPINBOXES
kSearch 10
...
CHECKBOXES
dsActive 1
...
COMBOBOX
recInputMode 0
```

修改参数 → 在 GUI 里调好 → 手动把对应值写回 `Settings.txt`，即可固化为你自己的默认配置。没有 `Settings.txt` 时使用程序内置默认值。

各 Tab 主要参数速览：

**Preanalysis（预处理）**

| 参数 | 含义 |
|---|---|
| Downsampling / Resolution / Active | 体素降采样分辨率（m），加速后续所有阶段 |
| Normal Estimation / KSearch | 法线估计的 k 近邻数 |
| Ghost Point Filter / Angle / Active | 鬼点（噪声悬浮点）过滤角度阈值 |
| Point Normal Filter / Angle / Active | 依法线方向的点过滤 |
| Floor Seperation / Active / Angle / Range | 楼层分离开关与参数 |

**Segmentation（分割）** — 子页 `Region Growing` / `Voxel SAC` / `Split + Merge`，另有 `Select method` 下拉框选择检测时的分割方法：

- `Region Growing`：区域生长（BFS，串行）；
- `Voxel SAC`：体素 RANSAC 平面生长；
- `Split & Merge`：分裂-合并；
- `RG + VS` / `RG + VS + SM`：组合模式。

常用项：Min Cluster Size（最小簇大小）、Angle Threshold（法线夹角阈值）、Residual Distance / Max Dist（残差/最大距离）、Curvature（曲率阈值）等。

**Plane finder（类楼梯平面筛选）** — 从分割结果中筛出"长得像踏面/踢面"的平面：

| 参数 | 含义 |
|---|---|
| Angle Margin | 平面法线相对水平/垂直的允许角度裕度（°） |
| Width of Plane Min/Max | 平面宽度范围（m） |
| Height for Risers Min/Max | 踢面高度范围（m，默认 0 ~ 0.24） |
| Depth for Treads Min/Max | 踏面深度范围（m） |

**Stair detection（楼梯识别）** — 把候选平面组合成楼梯：

| 参数 | 含义 |
|---|---|
| Step Height Min/Max | 相邻踏面高差（步高）范围 |
| Step depth Min/Max | 踏面深度（步深）范围 |
| Parallel Filter / Angle | 平行约束与角度阈值 |
| Optimize | 对候选解做优化（更慢更准） |
| Simple Search | 简化搜索 |
| Check Width Overlap | 检查踏面/踢面宽度重叠 |
| Color by parts | 结果按部件分色显示 |

### 6.3 楼梯检测（Stair Detection）

点击左侧 `Stair Detection` 按钮执行**一键完整流程**：

```text
Preanalysis（预处理） → Segmentation（按 Segmentation 页选择的方法）
→ Plane finder（filterSc 类楼梯平面筛选） → Refinement（recognition 楼梯识别）
```

终端输出示例：

```text
Preanalysis took: 0.42
Segmentation took: 3.11
Plane filter took: 0.87
Stair Treads:7
Stair Rises:6
Refinement took: 1.02
Size is: 1
Total time  took: 5.42
```

- `Stair Treads / Stair Rises` 是候选踏面/踢面数量（平面筛选后的输出），`Size is: N` 是最终识别出的楼梯数量，最终解由识别阶段组合得出。
- **每次按下 `Stair Detection` 都会重新执行完整流程**（含预处理），调参后直接重按即可。
- 检测完成后自动显示结果（`Show Solution`），并解锁各分步视图与 Ground / 导出按钮；`Show Stairs Only` 只保留楼梯点，`Save Stairs PCD` 导出。
- 也可以**分步查看中间结果**：`Region Map`（PRE，预处理分段）→ `Region Map`（RG，分割分段）→ `Show step like planes`（候选平面）→ `Show Solution`（最终楼梯），用于定位问题出在哪一阶段。

### 6.4 楼层 Z 值获取（Extract Floors）

用于获得多楼层地图中每层的地面高度 Z（供 Ground 页使用）。

1. 点击 `Extract Floors`（加载点云后即可用，随时可重新打开），弹出直方图窗口：
   - 对**原始点云**按 **0.1 m** 分桶统计 Z 直方图，并绘制 **3 桶滑动平均**（红色曲线）；
   - **左键**点击峰值 → 标记一个楼层 Z（自动吸附到桶中心，虚线紫色标记 + 数值）；
   - **右键**点击标记附近 → 删除该标记；
2. 点击 `OK`：程序对每个选中的 Z 做 **RANSAC 平面精化**（取 Z±0.3 m 切片，平面拟合，要求 |n_z|≥0.9、内点≥20，相邻 <0.1 m 的结果合并），结果以**逗号分隔的 4 位小数**显示在底部文本框，**可直接复制**，例如：

   ```text
   -0.0123, 3.2045, 6.4987
   ```

3. 点击 `Close` 关闭窗口。
4. 把复制到的 Z 值粘贴到 Ground 页的 `Floor heights Z` 输入框，继续 6.7 的地面提取。

> 如果不确定某个峰值对应哪一层，用 6.5 的 Show Z 在地图上直接核对。

### 6.5 Z 值可视化核对（Show Z）

Ground 页 `Show Z` 按钮：以"液位计"方式在地图上核对楼层 Z 值。

- 按下后**视角锁定为水平侧视**（地图平放，只能缩放和绕 Z 轴旋转，不能俯仰），保证 Z 轴在屏幕上始终竖直；
- 每个楼层 Z 画一条**淡紫色横线**穿过地图，右端标注数值；另有一条**淡绿色自由线**可上下移动；
- **↑ / ↓** 移动绿线（步距 0.05 m），**Shift+↑/↓** 微调（0.01 m），实时显示绿线所在 Z 值；
- 绿线所在高度 **±0.05 m** 的点会以**亮红色、更大点径高亮**——像 CT 切层一样直观看到该高度上有什么结构；
- **点击任意紫线/绿线**：选中并自动把视图中心移到该线，方便确认"哪层楼对应哪个 Z"；选中的**紫色楼层线**所在高度（±0.05 m）的点会以**黄色高亮**，与绿线的红色区分开；
- 再次点击按钮（此时显示为 `Hide Z`）恢复之前的自由视角。

用途：直方图取的 Z 不准时，直观读出正确的层高，再手动修正 Ground 页的数值。

### 6.6 显示配置（Cloud Config）

`View Orig` 旁的 `Cloud Config` 按钮，打开非模态对话框，**只影响显示**（检测与保存始终使用原始点云）：

| 配置 | 选项 |
|---|---|
| Color | Original（原色）/ Black（全黑）/ White（全白）/ Height (Z)（按高度蓝→红渐变） |
| Opacity | 滑条或数值框，0.05 ~ 1.0 |
| Display (view only) | **Downsample for display** 开关 + Voxel size（默认开，0.02 m）；Point size（点径 1~10） |

行为约定：

- 所有改动**实时预览**；
- **OK** = 保留当前配置并关闭（成为"已确认配置"，切换各视图时沿用）；
- **Close**（或 Esc、窗口 ×）= **放弃本次所有修改**，恢复到上次按 OK 时的配置；
- 显示降采样只对**超过 80 万点**的大云生效，且取每个体素的第一个点（颜色不做邻域平均，分色结果不失真）。

### 6.7 地面与可通行区域（Ground）

| 参数 / 按钮 | 说明 |
|---|---|
| Floor heights Z | 逗号分隔的楼层高度列表（m），如 `0.0, 3.2, 6.5`（通常来自 Extract Floors） |
| Z tolerance | 楼层 Z 的容差（m），保留 ±tolerance 内的点 |
| Normal max angle | 法线与竖直方向最大夹角（°），剔除墙面等竖直面 |
| Min area | 最小连通区域面积（m²），剔除小碎块 |
| Min density | 最小点密度（pts/m²，0.2 m 网格统计；0 = 关闭），剔除稀疏散点 |
| `Show Ground` | 显示地面（黑色） |
| `Show Traversable Region` | 显示可通行区域 = 地面 + 楼梯（踢面红/踏面蓝/扶手绿） |
| Include rails (green) | 可通行区域是否包含扶手点 |
| `Save Traversable PCD` | 导出可通行区域点云 |
| `Show Z` | 见 6.5 |

提取规则：保留所有位于任一楼层 Z±tolerance 带内、法线朝上（夹角 ≤ max angle）、且落在足够大/足够稠密区域内的点。

### 6.8 盒式裁剪（Box Remove）

用于删除地面/楼梯中的噪声块（如动态障碍物残留、错误检测的部件）：

1. 设置 `Box size X/Y/Z`（盒子尺寸）与 `Move step`（每次按键移动距离）；
2. `Add Box` 添加红色线框盒（初始位于点云质心）；
3. 键盘移动盒子（见[第 7 节](#7-键盘快捷键)）；
4. `Remove Points In Box`：删除盒内的**地面点**；勾选 `Also remove stairs` 时同时删除**楼梯部件点**；
5. 可反复移动盒子、多次删除；
6. `Save Result PCD` 导出当前显示的点云。

> 盒式裁剪只编辑地面/楼梯的工作副本，**原始 PCD 与检测结果不会被修改**；重新点 `Show Ground` 会重新提取并恢复。

### 6.9 PCD 导出汇总

| 按钮 | 位置 | 导出内容 |
|---|---|---|
| `Save Stairs PCD` | 左侧 Results | 检测出的楼梯部件（含扶手与否跟随 Include rails 开关） |
| `Save Traversable PCD` | Ground 页 | 可通行区域（地面 + 楼梯，经盒式裁剪清理后的结果） |
| `Save Result PCD` | Box Remove 页 | 当前视图正在显示的点云 |

均为二进制 PCD（`savePCDFileBinary`），弹窗选择保存路径，自动补 `.pcd` 后缀。

## 7. 键盘快捷键

**3D 视图始终需要焦点**（点击一下视图区域再按键盘）。

| 按键 | 前提 | 功能 |
|---|---|---|
| `↑` / `↓` | Show Z 激活 | 上下移动绿色自由线（0.05 m/次） |
| `Shift+↑` / `Shift+↓` | Show Z 激活 | 微调绿线（0.01 m/次） |
| `W` / `S` | 已 Add Box | 盒子沿 X +/− 移动 |
| `A` / `D` | 已 Add Box | 盒子沿 Y −/+ 移动 |
| `↑` / `↓` | 已 Add Box 且 Show Z 未激活 | 盒子沿 Z +/− 移动 |

> Show Z 激活时方向键优先给绿线；请先 `Hide Z` 再用方向键移盒子。`R` 键是 VTK 自带的 reset camera。

## 8. 性能与多线程

程序已对算法热点做多线程并行（OpenMP）：

- 并行：法线估计（kNN）、区域生长的邻域搜索与散列、平面筛选、识别打分（`getStairScoreNew` / `computeDistanceNew`）、显示着色与地面提取；
- 保持串行（数据依赖强，并行不安全）：区域生长 BFS、Split+Merge 的分裂/合并、图扩展搜索。

线程数由 `STAIR_THREADS` 控制（默认全部核心）：

```bash
STAIR_THREADS=16 ./pcl_visualizer
```

终端的各阶段耗时输出可用于对比不同线程数的加速效果。注意：并行归约会改变浮点累加顺序，结果可能有末位差异，属正常现象。

**显示性能**（交互卡顿请看这里）：

- 大点云请在 `Cloud Config` 保持"显示降采样"开启（默认 0.02 m），显示点数可从数百万降到几十万，旋转/缩放显著变流畅；
- 再卡可以把 Point size 从 5 调小（点越大每帧填充像素越多）；
- 降采样**只作用于显示**，检测与导出永远用原始点云。

## 9. 调参建议与常见问题

**Q：有些踢面（riser）没检测出来？**
按流水线顺序排查，绝大多数能在参数层解决：

1. **Plane finder 的 Height for Risers Min/Max**（首要嫌疑，默认 0~0.24 m）：步高较大的楼梯，把 Max 调高（如 0.30）；
2. Height/Depth/Width 的 Min 是否过大、Angle Margin 是否过小（法线稍斜的平面被拒）；
3. **Segmentation**：分割阶段就没分出该平面 —— 稀疏地图优先用 Region Growing；
4. **Stair detection 的 Step Height Min/Max**：识别阶段步高范围过窄会丢弃候选；
5. 少数情况属于算法内固定阈值（候选配对的距离/角度容差），参数无法覆盖。

**Q：稀疏 / 多楼层地图检测不到楼梯（Size 0）？**
经验：用 **Region Growing** 分割，并把其 Residual/Max Dist（normal_distance_max 类参数）放宽到 **0.25** 左右，能有效隔离出真实楼梯；Voxel SAC 与 Split+Merge 在稀疏地图上容易整体失败。

**Q：界面很卡？**
见[第 8 节](#8-性能与多线程)显示性能部分：确认显示降采样已开、体素合适、点径不要过大。

**Q：`Show Ground` 什么都提取不到？**
检查 `Floor heights Z` 是否填了正确的楼层高度（可先用 Extract Floors + Show Z 核对）、Z tolerance 是否过小、Normal max angle 是否过小。

**Q：导出的 PCD 是降采样后的吗？**
不是。所有导出（Stairs / Traversable / Result）都使用全分辨率点云；降采样只影响屏幕显示。

**Q：`Extract Floors` 点 OK 后显示 No valid floor found？**
所选峰值 ±0.3 m 切片内没有拟合出满足条件的水平面（内点 <20 或 |n_z|<0.9）。换更明显的直方图峰值重试。

---

## 项目结构

```text
StairwayDetectionGUI/
├── CMakeLists.txt
├── README.md
├── examples/                 # 示例点云
├── pics/                     # 文档图片
├── include/stairs/
│   ├── pclviewer.h           # 主窗口
│   ├── floordialog.h         # Extract Floors 直方图 / Cloud Config 对话框
│   ├── preanalysis.h         # 预处理
│   ├── regiongrowing.h       # 区域生长分割
│   ├── voxSAC.h              # 体素 RANSAC 分割
│   ├── splitmerge.h          # 分裂-合并分割
│   ├── planeshape.h          # 类楼梯平面筛选
│   ├── recognition.h         # 楼梯识别
│   ├── Stairs.h / StairVector.h
│   ├── regions.h / segmentPatch.h
│   ├── thread_config.h       # STAIR_THREADS 线程配置
│   └── impl/                 # 模板实现（OpenMP 法线估计等）
└── src/
    ├── main.cpp
    ├── pclviewer.cpp         # 主窗口逻辑（视图、Ground、Box、Show Z 等）
    ├── floordialog.cpp
    ├── preanalysis.cpp / regiongrowing.cpp / voxSAC.cpp / splitmerge.cpp
    ├── planeshape.cpp / recognition.cpp
    ├── Stairs.cpp / StairVector.cpp / regions.cpp / segmentPatch.cpp
    ├── thread_config.cpp
    └── pclviewer.ui          # Qt 界面（绝对布局）
```
