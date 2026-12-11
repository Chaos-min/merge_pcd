# 合并逐帧 PCD

日期：2026-12-11

## 目标

把同一个目录里、雷达固定采集得到的多帧 PCD 合并成一个 PCD。各帧已经在同一坐标系，时间上不重叠。合并是把点按帧序接在一起。

本工具不做 rosbag 转 PCD，不做 2 分钟与 4 分钟的对比，不做降采样、配准、按 `tag` 过滤，也不补写输入里没有的字段。

## 已确认的输入

`data/livox_lidar/` 中现有 1183 个文件，文件名从 `livox_lidar_0000.pcd` 到 `livox_lidar_1182.pcd`，编号连续。每个文件都是 PCD v0.7、`DATA binary`：

- `FIELDS x y z intensity tag line`
- `SIZE 4 4 4 4 1 1`
- `TYPE F F F F U U`
- `COUNT 1 1 1 1 1 1`
- `WIDTH 24000`
- `HEIGHT 1`
- `VIEWPOINT 0 0 0 1 0 0 0`
- `POINTS 24000`

没有 `timestamp`。每点 18 字节。1183 帧合计 28,392,000 点，点数据约 487.5 MiB。每帧 24000 点与 Livox Avia 单回波 240,000 点/秒、0.1 秒一帧一致，总时长约 118.3 秒。

4 分钟数据尚未放入本仓库。程序按目录工作，不区分 2 分钟和 4 分钟。

## 程序形态

独立命令行，C++17，CMake。在 Ubuntu 22.04 上链接软件源中的 PCL 1.12.1（`libpcl-dev` 的 `pcl_common` 与 `pcl_io`）。不做成 ROS2 节点。

点数据按 PCD 里的紧凑字节记录搬运，使用 `pcl::PCLPointCloud2` 或同等的按 `point_step` 拷贝。不用 `PointXYZ` 这类固定结构体，避免丢掉 `intensity`、`tag`、`line`，也避免把 18 字节的点填充成更大的对齐结构。

依赖安装：

```text
sudo apt install build-essential cmake libpcl-dev
```

构建与运行：

```text
cmake -S . -B build
cmake --build build
./build/merge_pcd --input data/livox_lidar --output data/livox_lidar.pcd
```

## 命令行

```text
merge_pcd --input <目录> --output <文件.pcd>
```

两个参数都必填。`--input` 是包含逐帧 PCD 的目录。`--output` 是合并结果的路径。

## 读入

只读取 `--input` 目录直接下层、文件名以 `.pcd` 结尾的条目，不进入子目录。

排序键是文件名里、扩展名前最后一段连续数字。`livox_lidar_0000.pcd` 的键是 0，`livox_lidar_1182.pcd` 的键是 1182。先按这个数字升序，数字相同再按文件名升序。没有这段数字的文件排在所有有数字的文件之后，并按文件名升序。相同数字不报错。

本次数据的输出路径是 `data/livox_lidar.pcd`，与输入目录 `data/livox_lidar/` 同级，不另建目录。

若 `--output` 的规范路径与某个输入文件相同，先把该文件移出输入列表，再写入结果。这样上一次写在输入目录里的合并文件不会被再次拼进去。移出之后一个 PCD 都没有，则失败。输出路径不要写成某一帧自己的路径，否则那一帧会被移出并被结果覆盖。

`ascii`、`binary`、`binary_compressed` 都可以读。写出统一为 `DATA binary`。PCD v0.7 的 binary 按规范是小端布局，头部没有字节序字段，程序不检查字节序。

## 字段规则

以排序后的第一个文件作为字段定义。之后每个文件的 `FIELDS`、`SIZE`、`TYPE`、`COUNT` 必须与它相同，包括顺序。有任何不同，向标准错误输出两个文件名和两边的字段定义，以退出码 1 结束。此时若目标路径原先不存在，则结束后仍然不存在；若目标路径原先已有文件，则该文件保持不动。

这是唯一的一致性失败条件。点数、存储格式、`VIEWPOINT`、帧号缺号都不因此失败。

`point_step` 由 `SIZE` 与 `COUNT` 决定。字段定义相同，则每点字节数相同。读入后的 `point_step` 若与该定义不一致，视为字段定义不符，同样失败。

## 合并

1. 先得到总点数，再一次分配结果缓冲区。
2. 按排序把每一帧的点字节依次拷入。不逐帧对累积结果做拼接，避免平方级拷贝。
3. 结果为无序点云：`HEIGHT 1`，`WIDTH` 等于总点数，`POINTS` 等于总点数。
4. `VIEWPOINT` 使用第一个文件的值。
5. 点数为 0 的文件保留在计数里，贡献 0 个点。

先把结果写到输出文件同一目录下的临时文件，写完并关闭后，再替换 `--output`。替换之前失败时，删除临时文件，已有的 `--output` 保持不动。除了用户把 `--output` 指到某一帧自身的路径之外，输入目录里的原始帧文件不修改。程序不创建目录。`--output` 的父目录必须已经存在，否则失败。

## 其他失败

以下情况也以退出码 1 结束，且不留下新的输出文件：

- 参数缺失或无法识别
- 输入路径不是目录
- `--output` 的父目录不存在
- 某个 PCD 无法读取
- 头部的点数与点数据的字节数不一致

标准错误输出具体文件名和原因。

## 标准输出

成功时向标准输出打印：

```text
files: <参与合并的文件数>
points: <总点数>
fields: <以空格分隔的字段名>
```

帧号检查只针对带数字后缀的文件。设这些数字的最小值为 `min`、最大值为 `max`。闭区间 `[min, max]` 内缺少的整数，向标准输出追加一行：

```text
warning: missing frames: <升序、逗号分隔的缺号>
```

没有缺号则不打印这一行。缺号只说明中间少了帧，合并仍然成功，退出码为 0。

## 验收

用合成的两帧数据做自动测试，字段与现有 Livox 文件相同（`x y z intensity tag line`，每点 18 字节），点字节由测试填入已知值：

- 合并后的点数等于两帧点数之和
- 字段定义与输入相同
- 结果中第 0 点的 18 字节等于第一帧第 0 点
- 结果中紧随第一帧之后的那个点，等于第二帧第 0 点
- 另两份字段定义不同的 PCD，输出路径事先不存在。程序以退出码 1 结束，该路径仍然不存在

现有数据的手工验收命令：

```text
./build/merge_pcd --input data/livox_lidar --output data/livox_lidar.pcd
```

期望标准输出的前三行是：

```text
files: 1183
points: 28392000
fields: x y z intensity tag line
```

没有 `warning: missing frames` 行。结果文件中第 0 点的 18 字节与 `livox_lidar_0000.pcd` 的第 0 点相同，下标 24000 的点与 `livox_lidar_0001.pcd` 的第 0 点相同。

## 范围之外

- rosbag 或 Livox 驱动到逐帧 PCD 的转换
- 2 分钟与 4 分钟点云的比较、密度统计和可视化
- 体素降采样、坐标变换、按 `tag` 去噪
- 为这批文件补写 `timestamp`
- ROS2 节点、录制时在线累积
