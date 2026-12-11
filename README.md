# merge_pcd

把同一目录里、雷达固定采集的逐帧 PCD 按帧序拼成一个 PCD。各帧已在同一坐标系，时间上不重叠。合并只拼接原始点字节，不降采样、不配准、不按 `tag` 过滤。

不做 rosbag 转 PCD，也不比较 2 分钟和 4 分钟的结果。

## 环境

Ubuntu 22.04，C++17，PCL 1.12。

```bash
sudo apt install build-essential cmake libpcl-dev
cmake -S . -B build
cmake --build build
```

## 用法

```bash
./build/merge_pcd --input data/livox_lidar --output data/livox_lidar.pcd
```

`--input` 和 `--output` 都必填。只读取输入目录直接下层的 `*.pcd`，不进入子目录。文件按扩展名前的最后一段数字升序；没有数字的排在后面。结果写在输入目录同级，程序不另建目录。`--output` 的父目录必须已经存在。

现有 `data/livox_lidar/` 为 1183 帧，合并后：

```text
files: 1183
points: 28392000
fields: x y z intensity tag line
```

`ascii`、`binary`、`binary_compressed` 都可以读，写出为 `DATA binary`。字段（`FIELDS`、`SIZE`、`TYPE`、`COUNT`，含顺序）必须一致，否则退出码为 1，已有输出文件保持不动。帧号有缺号时仍会合并，并多打印一行 `warning: missing frames: ...`。

不要把 `--output` 写成某一帧自己的路径，否则那一帧会被移出并被结果覆盖。

## 测试

```bash
ctest --test-dir build --output-on-failure
```
