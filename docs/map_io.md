# 地图存储、导出和传输

需要恢复会话时请保存地图快照。只想在其他工具中查看几何结果时可以导出 PLY。跨进程同步图层时使用增量块流。

- [获取和恢复快照](#获取和恢复快照)
- [状态校验与所有权](#状态校验与所有权)
- [读写地图与导出文件](#读写地图与导出文件)
- [文件格式与版本兼容](#文件格式与版本兼容)
- [PLY 输出格式](#ply-输出格式)
- [发送和接收图层更新](#发送和接收图层更新)
- [增量传输与确认规则](#增量传输与确认规则)

## 获取和恢复快照

包含 `spacemit_mapping/mapping/state.h`，链接 `spacemit_mapping::mapping`。

```cpp
auto saved = map.Snapshot();
spacemit_mapping::MapSession restored(
    saved.voxel_size_m, saved.kind, saved.pending_capacity);
restored.Restore(saved);
```

示例中的 `map` 是已创建的 `MapSession`。快照独立保存各图层、完整网格、实际距离场、
配置、历史时钟和最近的相机及 LiDAR 观测。输入图像保存为紧密排列的副本，原地图清空后
仍可使用。单独恢复距离场时使用 `DistanceField::Snapshot()` 和 `DistanceField::Restore()`，
其中包含三维层、切片层、实际参数和切片输出高度。

## 状态校验与所有权

- `MapSession::Restore` 要求分辨率和地图种类匹配。先在临时对象中检查配置、重复索引、
  删除标记、网格属性、观测尺寸、标定和变换，全部成功后再替换目标。
- 已有地图保留自己的待处理容量。上例使用保存的容量重建地图，避免改变触发全量同步的阈值。
- `MultiMapSession::Restore` 要求固定模式和距离偏好匹配。任一地图无效时两图都不替换。
  成功后清空调试掩码、叠加图像和最近帧统计，保留两图各自的历史和最近视图。
- 恢复成功后，旧借用和更新票据失效，外部消费者应完整替换本地副本。移动地图保留票据身份，
  `Clear()` 则使旧票据失效。恢复不会重建进程内的票据版本、哈希桶、工作区或接收端状态。
- 自由空间的时钟必须非负。恢复时保留各体素时间、待处理索引或全量标记，
  避免重算未变化的块而改变时间。距离场保留实际参数和最后成功的输出高度，
  直接修改距离场后它们可能与会话配置不同。快照不保证跨平台的后续浮点运算逐位一致。

## 读写地图与导出文件

使用独立模块入口构建，应用链接 `spacemit_mapping::map_io`。以下命令在仓库根目录执行。

```sh
cmake -S modules -B build-io -DCMAKE_BUILD_TYPE=Release \
    -DSPACEMIT_MAPPING_BUILD_MAP_IO=ON
cmake --build build-io --parallel 2
cmake --install build-io --prefix "$PWD/install-io"
```

下面各段 C++ 代码分别在已有单地图会话 `map` 的函数内调用。将对应头文件放在源文件开头。
文件读写使用 `<spacemit_mapping/map_io/archive.h>`。

```cpp
spacemit_mapping::WriteMapFile("scene.rmap", map.Snapshot());
auto archive = spacemit_mapping::ReadMapFile("scene.rmap");
auto restored = spacemit_mapping::MakeMap(std::get<spacemit_mapping::MapState>(archive));
```

双地图使用 `maps.Snapshot()` 保存，读取后取 `MultiMapState` 并调用 `MakeMaps()`。
已有对象可调用 `Restore(state)`，失败保持原地图，成功后旧借用与票据失效。
`MakeMap()` 和 `MakeMaps()` 使用保存的容量和配置。显式 RVV 配置要求恢复目标支持 RVV，
单纯解码载荷无需执行该后端。调用方可以在恢复前明确修改后端，但这属于配置变化。

`EncodeMap()` 和 `DecodeMap()` 处理拥有的字节向量，不访问文件。解码默认限制文件
512 MiB、累计容器存储 1 GiB、块总数 1048576 和单向量 33554432 元素。可传入
`DecodeLimits` 调整。容器预算不包含调用方持有的输入字节或随后构造地图的副本。
无效结构抛出 `std::invalid_argument`，文件系统错误抛出标准异常。

文件格式见 [文件格式与版本兼容](#文件格式与版本兼容)。需要传输图层变化时，
请使用 [增量块流](#发送和接收图层更新)。

### SQLite 地图存储

在启用 `SPACEMIT_MAPPING_BUILD_MAP_IO` 的基础上，额外开启
`-DSPACEMIT_MAPPING_MAP_IO_SQLITE=ON`。包含头文件
`spacemit_mapping/map_io/database.h`，并在应用的 CMake 配置中链接 SQLite 适配模块。

```cmake
find_package(spacemit_mapping_modules CONFIG REQUIRED COMPONENTS map_sqlite)
target_link_libraries(my_app PRIVATE spacemit_mapping::map_sqlite)
```

以下示例将当前地图保存为 `scene` 并读回。

```cpp
spacemit_mapping::WriteMapDatabase("maps.sqlite", "scene", map.Snapshot());
auto stored = spacemit_mapping::ReadMapDatabase("maps.sqlite", "scene");
auto restored = spacemit_mapping::MakeMap(std::get<spacemit_mapping::MapState>(stored));
```

数据库使用表 `spacemit_mapping_archives`。同一数据库可以按名称保存多份单地图或双地图。
写入只替换指定键，失败时回滚。读取以只读方式打开文件，文件不存在时不会创建。
读取同时受 `DecodeLimits` 和 SQLite 长度上限约束。锁冲突时由调用方决定是否重试。

如果旧库使用其他表名，请在首次写入前备份数据库，并在副本中核对
`map_key`、`format_version` 和 `payload` 三列。对于结构一致且格式版本为 1 的地图表，
使用 SQLite 的 `ALTER TABLE` 将其重命名为 `spacemit_mapping_archives`，再按原键读回验证。
若目标表已存在，请先检查两张表中的数据，避免覆盖。库不会自动改名或合并表。

适配器使用 SQLite 3.24 引入的 [UPSERT 语法](https://www.sqlite.org/lang_upsert.html)。
写事务使用 `BEGIN IMMEDIATE`，只修改指定键。读取在同一事务中检查版本、BLOB 类型和长度，
再对完整归档解码。缺键、损坏和锁冲突均报告错误，调用方决定是否重试。

显式指定组件 `map_io` 或 `core` 时不查找 SQLite。请求 `map_sqlite` 或安装了该组件
且未指定组件列表时才需要 SQLite。库由系统提供，许可见 [SQLite 版权说明](https://sqlite.org/copyright.html)。

### PLY 输出示例

使用 PLY 输出时包含 `spacemit_mapping/map_io/ply.h`。

```cpp
spacemit_mapping::WriteSurfacePly("surface.ply", map.GetTsdf());
spacemit_mapping::WriteMeshPly("mesh.ply", map.GetMesh());
spacemit_mapping::WriteDistancePly("distance.ply", map.GetDistanceField().GetLayer());
spacemit_mapping::WriteDistancePly("slice.ply", map.GetDistanceField().Snapshot(), true);
```

网格和距离输出使用已计算的图层，导出前应先调用相应的更新方法。最后一行适用于已生成切片
的距离场。点属性、精度和失败处理见 [PLY 输出格式](#ply-输出格式)。

如果只需要 XYZ 点云，包含 `<spacemit_mapping/map_io/pcd.h>`，使用
`WriteXyzPcd(path, depth_point_map, frame_id)` 从 `DepthPointMap` 导出二进制 PCD。
坐标系名须非空且不含控制字符，目标文件须不存在。导出期间保持点图不变。

## 文件格式与版本兼容

归档格式保存地图的逻辑状态。多字节整数按小端编码，浮点数保留 IEEE 754 binary32
原始位值。平面按已归一化的法向恢复，避免二次归一化改变系数。不记录结构体填充、
指针或进程内票据。其他格式需由调用方先转换成公开状态。

文件头为 32 字节：ASCII `RMAPDATA`（8），版本 u32=1，种类 u8（1 单图/2 双图），
保留 u8[3]=0，载荷长度 u64，校验 u64。校验为 FNV-1a64，初值
14695981039346656037、乘数 1099511628211，依序覆盖前 24 字节及载荷。它用于
意外损坏检测，不提供认证。长度不含头。全部多字节字段为小端。
解码器拒绝其他格式和未知版本。

载荷按公开状态字段顺序编码。标量 bool 严格 0/1、枚举 u8、索引三个 i32、尺寸/
数量 u64。vector 为数量后接元素，array 直接逐元素，optional 为 bool 后接值。
切片带 variant 为 u8（0 水平/1 平面）后接值。标定写尺寸、公开内参/角度及插值
阈值，变换写 9 个旋转 float 和 3 个平移 float。体素块按各公开数组顺序。颜色体素
为 RGB 三 u8 及权重 float，网格为顶点/法向/颜色/三角索引四个 vector。
编码顺序在版本 1 中固定。新增字段需要显式升级版本，不能静默改变布局。

解码检查头、版本、保留位、长度、校验、枚举、布尔及每个数量/剩余字节。
分配前检查配置的文件、累计解码存储、块数和向量元素上限。拒绝截断与多余
尾字节。解码只构建拥有的逻辑载荷。图种/配置/图层一致性及目标后端可用性由
`Restore()` 在临时对象中校验。读取显式 RVV 状态不要求解码主机能执行 RVV。
构造恢复或恢复已有目标失败时，不改变已有地图。

文件先完整编码，再在目标同目录创建独占临时文件，完成写入和关闭后原子改名。
异常清理本次临时文件，已存在目标不受部分写入影响。原子替换不保证断电后数据已持久化。
读取先检查文件大小上限，实际长度变化/读取错误均失败。建议扩展名 `.rmap`。

图层增量另用 [块流格式](#增量传输与确认规则)。

## PLY 输出格式

导出格式为 ASCII PLY 1.0。各块按 XYZ 索引排序，块内按 Z 连续顺序遍历。
使用经典区域设置和 `float` 的 `max_digits10` 精度，保证浮点数往返精度。

| 接口 | 顶点属性及约定 |
| --- | --- |
| `WriteSurfacePly` | `x, y, z, tsdf, weight, red, green, blue`，默认筛选距离表面不超过一个体素且权重至少为 1 的点 |
| `WriteMeshPly` | 坐标和 RGB。第三个参数为 `true` 时在颜色之前写入 `nx, ny, nz`。缺少颜色时使用灰色 180，缺少法向时使用零向量 |
| `WriteDistancePly` | 只写已观测体素的 `x, y, z, distance`。按体素尺寸将平方距离的平方根换算为米，内部距离为负 |

网格保留原块内顶点顺序。每个三角形的 `vertex_indices` 加上该块在输出文件中的顶点偏移。
距离位置默认为体素中心。直接导出 `EsdfLayer` 时可提供输出高度，使用
`DistanceFieldState` 且选择切片时自动采用 `slice_output_m`。

非有限输出、无效网格属性或索引、负平方距离、超出范围的坐标都会导致导出失败。
写入前先检查完整结果，再以同目录临时文件原子替换，错误时保留原文件。
恢复完整地图请使用归档接口，模块不提供 PLY 导入。

## 发送和接收图层更新

包含 `spacemit_mapping/map_io/block_stream.h`，链接 `spacemit_mapping::map_io`。
发送器、接收器和图层访问由调用方同步，不创建网络或融合线程。

```cpp
auto ticket = map.GetPendingUpdates(spacemit_mapping::kFirstExternalMapConsumer);
spacemit_mapping::LayerSender sender(1);  // 独立通道编号
sender.Begin(spacemit_mapping::CaptureLayer(map.GetTsdf(), ticket), 1);
spacemit_mapping::TsdfLayer received(map.GetVoxelSize());
spacemit_mapping::LayerReceiver<spacemit_mapping::TsdfBlock> receiver(received, 1);

while (!sender.IsComplete())
{
    auto packet = sender.Next(65536);
    if (!packet)
        break;  // 增加预算后继续，暂不确认票据。
    receiver.Apply(*packet);
    auto delivered = spacemit_mapping::DecodeLayerChunk(*packet);
    sender.Acknowledge(delivered.transfer, delivered.sequence);
}
if (sender.IsComplete())
    map.Acknowledge(sender.CompletedTicket());
```

示例在同一进程模拟交付。实际传输时，接收端成功应用数据后才返回传输编号和包序号。
每个通道复用同一个发送器和接收器，后续 `Begin()` 使用更大的传输编号。
网络发送、接收及图层访问由调用方协调。

## 增量传输与确认规则

支持 TSDF、占据、颜色、自由空间历史、距离和网格六类图层。三维与切片、前景与背景
分别使用独立的 32 位通道。每个通道使用一个发送器和一个接收器。

### 捕获与确认

- `CaptureLayer(layer, indices)` 复制指定块，空列表产生空批次，缺块产生删除标记。
  `CaptureAll(layer)` 捕获完整图层。`CaptureLayer(layer, ticket)` 按票据选择全量或增量。
  捕获期间同步地图访问，捕获完成后修改原图层不会影响快照。
- 票据只留在发送端。最后一片确认后可通过 `CompletedTicket()` 获取原票据。可给每个
  图层分配独立消费者，也可在所有共享票据的图层送达后统一确认。
- `Begin()` 需要严格递增的非零传输编号，包序号从 0 开始。发送器一次只保留一个待确认包。
  确认丢失时重复调用 `Next()` 得到相同字节。`Acknowledge()` 只接受匹配的传输编号和包序号。
  构包失败不消耗候选块。`Abort()` 不确认票据，未完成的全量传输需要用新编号重新发送全量。
- 接收端检查通道、类型、分辨率和顺序。重复提交最近已接收的相同数据包时，`Apply()`
  返回 `false`。旧包、乱序包或同号不同内容的包会被拒绝。全量更新先暂存，末片成功后
  一次替换。增量逐包应用，分配失败时可能已有部分写入，可重试同一包。
  空全量也需发送一个起止控制包，零预算不会清空接收端。

### 预算与筛选

- 首先发送未发布块，再按 64 位发布批次从早到晚排序，批次相同按 XYZ 排序。编码包总长度
  必须严格小于预算，包含 67 字节的固定开销。体素块和网格块都不能拆分。首块放不下时
  `Next()` 返回空指针，保留待发数据，不跳过大块。
- `BlockQueue` 支持自定义成本回调。没有成本值或被排除的块会从候选中移除。
  `ClearPending()` 保留发布历史，`Reset()` 同时清除历史与候选。
- `StreamFilter` 可排除原点 Z 超过正高度上限的块，或中心超出指定正半径的块。
  接触边界时保留。删除标记仍会发送，过滤已有块不会自动删除接收端的旧副本。
- `StreamRate::ByteBudget(name, mbps, now)` 使用单调时钟，按名称计算累计平均频率。
  初次调用或间隔无效时使用 1 Hz，频率限制为 1 至 100 Hz。负带宽表示不设上限，
  非负带宽按每秒兆比特换算为单次字节预算。

### 块包格式

块包以 `RMAPBLKS` 开头，使用版本 1 的 32 字节封装和校验。类型编号 1 至 6 按上文
顺序。载荷为分辨率 float、通道 u32、transfer/sequence 各 u64，`replacement`、`first` 和 `last`
各 bool、数量 u64，再逐条索引三个 i32、removed bool、非删除时的完整块字段。
空包固定 67 字节。删除标记不携带无意义块数组。体素/网格字段复用已验证的小端编码，
同样限制数量、解码存储和输入长度，拒绝损坏、非法标志和无效网格索引/属性。
