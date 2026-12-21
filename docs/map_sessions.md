# 建图与更新

使用 `spacemit_mapping::mapping` 管理地图。以下示例对应独立模块的 `MapSession`，[应用 SDK](../README.md) 使用 `sdk::Map`。

- [创建单地图会话](#创建单地图会话)
- [会话生命周期与增量更新](#会话生命周期与增量更新)
- [更新自由空间和动态掩码](#更新自由空间和动态掩码)
- [历史记录与动态分流](#历史记录与动态分流)
- [衰减和清理地图](#衰减和清理地图)
- [衰减范围与权重](#衰减范围与权重)
- [同步删除与重算](#同步删除与重算)
- [创建双地图会话](#创建双地图会话)
- [多地图输入路由](#多地图输入路由)

## 创建单地图会话

从独立模块安装目录导入建图组件。以下 CMake 片段假设应用目标名为 `my_app`。

```cmake
find_package(spacemit_mapping_modules CONFIG REQUIRED COMPONENTS mapping)
target_link_libraries(my_app PRIVATE spacemit_mapping::mapping)
```

下例融合一幅深度图并更新自由空间、距离场和网格，无需显示设备或数据库。
完整工程见 `examples/mapping_consumer`。

```cpp
#include <spacemit_mapping/mapping/session.h>
#include <vector>

int main()
{
    using spacemit_mapping::MapKind;
    using spacemit_mapping::MapSession;
    using spacemit_mapping::PinholeCamera;
    MapSession map(0.1F, MapKind::kTsdfWithHistory);
    PinholeCamera camera(40, 30, 35, 35, 20, 15);
    std::vector<float> depth(1200, 1.4F);
    const auto frame = map.IntegrateCamera(
        {depth.data(), depth.size(), 40, 30}, camera, {});
    map.UpdateFreespace(100);  // 毫秒，由调用方提供时间
    const auto distance = map.UpdateDistance();
    const auto mesh = map.UpdateMesh();
    return frame.updated_blocks.empty() || distance.stats.sites == 0 ||
           mesh.processed_blocks.empty();
}
```

体素尺寸和地图种类在构造时固定。选择 `MapKind::kTsdf` 可生成网格和融合颜色，
`kOccupancy` 用于占据概率建图，`kTsdfWithHistory` 还跟踪自由空间历史。
`kNone` 不处理投影、颜色或网格。使用 `IntegrateColor` 可单独更新颜色，
使用 `IntegrateLidar` 或 `IntegratePointcloud` 可融合激光雷达量程图或点云。

距离、网格和历史各自维护待处理集合，调用方可独立设置更新频率。
`UpdateSlice` 支持默认水平带、`HeightBand` 或 `PlaneBand`。
同一会话选择三维或二维距离场后保持该模式，`Clear()` 后可重新选择。
直接写入借用的图层后请调用 `MarkChanged()`，大范围替换时调用 `MarkAll()`。

## 会话生命周期与增量更新

`MapSession` 拥有图层、距离场、网格、融合缓存、参数、历史时钟、最近视图和更新跟踪器。
体素尺寸必须为正且有限。输入图像仅在调用期间借用，`ImageView` 的行跨度以像素元素计。
返回的帧结果和更新票据拥有各自的索引列表。会话可移动且不可复制，移动后原有票据仍有效。

### 会话接口

- 相机/LiDAR/点云融合复用 fusion 及 geometry，包括活动掩码、对齐 RGB 及扫描运动补偿。
  返回分别保留 TSDF/占据统计及拥有数据的可见、更新和颜色块列表，不混淆统计。
- 指定块相机入口仅对占据模式有效，空选择不扩展为全量。其他模式为无操作。
- 相机和 LiDAR 各留存一份紧密排列的最近深度/距离、标定和图层姿态，不保留掩码。
  返回列表与这些缓存不共享可变存储。无投影模式不处理帧，不留存视图。
- 独立颜色/RGB-D 仅在 TSDF 模式处理，其他模式返回空结果。颜色独立更新应通知
  网格消费者，确保颜色改变后网格能够重建。
- TSDF 初建截断为 4 体素。`SetParams` 使用给定参数本身的值，保留地图内容，
  不会自动重建或清空图层。与激活模式相关参数先验证，成功后使消费者获得全量更新。
- 图层访问借用会话内部对象，生命周期不超过会话。访问未启用的图层会抛出 `std::logic_error`。
  通过原始可变层写入后调用者必须明确通知变更。跨层删除应使用会话清理接口。
  所有图层/算法操作由调用者串行协调，跟踪器互斥不表示地图本身支持并发写入。

### 消费者与计算

距离、网格、历史使用互相独立的内部消费者。每次计算先取得版本票据，再从该
票据选择完整域或索引集合，处理成功后才确认该票据。晚于票据的新变化必须保留。
显式全量请求也只确认本次捕获的版本，不取消之后的更新。失败不消费票据。
超过容量后回退到完整域，不丢失尚未处理的块。
计算失败时可保留已处理前缀，因此跟踪器请求全量重算，不取消原未确认变化。

外部消费者编号从 16 开始，使用 `GetPendingUpdates(id)` 获取票据。

1. `ticket.FullUpdate()` 为真时，用 `AllBlockIndices()` 读取所有图层的索引并集，
   包含距离传播和切片输出。接收端须替换旧状态，避免遗漏已删除的块。
2. 增量票据可传入 `layer.CopyUpdates(ticket.GetBlocks())` 复制更新。缺失块包含删除标记。
3. 接收端处理成功后调用 `Acknowledge(ticket)`。失败时保留票据重试。
   确认只清除票据对应版本之前及当时的变化，之后写入同一块的更新仍会保留。

外部消费者还会收到颜色、历史、距离和网格的变化，这些通知不会再次触发同一个内部消费者。

自由空间仅历史模式可更新。时间语义使用已有状态机。视图更新取本会话的最大
融合距离和两倍 TSDF 截断，普通历史更新不做视图过滤。空输入不推进时钟。
历史更新成功后应通知距离消费者，因为源 TSDF 不变时自由空间分类仍可能变化。

距离仅在有投影的模式可计算。会话第一次选择 3D 或 2D 后锁定，不能混用。
参数/部分计算失败后的模式按已选择模式保留，直到清图重置。水平带和斜平面带
分别保存真实参数，避免后续清理使用陈旧水平带。距离与切片的数据均归会话距离场。

网格只在 TSDF 模式处理，其他模式返回空结果。增量 TSDF 角点可被本块及负方向
七个邻块引用，因此展开这八种所属块组合、排序去重并处理存在的输入块。
颜色变化也通知相应网格。不依赖后续几何帧碰巧重建。块坐标展开须检查整数范围。

### 清图与同步清理

`Clear` 同时清除所有已拥有层、算法结果、历史时钟、最近视图、距离模式和待处理
集合，保留配置/模式/分辨率。跟踪器重置，旧票据不能确认新状态。
新票据必须为全量，使低频消费者能清除自己的旧数据。缓存的分配可复用。

按块、球或形状清理地图，标记自由空间及同步删除依赖层的规则见
[同步删除与重算](#同步删除与重算)。多地图模式与输入路由见 [多地图输入路由](#多地图输入路由)。

### 距离场精度限制

有限方向的分块扫描存在历史和遍历依赖，增量距离场可能与清空重建的距离场
不同。两者均不保证任意地图上的精确全局最近站点距离。需要精确欧氏距离的
调用方应单独评估适用范围，不应把重新构建等同于精确求解。

## 更新自由空间和动态掩码

包含 `<spacemit_mapping/mapping/freespace.h>` 和 `<spacemit_mapping/mapping/dynamics.h>`。
下例直接使用图层接口。在融合第一帧后，再次调用更新器时复用同一份 `history` 和 `updater`。

```cpp
spacemit_mapping::TsdfLayer tsdf(0.05F);
spacemit_mapping::FreespaceLayer history(tsdf.GetVoxelSize());
spacemit_mapping::FreespaceUpdater updater;
// 用融合器填充 tsdf 后，按单调递增的毫秒时间更新已有块。
const auto processed = updater.Update(tsdf, tsdf.GetIndices(), 100, history);
```

清图后调用 `ResetClock()` 才能开始新的时间序列。
[保存和恢复地图](map_io.md#获取和恢复快照) 时要同时保留历史层和时钟。

`CameraMapView`/`LidarMapView` 可限制实际观测体素，图像为只读 `ImageView<float>`，
标定/变换按值保存，图像内存必须在调用期间有效，不需要延长到之后的更新。
不能将高置信自由等同于本帧可见，输出状态包含按时间保留的历史。

`DetectDynamics` 以相机深度或 LiDAR 距离、图层变换和之前的自由空间层生成
拥有数据的 `DynamicsFrame`：掩码、RGB 叠加和动态点。调用顺序应先检测，再更新
本帧自由空间。双地图动态模式会自动按此顺序执行。

`CleanMask`、`MaskFromBoxes`、`SplitColor` 和 `SplitDepth` 用于掩码/检测框
分流，公共头为 `spacemit_mapping/mapping/masks.h`。所有像素结果紧密排列且拥有数据，
输入支持行步长。深度分流可使用不同相机标定和外参，会检查附近 5×5 投影的遮挡。
叠加数据属于结果，未引入显示或编码依赖。

具体阈值、算序和失败/无效输入规则见 [历史记录与动态分流](#历史记录与动态分流)。

图层衰减的公共头为 `spacemit_mapping/mapping/decay.h`。

```cpp
spacemit_mapping::TsdfDecayOptions options;
options.set_free_distance = true;
auto decay = spacemit_mapping::DecayLayer(tsdf, options);
auto changes = tsdf.CopyUpdates(decay.updated_blocks);
auto removals = tsdf.CopyUpdates(decay.removed_blocks);  // 删除票据
```

调用者拥有的其他图层不会被此原始图层操作自动清理。同步处理与消费者调度由完整
地图容器承担。`BlockExclusions` 可完整排除块或块原点在球内的块。视图重载可保留
可见体素，图像只在调用期间借用。视图参数的衰减语义与自由空间历史更新不同，
见 [衰减范围与权重](#衰减范围与权重)。衰减复用 fusion 的
标量/RVV 内核，mapping 的导出目标已传递该依赖，不需要用户手工排列静态库。

## 历史记录与动态分流

### 所有权和更新

自由空间更新器只拥有参数和上次成功更新时间。TSDF、自由空间层归调用者。
相机/LiDAR 视图拥有标定和变换值，只借用图像数据，调用结束后不保留引用。
输入图像支持逐行步长。结果拥有紧密排列的像素/点/索引，可独立于输入继续使用。
调用期间需要保持借用数据有效，不支持与同一层的写入并发。

自由空间层和 TSDF 体素边长差必须 `< 1e-4`。空索引在分辨率检查后直接返回，
不检查时间/视图，也不推进时钟。非空请求先检查单调时间、视图及所有源块存在，
然后分配目标块，按输入顺序处理，保留重复索引。缺失源在分配前抛出。
成功处理后才推进全局时钟。失败允许保留已完成前缀和目标分配，不回滚整层。
原时钟保持不变。调用者在恢复部分失败时须处理已写入的层状态。
`ResetClock` 仅重置时钟，不清除层。清图重用须由地图容器同步处理。

### 自由空间状态机

参数默认：占据距离 0.15 米、连续占据保留间隔 200 毫秒、认定自由所需间隔 1000 毫秒、
持续占据重置 2000 毫秒、检查邻域、初始非高置信度。参数时间均非负，占据距离须
正且有限。块内 Z 连续。时间字段为有符号 64 位毫秒。

- 时间戳零表示未初始化。初始化写入当前时间、持续时间零和配置的置信度，
  即使更新掩码为零也执行。本次不再分类。时间零会在下一次仍被视为未初始化。
- 对已初始化且选中的体素，先用旧占据时间判断间隔是否 `<=` 保留阈值，
  若是则累加本次与上次全局更新时间之差，否则持续时间归零。
- TSDF `distance_m[i] <= params.occupancy_distance_m` 时写入当前占据时间，不以权重为前提。
- 临时自由候选要求 `weight > 1e-6`、占据时间非零，且占据时间不晚于
  当前时间减最小自由间隔。保留 NaN 距离/权重的这些比较结果。
- 第二阶段只读本次候选数组：可选 26 邻域必须全部自由，边界只检查本块存在的
  邻居，不跨块。未选中和刚初始化的邻居不是本次自由候选。
- 持续占据时间 `>=` 重置阈值时置信度清零，否则与自由候选做逻辑或。
  未选中体素不执行第二阶段。输入非零置信度在逻辑或后规范成 0/1。

视图掩码使用直接体素中心公式，保留它与相机融合舍入辅助函数的差异。
相机只更新投影在图内、深度正有限、在最大距离内且 `depth-z >= -truncation`
的体素。LiDAR 保留范围投影、双线性/最近退化和截断谓词，不能额外加入相机
深度有效条件。可选最大距离/截断参数须正且有限，未给时使用有限最大 float。
时间运算溢出会抛出 `std::overflow_error`，发生错误的块不会写回。
合法可表示的状态和算序不改变。

### 动态检测

输入深度/距离正且有限才分类。反投影到图层后，坐标乘体素边长倒数再向下取整，
使用负坐标数学整除查找自由空间块。不能改成除以体素大小以免改变边界舍入。
相机反投影保持 `(pixel + 0.5 - center) * depth / focal` 算序。不能复用倒数形式。
LiDAR 正样本即参与，不额外按融合最小距离过滤。

命中块后，高置信度非零即动态，掩码为 255/0。叠加 RGB 为动态红色 255（静态 0），
绿蓝均为 `min(depth * (255/10), 255)` 向零截断。无效样本/缺块保持白色和零掩码。
动态点按行序拥有图层坐标。非有限/超出 32 位体素域的坐标按未分类处理，
为原先未定义的整数转换提供明确行为，不把任意坐标强制夹到地图边缘。

### 掩码与分流

连通清理阈值 `<=0` 时逐像素原样复制，包括非 255 非零字节和奇数尺寸。
正阈值要求偶数宽高：取每个 2×2 左上像素，非零规范成 255，四连通分量小于
`threshold / 4` 的清零，再最近邻上采样。不改成全分辨率八连通或面积重新取整。

检测框闭区间裁剪到图像。倒置/图外框为空。在严格 1 到 10 米内，100 个箱子的
深度直方图按 `99*(depth-1)/9` 向零取整。众数并列取高箱子。箱中心深度使用
`bin*9/99+1`，严格绝对差 `< proximity` 标记 255，多个框取并集。

颜色分流将掩码非零部分送前景、其余送背景，另一侧置黑。叠加仅替换红通道 255。
深度分流允许深度相机和掩码相机不同：按 `(pixel+0.5-center)/focal*depth`
反投影，再变换/投影，建立半径 2 的 5×5 最近深度补丁。
`minimum_depth + params.occlusion_threshold_m < transformed_z` 为被遮挡，等于阈值不遮挡。
默认遮挡阈值 0.25 米，前景/背景无效值均为-1。无效值可由调用者指定任意 float。
无穷输入不选前景。背景保留原样本。叠加灰度为 `clamp(255/20*depth,0,255)`
向零取整，前景红通道 255。NaN 灰度明确定义为 0，保留原输入在深度结果中的 NaN。

### 地图调度关系

MapSession 拥有 TSDF/占据/颜色/自由空间、距离层、网格、融合器和缓存，
显式区分无投影/TSDF/占据/TSDF 加自由空间模式。参数修改不应意外销毁已积累地图。
每类低频消费者使用独立版本票据，仅确认已完成批次。删除、重置、范围清理与
网格角点邻块闭包须同步处理。保留传感器最近视图用于衰减排除，借用输入须复制后
才能留存。动态分流使用前一自由空间状态检测，随后更新背景和前景，顺序由 MultiMapSession 统一调度。
文件保存/加载属于 map_io 接口，不在地图核心中直接引入 SQLite。

## 衰减和清理地图

`MapSessionParams::tsdf_decay` 和 `MapSessionParams::occupancy_decay` 分别配置两种源层。
以下示例中的 `map` 为已融合相机帧的 TSDF 会话。衰减结果区分候选、保留更新和删除索引。
保留的块可按应用频率更新距离和网格，删除的块则立即同步到依赖层。

```cpp
auto params = map.GetParams();
params.tsdf_decay.factor = 0.95F;
params.tsdf_decay.minimum_weight = 0.001F;
map.SetParams(params);
auto decay = map.DecayExcludingLastView(
    spacemit_mapping::ObservationSource::kCamera);
```

最近的相机和 LiDAR 输入分别保存，缺少指定类型的观测时执行普通衰减。
`Decay(exclusions)` 可排除指定块或原点在球内的块。`MapKind::kNone` 没有可衰减的源层。

需要移除整个块时，按索引调用 `EraseBlocks(indices)`，或按球形范围调用
`EraseOutsideSphere({center, radius})`。删除会保留最近输入和历史时钟。
若只需修改 TSDF 体素，请使用 `ClearInsideShapes(shapes)` 或 `MarkUnobservedFree(sphere)`，
随后按需更新距离和网格。

具体同步和失败处理见 [同步删除与重算](#同步删除与重算)。文件保存和渲染分别见
[读写地图与导出文件](map_io.md#读写地图与导出文件) 和 [构建示例与打开设备](rendering.md#构建示例与打开设备)。

## 衰减范围与权重

图层衰减直接写入调用者的 TSDF 或占据层，复用融合模块的标量和 RVV 内核。
返回的列表独立于图层。通过会话调用时，变化会传播到距离、网格、颜色、历史及外部消费者。

`BlockExclusions` 指定完整排除的索引及可选球。球按块**原点**到球心的距离判断，
严格小于半径才排除，不改用块中心或包围盒。非正有限半径表示不启用该球。
所有球参数须有限。排除的块不处理、不删除，也不出现在候选列表。

可选相机/LiDAR 视图限定不衰减的体素，借用图像支持行步长。与自由空间更新不同，
衰减视图的非正最大距离表示不限制，截断可以是任意有限值。省略时使用最大有限
float。显式非有限视图参数拒绝。相机视图要求 Z 正、在距离范围内，投影命中图像，
深度正有限，且 `depth-z >= -truncation`。LiDAR 使用原范围投影/双线性及最近退化，
并要求采样结果正有限，保留它与自由空间视图谓词的差异。所有中心位置按直接公式
计算，不使用相机融合的舍入辅助函数。只有一个视图类型可参与一次调用。

TSDF 默认系数 0.95、最小权重 0.001、自由距离 4 体素、不开启自由距离写回、
删除完全衰减块、后端自动。权重 `< threshold-1e-6` 或视图内的体素不更新，
其余权重为 `fmax(weight*factor,threshold)`。开启自由写回且新权重
`< threshold+1e-6` 时距离改为 `free_distance_vox * voxel_size`。
只要全块没有权重 `>= threshold+1e-6`，即认为完全衰减，包含视图保留的值一起判断。
内嵌 RGB、颜色权重不变。TSDF 按容器顺序处理，保留候选通知的保守含义：
未删除候选均计入 `updated_blocks`，包括被视图完整保留的块。

占据默认自由衰减概率 0.55、占据衰减概率 0.4、目标 0.5、自动后端和删除开启。
非视图体素的连续区间交给 fusion 内核。区间写入前存在
`abs(value-target)>1e-6` 才标记本块变化。是否完全衰减在操作后按全块同一谓词判断，
然后删除或报告变更。NaN 不满足这个严格比较，保留其原有状态/删除语义。
候选和删除/更新列表按 XYZ 顺序。TSDF 与占据的遍历顺序不同，不能随意统一。

`DecayResult::candidate_blocks` 包含本次选择且实际处理的所有块，`removed_blocks`
包含已删除块，`updated_blocks` 不含删除块。它们供 MapSession 组织通知，
不能把占据内核“跨越目标的体素数”当作块实际变更条件。
参数/后端/视图在写入前验证，内存或内核异常允许保留此前完成前缀。
非法参数抛出 `std::invalid_argument`。显式不可用 RVV 时会抛出异常。

## 同步删除与重算

`MapSession` 的清理操作由调用方串行执行，返回的索引列表拥有独立数据。

- `DecayExcludingLastView` 接收 `ObservationSource::kCamera` 或 `ObservationSource::kLidar`，
  使用深拷贝的最近输入，不保留输入掩码。TSDF 按最大融合距离和一倍截断距离筛选，
  占据层按最大距离及截断体素数乘分辨率筛选。普通衰减不会强制全图重算。
- `EraseBlocks` 对输入排序去重，空输入不执行操作。缺失键仍产生幂等删除通知。
  同步删除同键颜色、历史和网格块，并重建本块及负方向七个邻块中仍有输入的网格，
  其他尚未消费的几何和颜色变化保留。
- `EraseOutsideSphere` 只移除投影源中到球心最短距离严格大于半径的块，接触边界的块保留。
  球心坐标和半径必须有限，半径必须大于零。
- `ClearInsideShapes` 只用于 TSDF。体素中心在闭合形状内时，距离和权重置零，
  RGB、颜色权重和独立颜色层不变。空形状列表不执行操作。
- `MarkUnobservedFree` 只用于 TSDF。选择与球严格相交的块后处理整块。
  将权重小于 0.001 的体素距离设为当前截断距离，权重设为 0.1。
  权重等于阈值或为 NaN 时不修改。球心必须有限，半径必须为正且有限。

### 删除后的依赖修正

会话删除后从仍有效源层及当前历史建立临时距离场，成功后移动写回原距离场
对象，保持该对象地址。
3D 使用存活完整域，2D 使用上次成功的真实 HeightBand/PlaneBand，仅保留当前输出
平面，避免旧水平带/旧输出平面的残留。尚未成功计算的距离不凭空产生结果。
普通融合使用增量扫描，仍存在历史依赖。删除时的重建不保证任意场景的精确
全局欧氏距离。

外部消费者收到完整替换票据，应替换旧副本以清除已删除的块和旧切片。
旧票据无法确认后续替换。底层跟踪器的 `ChangeTracker::MarkAll(consumers)` 请求指定
消费者全量更新，无参数的 `MarkAll()` 通知所有已初始化的消费者。距离场修复成功后
只确认修复前取得的距离消费者票据，不取消外部或后续变化。

参数与范围在写入前检查。分配或计算失败时可能留下部分更新，需要保留未确认的变化
并进行全量重算。切片计算失败后保留已选择的二维模式和上次成功的切片参数。

## 创建双地图会话

包含 `spacemit_mapping/mapping/multi_session.h`，链接 `spacemit_mapping::mapping`。
以下示例复用本页单地图示例中的 `depth` 和 `camera`。动态模式须传入毫秒时间戳。
这里使用较小的连通区域阈值来适应 40 × 30 图像，默认阈值为 2000。

```cpp
spacemit_mapping::MultiMapSession maps(
    0.1F, spacemit_mapping::MappingMode::kDynamic);
spacemit_mapping::MultiMapParams routing;
routing.minimum_mask_area = 8;
maps.SetParams(routing);
const auto dual_frame = maps.IntegrateCamera(
    {depth.data(), depth.size(), 40, 30}, camera, {}, 100);
const auto dual_distance = maps.UpdateDistance();
const auto background_mesh = maps.UpdateMesh();
```

`MultiMapSession` 拥有两个 `MapSession`。`GetBackground()`、`GetForeground()` 和最近结果的
访问器返回内部对象的借用引用，需要长期保留时请复制。返回的 `MultiMapFrame` 拥有帧列表。

## 多地图输入路由

构造时通过 `MappingMode` 选择前景和背景。距离偏好由 `DistanceMode::kVolume`、
`kSlice` 或 `kUnset` 指定，分别表示三维、二维切片或关闭距离更新。

| 模式 | 背景 | 前景 |
| --- | --- | --- |
| `kStaticTsdf` | TSDF | 无投影 |
| `kStaticOccupancy` | 占据 | 无投影 |
| `kDynamic` | 带自由空间历史的 TSDF | 动态区域占据 |
| `kHumanTsdf` | TSDF | 人像区域占据 |
| `kHumanOccupancy` | 占据 | 人像区域占据 |

占据统计中的 `updated_voxels` 可能包含增量为零的观测，块列表也包含可见但数值未变化的块。
判断是否存在障碍时，请检查 `log_odds` 或距离场种子。

普通相机或 LiDAR 输入在非动态模式只融合完整背景。人像模式通过 `IntegrateMaskedCamera` 或 `IntegrateCameraBoxes` 提交掩码或检测框。动态模式
必须提供时间：先用上次背景历史检测动态，再融合完整背景、清理动态掩码、按掩码
融合前景占据，最后用原深度/距离和两倍截断视图更新背景历史。不能先更新历史
再检测，不能将掩码应用于完整背景。点云先按 geometry 规则转换（含可选运动补偿）
再进入相同 LiDAR 路径。输入只在调用内借用，返回和留存结果拥有像素/索引/点数据。

显式前景掩码和检测框深度仅在人像模式接受。可用不同深度/掩码相机及明确的
mask_from_depth 变换。先清掩码，再调用既有遮挡分流，将背景深度完整融合。
前景只在背景本次可见源块中融合。空选择必须仍为空，不能回退全量。检测框先按
既定深度众数/邻近阈值生成掩码，再走相同路径。连通清理开关和阈值保留既有语义，
关闭时复制原掩码字节。参数无依赖图像时可预检的非有限/负邻近距离明确拒绝。

普通 RGB 总是完整进入背景，包括动态模式。人像显式 RGB 前景掩码清理后反转进入
TSDF 背景，前景占据颜色为无操作。人像占据背景的该入口直接无操作且不改清掩码
调试状态。`IntegrateColor` 的检测框重载忽略框，按普通 RGB 输入处理。
其他模式显式 RGB 掩码拒绝。对齐 RGB-D 仍可通过拥有的单地图 API 使用。

距离按构造偏好更新两个存在的投影地图，关闭时返回空结果，地平面仅用于 2D。
网格只处理背景，前景占据不产网格。两个地图各自保留版本消费者，不用最近帧
结果替代低频累计。背景/前景访问借用会话内部对象，外部调用者协调串行访问。
配置更新依次应用各单地图的预检/保留状态语义，不承诺双图参数修改的事务回滚。

`Clear()` 清空两图、时钟、最近输入、模式锁和调试结果，保留配置、固定模式/距离
偏好。新外部票据全量替换，旧票据失效。计算失败可留下已完成前缀，各 MapSession
保留未确认的变化。调用失败后，请勿将上一次的调试结果视为本次结果。
