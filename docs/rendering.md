# 渲染与显示

本页使用独立算法模块 `spacemit_mapping::rendering`。如需在应用 SDK 中显示快照，
请使用 [SDK 的 Renderer 接口](../src/include/spacemit_mapping.h)。

- [构建示例与打开设备](#构建示例与打开设备)
- [更新场景与图像](#更新场景与图像)
- [渲染线程与缓冲区管理](#渲染线程与缓冲区管理)

## 构建示例与打开设备

根目录的应用 SDK 始终包含渲染。单独构建 `modules/` 时默认关闭渲染。
启用后需要 [图形开发库](algorithms.md#构建选项与依赖)。在仓库根目录运行以下命令。

```sh
cmake -S modules -B build-render -DCMAKE_BUILD_TYPE=Release \
    -DSPACEMIT_MAPPING_BUILD_RENDERING=ON \
    -DSPACEMIT_MAPPING_BUILD_EXAMPLES=ON -DSPACEMIT_MAPPING_BUILD_TESTS=ON
cmake --build build-render --parallel 2 --target spacemit_mapping_rendering_example \
    test_render_scene test_renderer test_render_device
./build-render/spacemit_mapping_rendering_example
ctest --test-dir build-render -R '^rendering\.' --output-on-failure
```

以上示例只生成场景数据，测试也不访问图形设备。需要实机输出时，根据设备选择一种方式。

| 运行方式 | 命令 |
| --- | --- |
| 离屏渲染并导出 DMA-BUF | `./build-render/spacemit_mapping_rendering_example --headless` |
| 在空闲显示设备上输出 | `./build-render/spacemit_mapping_rendering_example --display` |
| 检查离屏渲染 | `./build-render/rendering/test_renderer --headless` |
| 检查图像、回调和缓冲区复用 | `./build-render/rendering/test_render_device` |
| 检查显示和翻页 | `./build-render/rendering/test_renderer --display` |

默认渲染节点为 `/dev/dri/renderD128`，显示节点为 `/dev/dri/card1`，可通过
`RendererOptions` 更改。离屏模式只打开渲染节点。显示模式还需要可用的连接器和
DRM master 权限。如果已有客户端占用显示设备，请使用离屏模式。正常退出时恢复原 CRTC。

安装后，在应用中请求 `find_package(spacemit_mapping_modules CONFIG REQUIRED COMPONENTS rendering)`，
链接 `spacemit_mapping::rendering`。公共头无需包含 GL、EGL 或 DRM 头文件。
完整示例在 `examples/rendering_consumer`。下例假设已有 TSDF 图层 `tsdf_layer` 和
待更新的块索引 `changed_blocks`。在程序入口包含
`<spacemit_mapping/rendering/renderer.h>`，在同一线程执行以下语句。

```cpp
namespace rendering = spacemit_mapping::rendering;
rendering::RendererOptions options;
options.headless = true;
rendering::Renderer renderer(options);
renderer.Open();
renderer.Update(rendering::SurfacePoints(tsdf_layer, changed_blocks));
const auto frame = renderer.Render();
// 在下一次 Render 或 Close 前使用借来的 frame.dma_fd。
renderer.Close();
```

## 更新场景与图像

`Update` 按输入顺序应用几何块。缺失源块的删除标记或空几何会清除旧显示。
传入全部变化的块索引，让适配器同时处理引用这些块的负方向相邻块。
更新返回后即可释放输入数据。无效几何在写入对应块前被拒绝，已写入的块保留。

| 适配函数 | 输出 |
| --- | --- |
| `SurfacePoints` | CPU 选择的表面带内体素中心 |
| `SurfaceMesh`、`MeshGeometry` | CPU 提取的三角形，或已有 `MeshLayer` 的网格 |
| `OccupiedCells`、`DistanceCells` | CPU 生成的占据或距离体素、切片 |
| `TsdfGrid` | 含相邻采样的 9 × 9 × 9 网格，供 GPU 生成几何 |

`TsdfGrid` 的 `Generator::kSurfacePoints` 提取零交叉点，`kSurfaceBand` 则选择表面带内的
体素中心。`kMesh` 和 `kIndexedMesh` 分别生成普通网格与索引网格。`kOccupiedVolume`
和 `kOccupiedSlice` 生成占据体素和切片。`GridOptions` 控制权重、表面带与切片高度。
生成器必须与图元类型匹配，只有三角形使用索引。拓扑表的来源及 MIT 许可见
[许可证与数据来源](../README.md#许可证与数据来源)。

用 `SetView` 选择单视图或 `ViewMode::kSurfaceAndDistance` 分屏。两个 `SceneLayer`
可独立更新、清除并通过 `SetProjection` 设置列主序 `clip_from_world` 矩阵。
切换视图不会重新读取地图，改变绘制样式时需要重新提交几何。
`GetStats().resident_vertices` 统计实际顶点引用数，索引网格按索引数计算。

应用 SDK 的 `spacemit_mapping::sdk::Renderer::SetSurface` 按地图坐标系的高度筛选表面点，
单位为米，包含上下界。关闭插值时使用表面带体素中心，开启插值时使用各轴零交叉位置的平均点。

- `SetCamera` 更新相机轴和自动轨迹。`ReplaceTrajectory` 改用调用方提供的轨迹，空向量清空轨迹。
- `SetRawDepth` 上传米制深度、RGB 和相机内参，覆盖主视图的地图绘制。
- `SetOverlay(Nv12View)` 在左上角叠加 CPU 图像，`SetOverlay(Nv12Buffer)` 在左下角叠加
  DMA 图像。后者返回前完成到独立纹理的复制，输入即可复用。`ClearImages` 清除图像状态。

## 渲染线程与缓冲区管理

`Open()` 的调用线程拥有渲染上下文。关闭前应在该线程操作并析构对象。
移动 SDK 对象不会转移上下文。跨线程或在绘制回调内调用 `Close()` 时，SDK 抛出
`std::logic_error`，底层渲染模块保持打开，原线程可在回调结束后正常关闭。
关闭会清空几何、相机、轨迹、图像及统计。

`Render(callback)` 在绘制场景和图像后、GPU 同步和显示提交前同步调用回调。
此时完整视口和输出 FBO 已绑定，回调参数为输出宽高。回调应恢复修改过的 GL 状态，
避免重新绑定 FBO、阻塞、抛出异常或重入渲染器。回调内容与场景写入同一个 DMA-BUF。

显示模式通过 GBM 分配三个输出缓冲，离屏模式优先使用系统 CMA heap。
GPU 完成写入后才交付借用句柄。缓冲会循环复用，关闭时释放。复制文件描述符
只能延长句柄寿命，不能防止像素被覆盖。异步处理时请复制像素或在再次渲染前完成同步。
