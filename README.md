# SpacemiT Mapping

本项目使用 C++17 从源码构建动态库 `libspacemit_mapping.so`。应用提供相机内参、位姿和
深度图，即可融合 TSDF、提取表面点、更新 ESDF 并查询距离。颜色和排除掩码可选。
GPU 渲染支持离屏输出和 DRM 显示。建图与距离查询可独立运行，无需 ROS 或定位库。

## 在 SpacemiT Robot SDK 中构建

将仓库放在 SDK 的 `components/slam/spacemit_mapping`。在 SDK 根目录的 Bash 终端执行以下命令。

```bash
source build/envsetup.sh
cd components/slam/spacemit_mapping
mm --with-deps -j2
```

板端默认使用 Release 配置，安装到 SDK 的 `output/staging`。使用 SDK 环境中的
`$PREFIX` 可定位安装目录。主要产物如下。

| 路径 | 内容 |
| --- | --- |
| `include/spacemit_mapping.h` | 应用接口 |
| `lib/libspacemit_mapping.so` | 建图、距离场和渲染实现 |
| `lib/cmake/spacemit_mapping/` | 可重定位的 CMake 包 |
| `share/licenses/spacemit_mapping/` | 代码和第三方数据的许可 |

## 单独构建与验证

需要 Linux、CMake 3.22 及以上、支持 C++17 的编译器和 pkg-config。目标系统必须
提供 EGL、OpenGL ES 3.1、GBM 和 libdrm 的开发文件。Debian 系的对应包为
`libegl-dev`、`libgles-dev`、`libgbm-dev` 和 `libdrm-dev`。在本仓库根目录执行以下命令。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$PWD/install" -DBUILD_TESTING=ON
cmake --build build --parallel 2
ctest --test-dir build --output-on-failure
cmake --install build
```

在 K3 上，`SPACEMIT_MAPPING_ENABLE_RVV` 默认开启。RISC-V 64 位目标优先使用工具链传入的
`-march` 或 `-mcpu`。未指定时，构建系统会尝试 `-march=rv64gcv` 并检查向量指令接口。
配置日志中的 `Mapping RVV backend: 1` 表示已启用 RVV。也可通过
`spacemit_mapping::sdk::GetCapabilities()` 的 `Capability::kRvvFusion` 位确认运行库能力。
这是编译时选择。目标处理器不支持 RVV 时，请使用匹配的工具链参数并传入
`-DSPACEMIT_MAPPING_ENABLE_RVV=OFF`。

## C++ 接入

将下列代码中的 `my_app` 替换为实际应用目标，并让 `CMAKE_PREFIX_PATH` 指向安装目录。

```cmake
find_package(spacemit_mapping CONFIG REQUIRED COMPONENTS functional)
target_link_libraries(my_app PRIVATE spacemit_mapping::spacemit_mapping)
```

[最小示例](examples/sdk_consumer/sdk_consumer.cpp) 融合一帧合成深度图，将变更快照应用到另一张
地图并打印变更块数和 RVV 能力。示例无需相机或显示设备。完成独立安装后，在仓库根目录执行以下命令。

```sh
cmake -S examples/sdk_consumer -B build-consumer -DCMAKE_PREFIX_PATH="$PWD/install"
cmake --build build-consumer --parallel 2
./build-consumer/mapping_sdk_consumer
```

- 深度单位为米，时间戳单位为纳秒，`RgbdFrame` 中的缓冲区长度和行跨度以字节计。
  相机坐标系的 x 向右、y 向下、z 向前，位姿方向为 `map_from_camera`。
- 同一个可变对象的调用须串行执行。输入缓冲区仅在同步调用期间借用。
  `CaptureChanges()` 返回最近一次变更的不可变快照，可交给其他线程消费。
  `ClearOutside()` 返回单独的删除快照，向下游同步时应一并处理。
- `MapOptions::pending_change_limit` 限制最近一次 `Integrate()`、`Apply()` 或 `Clear()`
  保留的变更键数量，默认上限为 100000。超限时地图仍完整更新，`CaptureChanges()`
  会抛出 `std::logic_error`。此时请清空接收端地图并应用 `CaptureAll()` 的完整快照，
  再继续增量同步。仅追加完整快照会遗漏已删除的块。
- 仅在调用 `Renderer::Open()` 时需要访问渲染设备。离屏模式使用 DRM 渲染节点，
  上屏还需可用的显示设备和连接器。设备路径可在 `RendererOptions` 中设置。

接口定义见 [spacemit_mapping.h](src/include/spacemit_mapping.h)。
调用方与库需使用相同目标平台及兼容的 C++ 运行时 ABI。

## 算法模块与测试

`modules/` 可单独构建算法模块、示例和契约测试。使用应用 SDK 时只需链接
`spacemit_mapping::spacemit_mapping`。如需直接使用算法模块，请将它们安装到单独的
目录，通过 `find_package(spacemit_mapping_modules CONFIG REQUIRED COMPONENTS core)` 等方式
选择模块并链接对应的目标，如 `spacemit_mapping::core`。

应用 SDK 保留了原有方法和枚举名。直接调用独立模块时，请使用下方指南中的新方法名。
`ImageView` 等模板在头文件中定义，更新模块后需要重新编译调用方。

```sh
cmake -S modules -B build-modules -DCMAKE_BUILD_TYPE=Release \
    -DSPACEMIT_MAPPING_BUILD_TESTS=ON -DSPACEMIT_MAPPING_BUILD_RENDERING=ON
cmake --build build-modules --parallel 2
ctest --test-dir build-modules --output-on-failure
cmake --install build-modules --prefix "$PWD/install-modules"
```

| 使用场景 | 指南 |
| --- | --- |
| 选择依赖、处理相机坐标、融合深度、计算距离或提取网格 | [算法模块与数据约定](docs/algorithms.md) |
| 创建会话、处理动态物体、清理地图和同步更新 | [建图与更新](docs/map_sessions.md) |
| 保存和恢复地图、导出 PLY、用块流同步图层 | [地图存储、导出和传输](docs/map_io.md) |
| 使用离屏渲染或在设备上显示地图 | [渲染与显示](docs/rendering.md) |

## 许可证与数据来源

项目代码采用 [Apache-2.0](LICENSE) 许可。三角形拓扑表采用 [MIT](modules/surface/LICENSE.cube_cases) 许可。
该表来自 Voxblox 上游提交
`5531cf1e6ebf0346b0a428b779cbd1b4fdf9c15d`，来源为
[marching_cubes.cc](https://github.com/ethz-asl/voxblox/blob/5531cf1e6ebf0346b0a428b779cbd1b4fdf9c15d/voxblox/src/mesh/marching_cubes.cc)。
上游文件的 SHA-256 为 `5e30d44e029b49256f4c4e8ec87e29cbfe9d056d01caff2166c117127aa390c9`。
仅导入 256 × 16 的边号数据，共 4096 项。C++ 声明及只读访问器位于 surface 模块。
源码及安装包均保留 `LICENSE.cube_cases` 中的作者署名与 MIT 许可全文。
单位立方体的顶点坐标、边连接和角点偏移采用该几何约定。

图形库和其他系统依赖由构建环境提供。
