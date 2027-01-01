# Rombino 3D 查看器

免费的 3D 文件查看器：双击即可打开 STL、3MF、OBJ、STEP、GLB、USDZ、FBX、G-code 等文件。测量、打印前检查、把文件发送到切片软件，全部免费。还能让文件资源管理器显示 3D 文件的缩略图。

<a href="https://apps.microsoft.com/detail/9PJQSLPL8RG3?cid=github_zh"><img src="https://get.microsoft.com/images/zh-cn%20dark.svg" alt="从 Microsoft 获取" width="200"></a>

[English](README.md)

![Rombino 打开一个有 85 个零件的机械臂 STEP 装配体](images/step-assembly.png)

![Rombino 打开一个带颜色的 3MF 项目，右侧是打印前检查](images/3mf-colours.png)

## 功能

- 支持 STL、3MF、OBJ、PLY、STEP/STP、IGES、GLB、glTF、USDZ、USD、FBX、VRM 和 G-code
- 文件资源管理器中的 3D 缩略图，预览窗格中可以旋转的模型（设为默认应用后）
- 保留切片软件 3MF 项目的颜色、涂色区域和各个打印盘
- 测量距离、角度和孔的直径
- 打印前检查：表面封闭、面全部朝外、薄壁、打印机放得下
- 一键把文件发送到切片软件
- G-code 逐层查看，显示打印时间和耗材用量
- 动画、转一整圈的 GIF 和 MP4、截图
- 15 种编辑工具免费试用；保存或发送编辑结果需要 Pro（2.99 美元，一次性购买）
- 除非你选择覆盖，否则不会改动原文件
- 无需联网、无需账户、没有广告、不收集使用数据
- 毫米或英寸、深色模式、12 种语言

Rombino 本身不开源。这个仓库放的是 Rombino 里读取 STEP 和 IGES 文件那一部分的源码，因为这一部分包含 Open CASCADE Technology，而它采用 GNU 宽通用公共许可证（LGPL）。

## occt_bridge.dll 的源码（STEP 和 IGES）

Rombino 用 [Open CASCADE Technology](https://github.com/Open-Cascade-SAS/OCCT) 8.0.2（标签 `V8_0_2`）读取 STEP 和 IGES 文件。Open CASCADE 和包在它外面的一小层接口单独放在一个文件里：`occt_bridge.dll`。查看器本身和 `cadreader.exe` 都不包含 Open CASCADE 的代码，只通过 `occt_bridge.h` 里声明的函数调用 `occt_bridge.dll`。

[`occt-bridge`](occt-bridge) 文件夹里有：

| 文件 | 是什么 |
|---|---|
| `occt_bridge.cpp`、`occt_bridge.h` | 接口：读取 STEP 或 IGES 文件，修补并三角化，再交出零件、颜色和三角形。 |
| `fill.cpp`、`fill.h` | Open CASCADE 没画出来、只画了一半或画折叠了的面，用相邻面边上的点重新画。 |
| `occt.patch` | 我们对 Open CASCADE 的唯一改动，在 `delabella.cpp` 里：遇到舍入误差时，它的三角剖分可能读到内存外面，或者永远不结束。现在遇到这种面就放弃，由 `occt_bridge.cpp` 重新试这个面：换另一种三角剖分算法、沿接缝把面切开，或者把精度调细或调粗。 |
| `CMakeLists.txt`、`build_occt.cmd` | 编译脚本。 |
| `LICENSE_LGPL_21.txt`、`OCCT_LGPL_EXCEPTION.txt` | 许可证和 Open CASCADE 的例外条款。 |

打好补丁的 Open CASCADE 8.0.2 完整源码，作为 `occt-8.0.2-rombino-src.zip` 附在发布版本 [occt-bridge-1.0.1.0](https://github.com/yxh-123666/rombino/releases/tag/occt-bridge-1.0.1.0) 里。它等于 Open CASCADE 仓库的 `V8_0_2` 标签加上 `occt.patch`。

### 对应哪些 Rombino 版本

微软商店里的 Rombino 1.0.0.0 和 1.0.1.0 带的是同一个 `occt_bridge.dll`，由本仓库的文件编译而成：

| 处理器 | `occt_bridge.dll` 的 SHA-256 |
|---|---|
| x64 | `94824b0d4c15cf0ade50d695328e51a04547b2b0146a5f6c342ad6d800cd1cb1` |
| ARM64 | `510ff42d54f08154dd122130b61b3a1854683398bb1f8ed12f68bf49c30c956b` |

### 自己编译

需要一台 x64 的 Windows 10 或 11 电脑、Git，以及装了“使用 C++ 的桌面开发”的 Visual Studio 2026（它自带 CMake 和 Ninja）。编译 ARM64 版还要装“MSVC ARM64 生成工具”。Rombino 里的文件是用 MSVC 19.52.37032 编译的。

```bat
cd occt-bridge
build_occt.cmd x64
```

编译 ARM 版把 `x64` 换成 `arm64`。第一次运行会从 GitHub 下载 Open CASCADE 8.0.2，打上 `occt.patch`，再把 Open CASCADE 编译成静态库。`occt-bridge\work` 里大约要占 35 GB，在一台 32 线程的电脑上用了约 6 分钟。以后再运行只重新编译接口。最后一行输出的是新文件的路径：`occt-bridge\work\build\x64-o2ltcg\viewer\out\occt_bridge.dll`，ARM 版把 `x64-o2ltcg` 换成 `arm64-o2ltcg`。

如果 Visual Studio 不在默认位置，先把 `VSROOT` 设成它的文件夹。想把工作文件夹放到别处，就设置 `MV_OCCT_WORK`。本仓库的 `build_occt.cmd` 和我们自己用的那份只有默认工作文件夹不同。

你编译出的文件不会和我们的逐字节相同，因为编译器会把时间写进去，但读取文件的结果相同。我们在 2027-01-01 核对过：在一个空文件夹里按上面的步骤从本仓库编译出 `occt_bridge.dll`，再用它和微软商店版里的文件分别让 Rombino 打开 79 个 STEP 和 IGES 文件，每个文件的三角形数和画面都相同。

### 换上你自己编译的 occt_bridge.dll

Windows 不允许改动微软商店安装应用的文件夹里的文件，所以先把 Rombino 复制到你自己的文件夹。在 PowerShell 里，从 `occt-bridge` 文件夹运行（ARM 电脑上取 `arm64-o2ltcg` 里的文件）：

```powershell
$app = (Get-AppxPackage XinghuaYuan.Rombino3DViewer).InstallLocation
Copy-Item $app "$env:USERPROFILE\Rombino-copy" -Recurse
Copy-Item .\work\build\x64-o2ltcg\viewer\out\occt_bridge.dll "$env:USERPROFILE\Rombino-copy" -Force
& "$env:USERPROFILE\Rombino-copy\viewer.exe"
```

复制出来的程序和安装的应用一样能打开文件，包括 STEP 和 IGES。购买 Pro、使用已经买过的 Pro 都需要微软商店安装的那一份应用，所以在复制出来的程序里用不了。复制出来的程序不影响文件资源管理器里的缩略图和预览窗格，它们仍来自安装的应用。

## 许可证

`occt-bridge` 文件夹里的文件采用 GNU 宽通用公共许可证 2.1 版加 Open CASCADE 例外条款（`LICENSE_LGPL_21.txt`、`OCCT_LGPL_EXCEPTION.txt`），其中也包括我们自己写的文件。

无论 Rombino 的其他条款怎么写，你都可以为自己使用而修改 Rombino，把 `occt_bridge.dll` 换成你自己编译的，也可以为调试这类修改而对 Rombino 做逆向工程。

Rombino 的其余部分和本仓库里的截图不在这些许可证范围内。
