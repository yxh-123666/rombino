# Rombino 3D Viewer

Free 3D file viewer for Windows: opens STL, 3MF, OBJ, STEP, GLB, USDZ, FBX and G-code files the moment you double-click them. Measure, check a model before you print it and send the file to your slicer, all for free. Also shows thumbnails of your 3D files in File Explorer.

<a href="https://apps.microsoft.com/detail/9PJQSLPL8RG3?cid=github"><img src="https://get.microsoft.com/images/en-us%20dark.svg" alt="Get it from Microsoft" width="200"></a>

[中文说明](README.zh-CN.md)

![Rombino showing a STEP assembly of a robot arm with 85 parts](images/step-assembly.png)

![Rombino showing a 3MF project with its colors and the print check](images/3mf-colours.png)

## What it does

- Opens STL, 3MF, OBJ, PLY, STEP/STP, IGES, GLB, glTF, USDZ, USD, FBX, VRM and G-code
- Thumbnails of your 3D files in File Explorer, and a model you can turn in the preview pane (as the default app)
- Colors, painted areas and plates of 3MF projects from slicers
- Measure distances, angles and hole diameters
- Print check: closed surface, faces pointing outward, thin walls, fits on your printer
- Send the file to your slicer with one click
- G-code layer by layer, with print time and filament
- Animations, turntable GIF and MP4, screenshots
- 15 editing tools to try for free; saving or sending edits needs Pro (US$2.99, one-time)
- Never changes your original file unless you choose to
- Offline, no account, no ads, no usage data
- Millimeters or inches, dark mode, 12 languages

Rombino itself is not open source. This repository holds the source code of the part of Rombino that reads STEP and IGES files, because that part contains Open CASCADE Technology, which is licensed under the GNU Lesser General Public License.

## Source code of occt_bridge.dll (STEP and IGES)

Rombino reads STEP and IGES files with [Open CASCADE Technology](https://github.com/Open-Cascade-SAS/OCCT) 8.0.2 (tag `V8_0_2`). Open CASCADE and a small interface around it are in a file of their own, `occt_bridge.dll`. The viewer and `cadreader.exe` contain no Open CASCADE code; they call `occt_bridge.dll` through the functions declared in `occt_bridge.h`.

The folder [`occt-bridge`](occt-bridge) holds:

| File | What it is |
|---|---|
| `occt_bridge.cpp`, `occt_bridge.h` | The interface: reads a STEP or IGES file, heals and triangulates it, and hands over parts, colors and triangles. |
| `fill.cpp`, `fill.h` | Rebuilds faces that Open CASCADE leaves empty, half done or folded, from the points of the neighbouring faces. |
| `occt.patch` | Our one change to Open CASCADE, in `delabella.cpp`: its triangulation could read outside its memory or never end when rounding went wrong. It now gives up on such a face, and `occt_bridge.cpp` tries that face again: with the other triangulator, split along its seam, or with a finer or coarser tolerance. |
| `CMakeLists.txt`, `build_occt.cmd` | The build scripts. |
| `LICENSE_LGPL_21.txt`, `OCCT_LGPL_EXCEPTION.txt` | The licence and the Open CASCADE exception. |

The complete source code of Open CASCADE 8.0.2 with our change applied is attached to the release [occt-bridge-1.0.1.0](https://github.com/yxh-123666/rombino/releases/tag/occt-bridge-1.0.1.0) as `occt-8.0.2-rombino-src.zip`. It is the same as tag `V8_0_2` of the Open CASCADE repository plus `occt.patch`.

### Which versions of Rombino this is

Rombino 1.0.0.0 and 1.0.1.0 from the Microsoft Store contain the same `occt_bridge.dll`, built from the files in this repository:

| Processor | SHA-256 of `occt_bridge.dll` |
|---|---|
| x64 | `94824b0d4c15cf0ade50d695328e51a04547b2b0146a5f6c342ad6d800cd1cb1` |
| ARM64 | `510ff42d54f08154dd122130b61b3a1854683398bb1f8ed12f68bf49c30c956b` |

### Build it

You need Windows 10 or 11 on an x64 PC, Git, and Visual Studio 2026 with "Desktop development with C++", which brings CMake and Ninja. For ARM64 also install "MSVC ARM64 build tools". Rombino's files were built with MSVC 19.52.37032.

```bat
cd occt-bridge
build_occt.cmd x64
```

Use `arm64` instead of `x64` for the ARM version. The first run downloads Open CASCADE 8.0.2 from GitHub, applies `occt.patch` and builds Open CASCADE as static libraries. It needs about 35 GB of disk space in `occt-bridge\work` and took about 6 minutes on a PC with 32 threads. Later runs only build the interface again. The last line it prints is the path of the new file: `occt-bridge\work\build\x64-o2ltcg\viewer\out\occt_bridge.dll`, or `arm64-o2ltcg` instead of `x64-o2ltcg` for the ARM version.

If Visual Studio is not in its default folder, set `VSROOT` to its folder first. To put the work folder somewhere else, set `MV_OCCT_WORK`. The `build_occt.cmd` in this repository differs from ours only in its default work folder.

A file you build will not be byte for byte the same as ours, because the compiler writes the time into it, but it reads files the same way. We checked this on 2027-01-01: we built `occt_bridge.dll` from this repository in an empty folder, following the steps above, and opened 79 STEP and IGES files in Rombino with it and with the file from the Microsoft Store. Every file gave the same number of triangles and the same picture.

### Use your own occt_bridge.dll

Windows does not let you change the files in the folder where the Microsoft Store installs apps, so copy Rombino to a folder of your own first. In PowerShell, from the `occt-bridge` folder (on an ARM PC, take the file from `arm64-o2ltcg`):

```powershell
$app = (Get-AppxPackage XinghuaYuan.Rombino3DViewer).InstallLocation
Copy-Item $app "$env:USERPROFILE\Rombino-copy" -Recurse
Copy-Item .\work\build\x64-o2ltcg\viewer\out\occt_bridge.dll "$env:USERPROFILE\Rombino-copy" -Force
& "$env:USERPROFILE\Rombino-copy\viewer.exe"
```

The copy opens files like the installed app, STEP and IGES included. Buying Pro, and using a Pro you have bought, need the app as the Microsoft Store installed it, so they do not work in the copy. The copy does not change the thumbnails and the preview pane in File Explorer; those come from the installed app.

## Licence

The files in the folder `occt-bridge` are under the GNU Lesser General Public License version 2.1 with the Open CASCADE exception (`LICENSE_LGPL_21.txt`, `OCCT_LGPL_EXCEPTION.txt`). This includes the files we wrote ourselves in that folder.

Whatever else the terms of Rombino say, you may change Rombino for your own use by replacing `occt_bridge.dll` with one you built, and reverse engineer Rombino to debug such changes.

The rest of Rombino and the screenshots in this repository are not covered by these licences.
