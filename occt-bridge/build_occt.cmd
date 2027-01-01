@echo off
rem Builds occt_bridge.dll: Open CASCADE (LGPL 2.1, see OPENCASCADE.md) as static libraries, and the small C interface in this folder.
rem usage: build_occt.cmd [x64|arm64]
rem Everything lands in MV_OCCT_WORK (about 35 GB): src\occt = the source, downloaded when it is not there; build\... = the rest.
rem The first run takes about six minutes with 32 threads, later ones only build the interface again.
setlocal enableextensions
set "HERE=%~dp0"
set "HERE=%HERE:~0,-1%"
set "ARCH=%~1"
if "%ARCH%"=="" set "ARCH=x64"
if not defined MV_OCCT_WORK set "MV_OCCT_WORK=%HERE%\work"
if not defined VSROOT set "VSROOT=C:\Program Files\Microsoft Visual Studio\18\Community"
set "CROSS="
if /i "%ARCH%"=="x64" call "%VSROOT%\VC\Auxiliary\Build\vcvars64.bat" >nul
if /i "%ARCH%"=="arm64" (
  call "%VSROOT%\VC\Auxiliary\Build\vcvarsamd64_arm64.bat" >nul
  set "CROSS=-DCMAKE_SYSTEM_NAME=Windows -DCMAKE_SYSTEM_PROCESSOR=ARM64 -DCMAKE_SYSTEM_VERSION=10.0"
)
if errorlevel 1 exit /b 1
set "SOURCE=%MV_OCCT_WORK%\src\occt"
set "B=%MV_OCCT_WORK%\build\%ARCH%-o2ltcg"
if exist "%SOURCE%\CMakeLists.txt" goto have
git clone --depth 1 --branch V8_0_2 https://github.com/Open-Cascade-SAS/OCCT "%SOURCE%"
if errorlevel 1 exit /b 1
git -C "%SOURCE%" apply --ignore-whitespace "%HERE%\occt.patch"
if errorlevel 1 exit /b 1
:have
if exist "%B%\occt-install\inc\Standard.hxx" goto bridge

set "OPT=/O2 /Ob2 /DNDEBUG /Gy /Gw /GF /GL"
cmake -S "%SOURCE%" -B "%B%\occt" -G Ninja ^
  -DCMAKE_BUILD_TYPE=Release %CROSS% ^
  -DCMAKE_POLICY_DEFAULT_CMP0091=NEW -DCMAKE_MSVC_RUNTIME_LIBRARY=MultiThreaded ^
  -DCMAKE_CXX_FLAGS_RELEASE="%OPT%" -DCMAKE_C_FLAGS_RELEASE="%OPT%" ^
  -DBUILD_LIBRARY_TYPE=Static -DBUILD_CPP_STANDARD=C++20 ^
  -DBUILD_MODULE_FoundationClasses=OFF -DBUILD_MODULE_ModelingData=OFF -DBUILD_MODULE_ModelingAlgorithms=OFF ^
  -DBUILD_MODULE_Visualization=OFF -DBUILD_MODULE_ApplicationFramework=OFF -DBUILD_MODULE_DataExchange=OFF ^
  -DBUILD_MODULE_Draw=OFF -DBUILD_MODULE_DETools=OFF ^
  -DBUILD_ADDITIONAL_TOOLKITS="TKDESTEP TKDEIGES TKXCAF TKMesh TKShHealing" ^
  -DUSE_FREETYPE=OFF -DUSE_FREEIMAGE=OFF -DUSE_FFMPEG=OFF -DUSE_TK=OFF -DUSE_TCL=OFF -DUSE_TBB=OFF ^
  -DUSE_VTK=OFF -DUSE_OPENGL=OFF -DUSE_GLES2=OFF -DUSE_OPENVR=OFF -DUSE_RAPIDJSON=OFF -DUSE_DRACO=OFF ^
  -DUSE_EIGEN=OFF -DUSE_D3D=OFF ^
  -DBUILD_DOC_Overview=OFF -DBUILD_DOC_RefMan=OFF -DBUILD_GTEST=OFF -DBUILD_USE_PCH=OFF ^
  -DBUILD_SAMPLES_QT=OFF -DBUILD_SAMPLES_MFC=OFF -DBUILD_Inspector=OFF ^
  -DBUILD_RELEASE_DISABLE_EXCEPTIONS=ON ^
  -DINSTALL_DIR="%B%\occt-install" -DINSTALL_DIR_LAYOUT=Windows
if errorlevel 1 exit /b 1
cmake --build "%B%\occt"
if errorlevel 1 exit /b 1
cmake --install "%B%\occt" >"%B%\occt-install.log" 2>&1
if errorlevel 1 exit /b 1

:bridge
cmake -S "%HERE%" -B "%B%\viewer" -G Ninja -DCMAKE_BUILD_TYPE=Release %CROSS% -DOCCT_INSTALL="%B%\occt-install" -DOCCT_LTCG=ON -DBRIDGE_OPT=/O2
if errorlevel 1 exit /b 1
cmake --build "%B%\viewer"
if errorlevel 1 exit /b 1
echo %B%\viewer\out\occt_bridge.dll
