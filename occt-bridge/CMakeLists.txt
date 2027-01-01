# Only for occt_bridge.dll; started by build_occt.cmd. The viewer itself uses the finished library.
cmake_minimum_required(VERSION 3.28)
project(occt_bridge LANGUAGES CXX)

# Same language level and CRT model as the viewer (../CMakeLists.txt): C++20, static CRT, /W4.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/out)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/out)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/out)

set(OCCT_INSTALL "" CACHE PATH "OCCT install prefix produced by build_occt.cmd")
set(OCCT_LTCG ON CACHE BOOL "OCCT libraries were compiled with /GL")
set(BRIDGE_OPT "/O2" CACHE STRING "optimisation flag for the bridge sources (/O2 or /O1)")
if(NOT EXISTS "${OCCT_INSTALL}/inc/Standard.hxx")
  message(FATAL_ERROR "OCCT_INSTALL does not point to an OCCT install prefix: ${OCCT_INSTALL}")
endif()
file(GLOB OCCT_LIB_DIR "${OCCT_INSTALL}/win*/vc*/lib")
if(NOT OCCT_LIB_DIR)
  message(FATAL_ERROR "no OCCT lib directory below ${OCCT_INSTALL}")
endif()
message(STATUS "OCCT libraries: ${OCCT_LIB_DIR}")

# OCCT is compiled with /EHa (structured exceptions unwind C++ objects); the bridge must match.
string(REPLACE "/EHsc" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
set(CMAKE_CXX_FLAGS_RELEASE "${BRIDGE_OPT} /Ob2 /DNDEBUG")
add_compile_options(/W4 /WX /permissive- /utf-8 /EHa /Gy /Gw /GF /Zi)
add_compile_definitions(UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN _WIN32_WINNT=0x0A00)
add_link_options(/DEBUG /OPT:REF /OPT:ICF /INCREMENTAL:NO)
if(OCCT_LTCG)
  add_compile_options(/GL)
  add_link_options(/LTCG)
endif()

# Link order does not matter for MSVC static libraries; unused objects are never pulled in and
# /OPT:REF drops unused functions of the objects that are.
set(OCCT_LIBS TKDESTEP TKDEIGES TKXCAF TKVCAF TKCAF TKLCAF TKCDF TKDE TKXSBase TKV3d TKService TKHLR TKMesh
              TKShHealing TKBool TKBO TKPrim TKTopAlgo TKGeomAlgo TKBRep TKGeomBase TKG3d TKG2d TKMath TKernel)

add_library(occt_bridge SHARED occt_bridge.cpp occt_bridge.h fill.cpp fill.h)
target_compile_definitions(occt_bridge PRIVATE OCCT_BRIDGE_BUILD OCCT_STATIC_BUILD OCCT_NO_PLUGINS _CRT_SECURE_NO_WARNINGS)
target_include_directories(occt_bridge SYSTEM PRIVATE "${OCCT_INSTALL}/inc")
target_link_directories(occt_bridge PRIVATE "${OCCT_LIB_DIR}")
# OCCT's OSD package references winsock (host name), user32 (MessageBox in its signal handler) and
# advapi32 (user name, registry). None of that runs during an import, so the three DLLs are
# delay-loaded: the bridge then starts with KERNEL32 only (checked with dumpbin /dependents and by
# listing the loaded modules after an import, dumpbin /imports shows it).
target_link_libraries(occt_bridge PRIVATE ${OCCT_LIBS} ws2_32 advapi32 user32 delayimp)
target_link_options(occt_bridge PRIVATE /MAP /DELAYLOAD:WS2_32.dll /DELAYLOAD:USER32.dll /DELAYLOAD:ADVAPI32.dll)
