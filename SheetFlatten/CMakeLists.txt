# =============================================================================
# SheetFlatten — 静态库
# 集成到父项目 CogniCAE，由父项目的 add_subdirectory(SheetFlatten) 引用
# =============================================================================

# -----------------------------------------------------------------------------
# 0. 前置检查：父项目必须已经 find_package(OpenCASCADE)
# -----------------------------------------------------------------------------
if(NOT DEFINED OpenCASCADE_INCLUDE_DIR OR NOT DEFINED OpenCASCADE_LIBRARY_DIR)
    message(FATAL_ERROR
        "[SheetFlatten] 未找到 OpenCASCADE 变量。\n"
        "请在父项目 CMakeLists.txt 的 add_subdirectory(SheetFlatten) 之前调用：\n"
        "  find_package(OpenCASCADE REQUIRED COMPONENTS\n"
        "      FoundationClasses ModelingData ModelingAlgorithms\n"
        "      Visualization ApplicationFramework DataExchange)\n"
    )
endif()

message(STATUS "[SheetFlatten] OCC include : ${OpenCASCADE_INCLUDE_DIR}")
message(STATUS "[SheetFlatten] OCC lib dir : ${OpenCASCADE_LIBRARY_DIR}")

# -----------------------------------------------------------------------------
# 1. 源文件
# -----------------------------------------------------------------------------
set(SHEET_FLATTEN_SOURCES
    SheetFlatten.cpp
    DxfCore/dl_dxf.cpp
    DxfCore/dl_writer_ascii.cpp
    DxfRead/Apex_DxfRead.cpp
)

set(SHEET_FLATTEN_HEADERS
    ExtractEdgeInfo.h
    SheetFlattenBase.h
    SheetFlattenCore.h
    SheetFlattenEdgeData.h
    SheetFlattenFitting.h
    SheetFlattenOnestep.h
    SheetFlattenProcess.h
    SheetFlattenTool.h
)

# -----------------------------------------------------------------------------
# 2. 静态库 target
# -----------------------------------------------------------------------------
add_library(SheetFlatten STATIC
    ${SHEET_FLATTEN_SOURCES}
    ${SHEET_FLATTEN_HEADERS}
)

# -----------------------------------------------------------------------------
# 3. 编译选项
# -----------------------------------------------------------------------------
target_compile_options(SheetFlatten PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/utf-8 /bigobj /MP>
)

target_compile_definitions(SheetFlatten PRIVATE
    UNICODE
    _UNICODE
    SHEETFLATTEN_LIB          # 屏蔽 SheetFlatten.cpp 中的 main()
    $<$<CONFIG:Debug>:_DEBUG>
    $<$<CONFIG:Release>:NDEBUG>
)

# -----------------------------------------------------------------------------
# 4. Include 路径
#
# PUBLIC  → 暴露父目录，外部用 #include "SheetFlatten/SheetFlattenCore.h"
#           避免与父项目同名头文件冲突
# PRIVATE → 仅 SheetFlatten 内部可见：
#   - 自身源目录（裸路径 include）
#   - private/        → SheetFlatten 专属 ModelIO，用 #include "private/ModelIO/ModelIO.h"
#   - 父项目 model/ModelIO → 复用父项目的 tcl_5.0.6，用 #include "tcl_5.0.6/tree.h"
# -----------------------------------------------------------------------------
target_include_directories(SheetFlatten PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..           # 外部：#include "SheetFlatten/SheetFlattenCore.h"
    ${CMAKE_CURRENT_SOURCE_DIR}/eigen3
    ${CMAKE_CURRENT_SOURCE_DIR}/DxfCore
    ${CMAKE_CURRENT_SOURCE_DIR}/DxfRead      # ← 新增这一行
)

target_include_directories(SheetFlatten PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}              # 内部裸路径
    ${CMAKE_CURRENT_SOURCE_DIR}/private      # #include "private/ModelIO/ModelIO.h"
    ${CMAKE_CURRENT_SOURCE_DIR}/../model/ModelIO  # 复用父项目 tcl_5.0.6/tree.h
    ${OpenCASCADE_INCLUDE_DIR}
)

# -----------------------------------------------------------------------------
# 5. OpenCASCADE
#    使用裸 lib 名 + link_directories，不使用 imported targets。
#    原因：imported targets 会把 freetype/FreeImage/openvr 等第三方依赖
#    自动传递给最终可执行文件，而这些库在本机并未安装。
# -----------------------------------------------------------------------------
target_link_directories(SheetFlatten PRIVATE
    ${OpenCASCADE_LIBRARY_DIR}
)

target_link_libraries(SheetFlatten PRIVATE
    TKBin TKBinL TKBinTObj TKBinXCAF
    TKBO TKBool TKBRep
    TKCAF TKCDF TKDCAF
    # TKDE        ← 删掉，7.5.0 不存在
    # TKDECascade ← 删掉，7.5.0 不存在
    # TKDEGLTF    ← 删掉
    # TKDEIGES    ← 删掉，7.5.0 里叫 TKIGES
    # TKDEOBJ     ← 删掉
    # TKDEPLY     ← 删掉
    # TKDESTEP    ← 删掉，7.5.0 里叫 TKSTEP/TKSTEP209 等
    # TKDESTL     ← 删掉，7.5.0 里叫 TKSTL
    # TKDEVRML    ← 删掉，7.5.0 里叫 TKVRML
    TKernel TKFeat TKFillet
    TKG2d TKG3d TKGeomAlgo TKGeomBase
    TKHLR
    TKIGES          # 7.5.0 的 IGS 库
    TKLCAF TKMath TKMesh TKMeshVS
    TKOffset TKOpenGl TKPrim
    TKRWMesh TKService TKShHealing
    TKStd TKStdL
    TKSTEP          # 7.5.0 的 STEP 库
    TKSTEP209
    TKSTEPAttr
    TKSTEPBase
    TKSTL           # 7.5.0 的 STL 库
    TKTObj TKTopAlgo TKV3d TKVCAF
    TKVRML          # 7.5.0 的 VRML 库
    TKXCAF TKXMesh TKXml TKXmlL TKXmlTObj TKXmlXCAF TKXSBase
)

# -----------------------------------------------------------------------------
# 6. libonestep（放在 SheetFlatten/OneStep/ 目录下）
# -----------------------------------------------------------------------------
if(NOT COGNICAE_ONESTEP_DIR)
    set(COGNICAE_ONESTEP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/OneStep)
endif()
set(ONESTEP_DIR ${COGNICAE_ONESTEP_DIR})

target_link_directories(SheetFlatten PRIVATE
    ${ONESTEP_DIR}
)

target_link_libraries(SheetFlatten PRIVATE libonestep)

add_custom_command(TARGET SheetFlatten POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${ONESTEP_DIR}/libonestep.dll
        $<TARGET_FILE_DIR:SheetFlatten>
    COMMENT "Copying libonestep.dll to output dir"
)
