cmake_minimum_required(VERSION 3.16)
project(CogniCAE LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# ========================================================
# 1. OCC
# ========================================================
set(OCC_ROOT "D:/OCC/opencascade-7.5.0")
set(OpenCASCADE_DIR "${OCC_ROOT}/cmake")
find_package(OpenCASCADE REQUIRED)
link_directories("${OCC_ROOT}/win64/vc14/lib")

# ========================================================
# 2. Qt5  (强制锁定官方路径，防止 Anaconda 截胡)
# ========================================================
set(CMAKE_PREFIX_PATH
    "D:/Qt/Qt5.14.2/5.14.2/msvc2017_64"
    ${CMAKE_PREFIX_PATH}
)
set(Qt5_DIR "D:/Qt/Qt5.14.2/5.14.2/msvc2017_64/lib/cmake/Qt5")

find_package(Qt5 REQUIRED COMPONENTS
    Core
    Gui
    Widgets
    OpenGL   # QOpenGLWidget / QOpenGLFunctions_3_3_Core 都在这里
    Network
    Xml
)

# ========================================================
# 3. 收集源文件（新目录结构）
# ========================================================
set(SRC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")

file(GLOB_RECURSE NEW_SOURCES CONFIGURE_DEPENDS
    "${SRC_ROOT}/app/*.h"      "${SRC_ROOT}/app/*.cpp"
    "${SRC_ROOT}/model/*.h"    "${SRC_ROOT}/model/*.cpp"
    "${SRC_ROOT}/render/*.h"   "${SRC_ROOT}/render/*.cpp"
    "${SRC_ROOT}/scene/*.h"    "${SRC_ROOT}/scene/*.cpp"
    "${SRC_ROOT}/picking/*.h"  "${SRC_ROOT}/picking/*.cpp"
    "${SRC_ROOT}/lod/*.h"      "${SRC_ROOT}/lod/*.cpp"
    "${SRC_ROOT}/ui/*.h"       "${SRC_ROOT}/ui/*.cpp"
)

# jsoncpp（放在 model/ModelIO/jsoncpp/ 下，路径与原项目一致）
set(JSONCPP_SRC "${SRC_ROOT}/model/ModelIO/jsoncpp/jsoncpp.cpp")

set(ALL_SOURCES
    main.cpp
    ${NEW_SOURCES}
    ${JSONCPP_SRC}
)

# ========================================================
# 4. 可执行目标
# ========================================================
add_executable(${PROJECT_NAME} WIN32 ${ALL_SOURCES})

# ========================================================
# 5. 头文件搜索路径
# ========================================================
target_include_directories(${PROJECT_NAME} PRIVATE
    ${SRC_ROOT}                         # 让 #include "app/xxx.h" 等路径生效
    ${SRC_ROOT}/model/ModelIO           # 让原有 ModelIO 内部的相对 include 不变
    "${OCC_ROOT}/inc"
)

# ========================================================
# 6. 链接库
# ========================================================
target_link_libraries(${PROJECT_NAME} PRIVATE
    # ── Qt5 ──────────────────────────────────────────────
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    Qt5::OpenGL
    Qt5::Network
    Qt5::Xml

    # ── OCC（你原来的完整清单，原样保留）────────────────
    TKBin.lib TKBinL.lib TKBinTObj.lib TKBinXCAF.lib TKBO.lib TKBool.lib TKBRep.lib TKCAF.lib
    TKCDF.lib TKD3DHost.lib TKDCAF.lib TKDFBrowser.lib TKDraw.lib TKernel.lib TKFeat.lib
    TKFillet.lib TKG2d.lib TKG3d.lib TKGeomAlgo.lib TKGeomBase.lib TKHLR.lib TKIGES.lib
    TKIVtk.lib TKIVtkDraw.lib TKLCAF.lib TKMath.lib TKMesh.lib TKMeshVS.lib TKOffset.lib
    TKOpenGl.lib TKPrim.lib TKQADraw.lib TKRWMesh.lib TKService.lib TKShapeView.lib TKShHealing.lib
    TKStd.lib TKStdL.lib TKSTEP.lib TKSTEP209.lib TKSTEPAttr.lib TKSTEPBase.lib TKSTL.lib
    TKTInspector.lib TKTInspectorAPI.lib TKTObj.lib TKTObjDRAW.lib TKToolsDraw.lib TKTopAlgo.lib
    TKTopTest.lib TKTreeModel.lib TKV3d.lib TKVCAF.lib TKView.lib TKViewerTest.lib TKVInspector.lib
    TKVRML.lib TKXCAF.lib TKXDEDRAW.lib TKXDEIGES.lib TKXDESTEP.lib TKXMesh.lib TKXml.lib
    TKXmlL.lib TKXmlTObj.lib TKXmlXCAF.lib TKXSBase.lib TKXSDRAW.lib

    # ── Windows 系统 OpenGL（原生，不需要第三方）─────────
    opengl32
)

# ========================================================
# 7. Windows 部署：构建后自动拷贝 Qt DLL
# ========================================================
if(WIN32)
    set(WINDEPLOYQT "D:/Qt/Qt5.14.2/5.14.2/msvc2017_64/bin/windeployqt.exe")
    if(EXISTS ${WINDEPLOYQT})
        add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
            COMMAND ${WINDEPLOYQT}
                --no-translations
                --no-system-d3d-compiler
                $<TARGET_FILE:${PROJECT_NAME}>
            COMMENT "Running windeployqt..."
        )
    endif()
endif()

# ========================================================
# 8. MSVC 编译选项
# ========================================================
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE
        /W3
        /wd4100     # 屏蔽"未使用参数"（OCC 头文件会触发）
        /wd4251     # 屏蔽 DLL 导出警告
        /utf-8      # 源文件 UTF-8 编码
    )
endif()