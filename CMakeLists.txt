cmake_minimum_required(VERSION 3.16)
project(CogniCAE LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(COGNICAE_QT_ROOT "" CACHE PATH "Qt 5 root directory, for example D:/Qt/Qt5.14.2/5.14.2/msvc2017_64")
set(COGNICAE_OCC_ROOT "" CACHE PATH "OpenCASCADE root directory, for example D:/OCC/opencascade-7.5.0")
set(COGNICAE_ONESTEP_DIR "" CACHE PATH "Directory containing libonestep.dll and libonestep.lib")

if(NOT COGNICAE_QT_ROOT AND DEFINED ENV{COGNICAE_QT_ROOT})
    set(COGNICAE_QT_ROOT "$ENV{COGNICAE_QT_ROOT}" CACHE PATH "Qt 5 root directory" FORCE)
endif()
if(NOT COGNICAE_OCC_ROOT AND DEFINED ENV{COGNICAE_OCC_ROOT})
    set(COGNICAE_OCC_ROOT "$ENV{COGNICAE_OCC_ROOT}" CACHE PATH "OpenCASCADE root directory" FORCE)
endif()
if(NOT COGNICAE_ONESTEP_DIR AND DEFINED ENV{COGNICAE_ONESTEP_DIR})
    set(COGNICAE_ONESTEP_DIR "$ENV{COGNICAE_ONESTEP_DIR}" CACHE PATH "OneStep binary directory" FORCE)
endif()

if(NOT COGNICAE_QT_ROOT)
    set(COGNICAE_QT_ROOT "D:/Qt/Qt5.14.2/5.14.2/msvc2017_64" CACHE PATH "Qt 5 root directory" FORCE)
endif()
if(NOT COGNICAE_OCC_ROOT)
    set(COGNICAE_OCC_ROOT "D:/OCC/opencascade-7.5.0" CACHE PATH "OpenCASCADE root directory" FORCE)
endif()
if(NOT COGNICAE_ONESTEP_DIR)
    set(COGNICAE_ONESTEP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/SheetFlatten/OneStep" CACHE PATH "OneStep binary directory" FORCE)
endif()

if(WIN32)
    foreach(_onestep_file libonestep.dll libonestep.lib)
        if(NOT EXISTS "${COGNICAE_ONESTEP_DIR}/${_onestep_file}")
            message(FATAL_ERROR
                "Missing ${_onestep_file} in COGNICAE_ONESTEP_DIR='${COGNICAE_ONESTEP_DIR}'. "
                "Set COGNICAE_ONESTEP_DIR to the preinstalled OneStep binary directory on the CI runner."
            )
        endif()
    endforeach()
endif()

# ========================================================
# 1. OCC（必须在 add_subdirectory(SheetFlatten) 之前）
# ========================================================
set(OCC_ROOT "${COGNICAE_OCC_ROOT}")
if(NOT OpenCASCADE_DIR)
    set(OpenCASCADE_DIR "${COGNICAE_OCC_ROOT}/cmake" CACHE PATH "OpenCASCADE CMake package directory")
endif()
find_package(OpenCASCADE REQUIRED COMPONENTS
    FoundationClasses
    ModelingData
    ModelingAlgorithms
    Visualization
    ApplicationFramework
    DataExchange
)

# ── 剔除 OCC imported targets 里本机未安装的第三方依赖 ──────────────
foreach(_occ_target ${OpenCASCADE_LIBRARIES})
    if(TARGET ${_occ_target})
        get_target_property(_iface_libs ${_occ_target} INTERFACE_LINK_LIBRARIES)
        if(_iface_libs)
            list(FILTER _iface_libs EXCLUDE REGEX
                "openvr|FreeImage|freeimage|freetype|Freetype|TBB|tbb|ffmpeg|avcodec|avformat|avutil|swscale|vtk|VTK|tcl|tk|Tcl|Tk")
            set_target_properties(${_occ_target} PROPERTIES
                INTERFACE_LINK_LIBRARIES "${_iface_libs}")
        endif()
    endif()
endforeach()

# ========================================================
# 2. Qt5
# ========================================================
set(CMAKE_PREFIX_PATH
    "${COGNICAE_QT_ROOT}"
    ${CMAKE_PREFIX_PATH}
)
if(NOT Qt5_DIR)
    set(Qt5_DIR "${COGNICAE_QT_ROOT}/lib/cmake/Qt5" CACHE PATH "Qt5 CMake package directory")
endif()

find_package(Qt5 REQUIRED COMPONENTS
    Core
    Gui
    Widgets
    OpenGL
    Network
    WebSockets
    Xml
)

# ========================================================
# 3. SheetFlatten 子库（OCC 已找到，现在可以引入）
# ========================================================
add_subdirectory(SheetFlatten)

# ========================================================
# 4. 收集源文件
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
    "${SRC_ROOT}/net/*.h"      "${SRC_ROOT}/net/*.cpp"
)

file(GLOB_RECURSE VALVE_SOURCES CONFIGURE_DEPENDS
    "${SRC_ROOT}/model/valve/*.h"
    "${SRC_ROOT}/model/valve/*.cpp"
)

set(JSONCPP_SRC "${SRC_ROOT}/model/ModelIO/jsoncpp/jsoncpp.cpp")

set(ALL_SOURCES
    main.cpp
    ${NEW_SOURCES}
    ${JSONCPP_SRC}
)

# ========================================================
# 5. 可执行目标
# ========================================================
add_executable(${PROJECT_NAME} WIN32 ${ALL_SOURCES})

# ========================================================
# 6. 头文件搜索路径
# ========================================================
target_include_directories(${PROJECT_NAME} PRIVATE
    ${SRC_ROOT}
    ${SRC_ROOT}/model/ModelIO
    "${OCC_ROOT}/inc"
)

# ========================================================
# 7. 链接库
# ========================================================

# OneStep 是 SheetFlatten 静态库的运行时依赖，
# 静态库不传递 PRIVATE link_directories，需在此处显式提供
target_link_directories(${PROJECT_NAME} PRIVATE
    "${COGNICAE_ONESTEP_DIR}"
    "${OpenCASCADE_LIBRARY_DIR}"
)

target_link_libraries(${PROJECT_NAME} PRIVATE
    # ── SheetFlatten 子库 + 其依赖 ───────────────────────
    SheetFlatten
    libonestep

    # ── Qt5 ──────────────────────────────────────────────
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    Qt5::OpenGL
    Qt5::Network
    Qt5::WebSockets
    Qt5::Xml

    # ── OCC 7.5.0 ────────────────────────────────────────
    TKBin.lib TKBinL.lib TKBinTObj.lib TKBinXCAF.lib
    TKBO.lib TKBool.lib TKBRep.lib
    TKCAF.lib TKCDF.lib TKDCAF.lib
    TKDraw.lib TKernel.lib TKFeat.lib TKFillet.lib
    TKG2d.lib TKG3d.lib TKGeomAlgo.lib TKGeomBase.lib
    TKHLR.lib TKIGES.lib
    TKLCAF.lib TKMath.lib TKMesh.lib TKMeshVS.lib
    TKOffset.lib TKOpenGl.lib TKPrim.lib
    TKQADraw.lib TKRWMesh.lib TKService.lib TKShHealing.lib
    TKStd.lib TKStdL.lib
    TKSTEP.lib TKSTEP209.lib TKSTEPAttr.lib TKSTEPBase.lib
    TKSTL.lib TKTObj.lib TKTObjDRAW.lib
    TKTopAlgo.lib TKTopTest.lib
    TKV3d.lib TKVCAF.lib TKViewerTest.lib
    TKVRML.lib TKXCAF.lib TKXDEDRAW.lib TKXDEIGES.lib TKXDESTEP.lib
    TKXMesh.lib TKXml.lib TKXmlL.lib TKXmlTObj.lib TKXmlXCAF.lib
    TKXSBase.lib TKXSDRAW.lib

    # ── Windows OpenGL ────────────────────────────────────
    opengl32
)

add_executable(StepJsonDump
    tools/StepJsonDump.cpp
    ${JSONCPP_SRC}
)

target_include_directories(StepJsonDump PRIVATE
    ${SRC_ROOT}
    ${SRC_ROOT}/model/ModelIO
    "${OCC_ROOT}/inc"
)

target_link_directories(StepJsonDump PRIVATE
    "${OpenCASCADE_LIBRARY_DIR}"
)

target_link_libraries(StepJsonDump PRIVATE
    Qt5::Core
    TKBin.lib TKBinL.lib TKBinTObj.lib TKBinXCAF.lib
    TKBO.lib TKBool.lib TKBRep.lib
    TKCAF.lib TKCDF.lib TKDCAF.lib
    TKDraw.lib TKernel.lib TKFeat.lib TKFillet.lib
    TKG2d.lib TKG3d.lib TKGeomAlgo.lib TKGeomBase.lib
    TKHLR.lib TKIGES.lib TKLCAF.lib TKMath.lib TKMesh.lib
    TKMeshVS.lib TKOffset.lib TKOpenGl.lib TKPrim.lib
    TKQADraw.lib TKRWMesh.lib TKService.lib TKShHealing.lib
    TKStd.lib TKStdL.lib TKSTEP.lib TKSTEP209.lib TKSTEPAttr.lib
    TKSTEPBase.lib TKSTL.lib TKTObj.lib TKTObjDRAW.lib
    TKTopAlgo.lib TKTopTest.lib TKV3d.lib TKVCAF.lib
    TKViewerTest.lib TKVRML.lib TKXCAF.lib TKXDEDRAW.lib
    TKXDEIGES.lib TKXDESTEP.lib TKXMesh.lib TKXml.lib
    TKXmlL.lib TKXmlTObj.lib TKXmlXCAF.lib TKXSBase.lib
    TKXSDRAW.lib
)

add_executable(ValveGeneratorSmoke
    tools/ValveGeneratorSmoke.cpp
    ${VALVE_SOURCES}
    ${JSONCPP_SRC}
)

target_include_directories(ValveGeneratorSmoke PRIVATE
    ${SRC_ROOT}
    ${SRC_ROOT}/model/ModelIO
    "${OCC_ROOT}/inc"
)

target_link_directories(ValveGeneratorSmoke PRIVATE
    "${COGNICAE_ONESTEP_DIR}"
    "${OpenCASCADE_LIBRARY_DIR}"
)

target_link_libraries(ValveGeneratorSmoke PRIVATE
    SheetFlatten
    libonestep
    TKBin.lib TKBinL.lib TKBinTObj.lib TKBinXCAF.lib
    TKBO.lib TKBool.lib TKBRep.lib
    TKCAF.lib TKCDF.lib TKDCAF.lib
    TKDraw.lib TKernel.lib TKFeat.lib TKFillet.lib
    TKG2d.lib TKG3d.lib TKGeomAlgo.lib TKGeomBase.lib
    TKHLR.lib TKIGES.lib TKLCAF.lib TKMath.lib TKMesh.lib
    TKMeshVS.lib TKOffset.lib TKOpenGl.lib TKPrim.lib
    TKQADraw.lib TKRWMesh.lib TKService.lib TKShHealing.lib
    TKStd.lib TKStdL.lib TKSTEP.lib TKSTEP209.lib TKSTEPAttr.lib
    TKSTEPBase.lib TKSTL.lib TKTObj.lib TKTObjDRAW.lib
    TKTopAlgo.lib TKTopTest.lib TKV3d.lib TKVCAF.lib
    TKViewerTest.lib TKVRML.lib TKXCAF.lib TKXDEDRAW.lib
    TKXDEIGES.lib TKXDESTEP.lib TKXMesh.lib TKXml.lib
    TKXmlL.lib TKXmlTObj.lib TKXmlXCAF.lib TKXSBase.lib
    TKXSDRAW.lib
)

add_executable(SheetFlattenSmoke
    tools/SheetFlattenSmoke.cpp
)

target_include_directories(SheetFlattenSmoke PRIVATE
    ${SRC_ROOT}
    ${SRC_ROOT}/model/ModelIO
    "${OCC_ROOT}/inc"
)

target_link_directories(SheetFlattenSmoke PRIVATE
    "${COGNICAE_ONESTEP_DIR}"
    "${OpenCASCADE_LIBRARY_DIR}"
)

target_link_libraries(SheetFlattenSmoke PRIVATE
    SheetFlatten
    libonestep
    TKBin.lib TKBinL.lib TKBinTObj.lib TKBinXCAF.lib
    TKBO.lib TKBool.lib TKBRep.lib
    TKCAF.lib TKCDF.lib TKDCAF.lib
    TKDraw.lib TKernel.lib TKFeat.lib TKFillet.lib
    TKG2d.lib TKG3d.lib TKGeomAlgo.lib TKGeomBase.lib
    TKHLR.lib TKIGES.lib TKLCAF.lib TKMath.lib TKMesh.lib
    TKMeshVS.lib TKOffset.lib TKOpenGl.lib TKPrim.lib
    TKQADraw.lib TKRWMesh.lib TKService.lib TKShHealing.lib
    TKStd.lib TKStdL.lib TKSTEP.lib TKSTEP209.lib TKSTEPAttr.lib
    TKSTEPBase.lib TKSTL.lib TKTObj.lib TKTObjDRAW.lib TKTopAlgo.lib TKV3d.lib TKVCAF.lib
    TKViewerTest.lib TKVRML.lib TKXCAF.lib TKXDEDRAW.lib TKXDEIGES.lib TKXDESTEP.lib
    TKXMesh.lib TKXml.lib TKXmlL.lib TKXmlTObj.lib TKXmlXCAF.lib TKXSBase.lib TKXSDRAW.lib
)

# ========================================================
# 8. Windows 部署
# ========================================================
if(WIN32)
    # 拷贝 libonestep.dll 到 exe 输出目录（运行时依赖）
    add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${COGNICAE_ONESTEP_DIR}/libonestep.dll"
            $<TARGET_FILE_DIR:${PROJECT_NAME}>
        COMMENT "Copying libonestep.dll to output dir..."
    )

    # Qt 部署
    set(WINDEPLOYQT "${COGNICAE_QT_ROOT}/bin/windeployqt.exe")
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
# 9. MSVC 编译选项
# ========================================================
if(MSVC)
    target_compile_options(${PROJECT_NAME} PRIVATE
        /W3
        /wd4100
        /wd4251
        /utf-8
        /bigobj
    )
    target_compile_options(StepJsonDump PRIVATE
        /W3
        /wd4100
        /wd4251
        /utf-8
        /bigobj
    )
    target_compile_options(ValveGeneratorSmoke PRIVATE
        /W3
        /wd4100
        /wd4251
        /utf-8
        /bigobj
    )
    target_compile_options(SheetFlattenSmoke PRIVATE
        /W3
        /wd4100
        /wd4251
        /utf-8
        /bigobj
    )
endif()
