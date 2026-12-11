cmake_minimum_required(VERSION 3.14)
project(sdr_test LANGUAGES CXX C)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(OpenGL_GL_PREFERENCE GLVND)

find_package(PkgConfig REQUIRED)
pkg_check_modules(SOAPYSDR REQUIRED SoapySDR)

add_executable(sdr_test src/main.cpp)
target_include_directories(sdr_test PRIVATE ${SOAPYSDR_INCLUDE_DIRS})
target_link_libraries(sdr_test PRIVATE ${SOAPYSDR_LIBRARIES} m)
target_compile_options(sdr_test PRIVATE ${SOAPYSDR_CFLAGS_OTHER})

option(BUILD_GUI "Build interactive Dear ImGui + ImPlot SDR GUI (sdr_gui)" ON)

if(BUILD_GUI)
    find_package(SDL2 REQUIRED)
    find_package(OpenGL REQUIRED)
    find_package(Threads REQUIRED)

    set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui")
    set(IMPLOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/implot")

    if(NOT EXISTS "${IMGUI_DIR}/imgui.cpp" OR NOT EXISTS "${IMPLOT_DIR}/implot.cpp")
        include(FetchContent)
        FetchContent_Declare(
            imgui
            GIT_REPOSITORY https://github.com/ocornut/imgui.git
            GIT_TAG v1.91.5
            GIT_SHALLOW TRUE
        )
        FetchContent_Declare(
            implot
            GIT_REPOSITORY https://github.com/epezent/implot.git
            GIT_TAG v0.16
            GIT_SHALLOW TRUE
        )
        FetchContent_MakeAvailable(imgui implot)
        set(IMGUI_DIR "${imgui_SOURCE_DIR}")
        set(IMPLOT_DIR "${implot_SOURCE_DIR}")
    endif()

    set(GUI_DEPS
        "${IMGUI_DIR}/imgui.cpp"
        "${IMGUI_DIR}/imgui_draw.cpp"
        "${IMGUI_DIR}/imgui_tables.cpp"
        "${IMGUI_DIR}/imgui_widgets.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_sdl2.cpp"
        "${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp"
        "${IMPLOT_DIR}/implot.cpp"
        "${IMPLOT_DIR}/implot_items.cpp"
    )

    add_executable(sdr_gui src/gui.cpp ${GUI_DEPS})
    target_include_directories(sdr_gui PRIVATE
        ${SOAPYSDR_INCLUDE_DIRS}
        ${SDL2_INCLUDE_DIRS}
        "${IMGUI_DIR}"
        "${IMGUI_DIR}/backends"
        "${IMPLOT_DIR}"
    )
    target_link_libraries(sdr_gui PRIVATE
        ${SOAPYSDR_LIBRARIES}
        ${SDL2_LIBRARIES}
        OpenGL::GL
        Threads::Threads
        m
    )
    target_compile_options(sdr_gui PRIVATE ${SOAPYSDR_CFLAGS_OTHER})
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set_source_files_properties("${IMPLOT_DIR}/implot_items.cpp" PROPERTIES COMPILE_OPTIONS "-O0")
    endif()
endif()
