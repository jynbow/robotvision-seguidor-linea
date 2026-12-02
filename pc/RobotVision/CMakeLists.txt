cmake_minimum_required(VERSION 3.15)
project(RobotVision)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT DEFINED OpenCV_DIR)
    set(OpenCV_DIR "C:/opencv/build")
endif()
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
include(CheckIPOSupported)

# Una sola biblioteca: nunca copiar la vision/el control para el video de prueba.
add_library(RobotVisionCore STATIC
    src/image_preprocess.cpp src/vision.cpp src/udp_controller.cpp src/motor_telemetry.cpp src/file_playback.cpp
    src/pc_speed_loop.cpp src/controller_params.cpp
    src/controladores/pi_velocidad.cpp)
target_include_directories(RobotVisionCore PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(RobotVisionCore PUBLIC ASIO_STANDALONE _WIN32_WINNT=0x0A00)
target_link_libraries(RobotVisionCore PUBLIC ${OpenCV_LIBS} Threads::Threads ws2_32 mswsock)
if(MSVC)
    target_compile_options(RobotVisionCore PUBLIC /utf-8)
endif()

# Optimización entre módulos: retira del binario final las instanciaciones de
# plantillas no alcanzables sin eliminar ninguna ruta o función del proyecto.
check_ipo_supported(RESULT ROBOTVISION_IPO_SUPPORTED OUTPUT ROBOTVISION_IPO_ERROR
                    LANGUAGES CXX)
if(ROBOTVISION_IPO_SUPPORTED)
    set_property(TARGET RobotVisionCore PROPERTY
                 INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()

add_executable(RobotVision src/main.cpp)
target_link_libraries(RobotVision PRIVATE RobotVisionCore)
if(MSVC)
    # Evita reutilizar estado .ilk antiguo: una compilacion incremental dañada
    # produjo cierres 0xc0000005 al recibir comandos WebSocket.
    target_compile_options(RobotVision PRIVATE
        $<$<CONFIG:Release>:/Gy> $<$<CONFIG:Release>:/Gw>)
    target_link_options(RobotVision PRIVATE /INCREMENTAL:NO
        $<$<CONFIG:Release>:/OPT:REF> $<$<CONFIG:Release>:/OPT:ICF>)
endif()
if(ROBOTVISION_IPO_SUPPORTED)
    set_property(TARGET RobotVision PROPERTY
                 INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()
# Mismo main y misma biblioteca. Este binario rechaza cualquier arranque sin archivo.
add_executable(RobotVisionVideo src/main.cpp)
target_compile_definitions(RobotVisionVideo PRIVATE ROBOTVISION_OFFLINE_ONLY)
target_link_libraries(RobotVisionVideo PRIVATE RobotVisionCore)
if(MSVC)
    target_compile_options(RobotVisionVideo PRIVATE
        $<$<CONFIG:Release>:/Gy> $<$<CONFIG:Release>:/Gw>)
    target_link_options(RobotVisionVideo PRIVATE /INCREMENTAL:NO
        $<$<CONFIG:Release>:/OPT:REF> $<$<CONFIG:Release>:/OPT:ICF>)
endif()
if(ROBOTVISION_IPO_SUPPORTED)
    set_property(TARGET RobotVisionVideo PROPERTY
                 INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()

add_executable(CurveMemoryTests EXCLUDE_FROM_ALL tests/curve_memory_regression.cpp)
target_include_directories(CurveMemoryTests PRIVATE include)
add_executable(VideoPlaybackTests EXCLUDE_FROM_ALL tests/video_playback_regression.cpp)
target_link_libraries(VideoPlaybackTests PRIVATE RobotVisionCore)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

add_executable(LateralAngleTests EXCLUDE_FROM_ALL tests/lateral_angle_regression.cpp)
target_include_directories(LateralAngleTests PRIVATE include)

add_executable(PositionLawsTests EXCLUDE_FROM_ALL tests/position_laws_regression.cpp)
target_include_directories(PositionLawsTests PRIVATE include)

# Simulacion del LQR de pose (pose_lqr.h) en la pista ECIBOT: pose_lqr_sim [v] [vueltas] [semilla] [camara]
add_executable(PoseLqrSim EXCLUDE_FROM_ALL tests/pose_lqr_sim.cpp)
target_include_directories(PoseLqrSim PRIVATE include)

# Formulas de los dos vectores (v1 cerca, v2 lejos, v3 = v2 - v1)
add_executable(TwoVectorTests EXCLUDE_FROM_ALL tests/two_vector_regression.cpp)
target_include_directories(TwoVectorTests PRIVATE include)

add_executable(ImageStudyTests EXCLUDE_FROM_ALL tests/image_study_regression.cpp)
target_link_libraries(ImageStudyTests PRIVATE RobotVisionCore)

# Huella exacta de todos los controladores (antes/despues de un cambio debe ser igual)
add_executable(ControladoresGolden EXCLUDE_FROM_ALL tests/controladores_golden.cpp)
target_link_libraries(ControladoresGolden PRIVATE RobotVisionCore)
