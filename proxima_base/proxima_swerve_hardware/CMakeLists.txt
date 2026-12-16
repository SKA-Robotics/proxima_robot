cmake_minimum_required(VERSION 3.16)
project(proxima_swerve_hardware)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# --- CANdle-SDK (candlelib) --------------------------------------------------------------------
# Biblioteka MAB nie ma reguł install() ani konfiguracji find_package, więc dołączamy ją
# ze źródeł (tak samo robi oficjalny pakiet mabrobotics/candle_ros2). Wersja jest przypięta tagiem,
# a candletool, przykłady i GUI są wyłączone - budujemy tylko statyczną bibliotekę `candle`.
include(FetchContent)
set(CANDLESDK_BUILD_CANDLETOOL OFF CACHE BOOL "" FORCE)
set(CANDLESDK_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(CANDLESDK_BUILD_MDGUI OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
  candlesdk
  GIT_REPOSITORY https://github.com/mabrobotics/CANdle-SDK.git
  GIT_TAG v1.5.2
  GIT_SHALLOW TRUE
  # jedyny submoduł potrzebny do zbudowania candlelib (commons dodaje go bezwarunkowo)
  GIT_SUBMODULES commons/googletest
  EXCLUDE_FROM_ALL
)
FetchContent_MakeAvailable(candlesdk)

# Nagłówki SDK jako SYSTEM: ostrzeżenia z kodu MAB nie lecą na nasz kod.
get_target_property(candle_include_dirs candle INTERFACE_INCLUDE_DIRECTORIES)
set_target_properties(candle PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${candle_include_dirs}")

# --- Plugin hardware interface'u ------------------------------------------------------------------
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/mab_system.cpp
)
# nagłówki candlelib wymagają C++20
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
target_link_libraries(${PROJECT_NAME} candle)

pluginlib_export_plugin_description_file(hardware_interface proxima_swerve_hardware.xml)

# --- testing/: xacro, launch i kontrolery do testu samego HI (jak w proxima_manip_hardware) -----
install(DIRECTORY testing
  DESTINATION share/${PROJECT_NAME}
)

# GUI z suwakami dla kontrolerów testowych: ros2 run proxima_swerve_hardware swerve_command_gui
install(PROGRAMS testing/gui/swerve_command_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME swerve_command_gui
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_swerve_xacro test/test_swerve_xacro.py)
endif()

ament_auto_package()
