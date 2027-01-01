set(kust_dir "${CMAKE_CURRENT_SOURCE_DIR}/../KUST-Target-Car/chassis/User_Drives")
include_directories("${kust_dir}" "${CMAKE_CURRENT_SOURCE_DIR}/User_Drives")
add_compile_definitions(NAVI_KUST_RECEIVER=1)
cmake_language(DEFER CALL target_sources Navi-Turret.elf PRIVATE "${kust_dir}/Src/user_esp32.c")
