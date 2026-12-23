# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

file(GLOB_RECURSE SOURCES "*.cpp" "*.c")

idf_component_register(
    SRCS ${SOURCES}
    INCLUDE_DIRS "."
    REQUIRES bt esp_timer esp_wifi esp_netif lwip esp_partition
)
