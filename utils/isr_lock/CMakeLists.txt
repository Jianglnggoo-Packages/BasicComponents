add_library(BasicUtilsIsrLock INTERFACE)

target_include_directories(BasicUtilsIsrLock INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# cmsis_compiler.h 由主工程 CubeMX 的 stm32cubemx 提供
target_link_libraries(BasicUtilsIsrLock INTERFACE stm32cubemx)

add_library(utils::IsrLock ALIAS BasicUtilsIsrLock)