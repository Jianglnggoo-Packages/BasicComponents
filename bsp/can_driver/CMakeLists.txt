add_library(BasicBspCanDriver STATIC
    can_driver.cpp
)

target_include_directories(BasicBspCanDriver PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(BasicBspCanDriver PUBLIC
    stm32cubemx
    utils::IsrLock
)

add_library(bsp::CanDriver ALIAS BasicBspCanDriver)