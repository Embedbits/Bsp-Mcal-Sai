#===================== Integration tests configuration ========================#
# Integration tests of Sai module on target (Nucleo board). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Sai.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Sai.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Sai
    TEST_SOURCE     ItTest_Sai.c
    SOURCES         ItTarget_Sai.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    Sai_Lib             # Module under test
                    Gpio_Lib            # Pin configuration
                    Dma_Lib             # DMA stream of the streams (classic STM32H7 lines)
                    Gpdma_Lib           # GPDMA channel of the streams (STM32H7R / STM32H7S)
                    Rcc_Lib             # Kernel clock (PLL2) and peripheral clocks
    TIMEOUT         60
)
