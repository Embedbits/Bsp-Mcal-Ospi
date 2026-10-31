#===================== Integration tests configuration ========================#
# Integration tests of Ospi module on target. Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Ospi.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Ospi.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Ospi
    TEST_SOURCE     ItTest_Ospi.c
    SOURCES         ItTarget_Ospi.c     # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    Rcc_Lib             # Kernel clock of the OCTOSPI instance
                    Gpio_Lib            # Pins of the interface
                    Gpdma_Lib           # DMA mode
                    Dlyb_Lib            # Delay block of the tuning
                    Ospi_Lib
    TIMEOUT         60
)
