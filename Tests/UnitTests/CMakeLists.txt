#======================== Unit tests configuration ============================#
# Unit tests of Ospi module. Registered in module CMakeLists.txt by
# UnitTesting_AddPath() and created by UnitTesting_Generate() in "UnitTest"
# build (see EmBi_Platform/CMake/UnitTesting/README.md).

get_filename_component(OSPI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(MCAL_DIR "${OSPI_DIR}/.." ABSOLUTE)

# The read-back failure of the initialization is emulated by a RegMem HW model (the tests with it need the
# serial run of the model thread).
UnitTesting_Add_Test(
    NAME            Ospi
    TEST_SOURCE     Test_Ospi.c
    UUT_SOURCES     ${OSPI_DIR}/Ospi.c
                    ${OSPI_DIR}/Ospi_Reg.c
    MOCK_HEADERS    ${MCAL_DIR}/Rcc/Rcc_Port.h
                    ${MCAL_DIR}/Nvic/Nvic_Port.h
                    ${MCAL_DIR}/Gpio/Gpio_Port.h
                    ${MCAL_DIR}/Gpdma/Gpdma_Port.h
                    ${MCAL_DIR}/Dlyb/Dlyb_Port.h
    INCLUDE_DIRS    ${OSPI_DIR}
                    ${MCAL_DIR}/Rcc
                    ${MCAL_DIR}/Nvic
                    ${MCAL_DIR}/Gpio
                    ${MCAL_DIR}/Gpdma
                    ${MCAL_DIR}/Dlyb
    LINK_LIBS       ut_RegMem                           # Registers in host memory
                    ut_CmsisHost                        # CMSIS core intrinsics on host
    FORCE_INCLUDES  ${UNIT_TESTING_CMSIS_HOST_HEADER}   # Replaces cmsis_gcc.h
    HOST_LIBS       Ral_Lib                             # ST LL compiled for host
    COVERAGE_EXCLUDE ".*/Ral/.*"
    RUN_SERIAL                                          # HW model thread
)
