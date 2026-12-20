/**
 * \author Mr.Nobody
 * \file Test_Ospi.c
 * \ingroup Ospi
 * \brief Unit tests of the Ospi module (STM32H7 OCTOSPI, STM32H7R / STM32H7S XSPI).
 *
 * Ospi.c and Ospi_Reg.c are compiled unchanged, the OCTOSPI / XSPI registers and the I/O manager registers are
 * emulated by RegMem. The Rcc, Nvic, Gpio, Gpdma and Dlyb modules are mocked by CMock: the tests that check that a
 * rejected request touches no hardware use the registers snapshot, the others use the stubs of the mocked modules
 * (the GPIO configurations, the registered interrupt handler, the DMA configuration and the DMA callbacks, the delay
 * block). The variant block (UT_OSPI1 ...) gives the instances, the Rcc / Nvic / DMA identifications, the pins and
 * the results of the errata checks of the line: STM32H72x / H73x / H7A3 / H7B0 / H7B3 (OCTOSPI, OCTOSPIM port
 * registers, delay block, no DMA mode, clock mode 3 refused) and STM32H7R / STM32H7S (XSPI, HPDMA1, recalibration).
 *
 * \note RegMem registers are plain memory: the flags of the status register (TCF, SMF, TEF, FLEVEL, BUSY) are set by
 *       the tests as the hardware would set them, the writes to the flag clear register do not clear them, and the
 *       data register holds the last byte written (a read returns it for every byte). The read-back failure of the
 *       initialization is emulated by the HW model \ref UtOspi_HwModel_ClearDcr1 (RegMem_Set_ModelActive).
 *
 * \note STM32H742 .. H757 have no OCTOSPI. The test runner is generated from this file without running the
 *       preprocessor, so every test case function is defined unconditionally (the same list on all device lines);
 *       the tests of the peripheral use TEST_IGNORE_MESSAGE there and the "NoPeriph" test uses it on every other
 *       line; the tests of the DMA mode run on STM32H7R / STM32H7S only.
 */

/* ============================= INCLUDES =================================== */
#include <string.h>                         /* memcmp, memcpy                 */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "CmsisHost.h"                      /* Core intrinsics emulation      */
#include "Ospi_Port.h"                      /* Module under test (public)     */
#include "Ospi.h"                           /* Module under test (private)    */
#include "Ospi_Reg.h"                       /* Register names (XSPI aliases)  */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
#include "MockDlyb_Port.h"                  /* DLYB module mock               */
/* ============================= TYPEDEFS =================================== */
/* ========================== SYMBOLIC CONSTANTS ============================= */

/** Message of the tests that need the OCTOSPI peripheral */
#define UT_OSPI_NO_PERIPH_MSG               "No OCTOSPI peripheral on this device line."

/** Message of the tests of the DMA mode (STM32H7R / STM32H7S only: the OCTOSPI of the other lines has MDMA requests) */
#define UT_OSPI_NO_DMA_MSG                  "No DMA mode of the OCTOSPI on this device line."

/** Kernel clock the Rcc stub returns (Hz) */
#define UT_OSPI_KERNEL_CLK_HZ               ( 200000000u )

/** Memory clock requested by the default test configuration (Hz) and the prescaler field that gives it */
#define UT_OSPI_MEM_CLK_HZ                  ( 50000000u )
#define UT_OSPI_PRESCALER_50MHZ             ( 3u )

/** Memory clock of 25 MHz and its prescaler field */
#define UT_OSPI_MEM_CLK_25MHZ               ( 25000000u )
#define UT_OSPI_PRESCALER_25MHZ             ( 7u )

/** Size of the memory of the default test configuration (16 MiB) and its DEVSIZE field */
#define UT_OSPI_MEM_SIZE_BYTES              ( 0x1000000u )
#define UT_OSPI_DEVSIZE_16MIB               ( 23u )

/** Chip select high time of the default test configuration and its CSHT field */
#define UT_OSPI_CS_HIGH_TIME                ( 4u )
#define UT_OSPI_CSHT_FIELD                  ( 3u )

/** Chip select boundary (1 KiB) and its exponent, refresh cycles */
#define UT_OSPI_MAX_TRANSFER_BYTES          ( 0x400u )
#define UT_OSPI_CSBOUND_FIELD               ( 10u )
#define UT_OSPI_REFRESH_CYCLES              ( 500u )

/** Register encodings of the lines, sizes and memory types (reference manual) */
#define UT_OSPI_LINES_SINGLE_REG            ( 1u )
#define UT_OSPI_LINES_QUAD_REG              ( 3u )
#define UT_OSPI_LINES_OCTAL_REG             ( 4u )
#define UT_OSPI_SIZE_24_BIT_REG             ( 2u )
#define UT_OSPI_SIZE_32_BIT_REG             ( 3u )
#define UT_OSPI_MTYP_STANDARD_REG           ( 2u )
#define UT_OSPI_MTYP_MICRON_REG             ( 0u )
#define UT_OSPI_MTYP_MACRONIX_REG           ( 1u )
#define UT_OSPI_MTYP_MACRONIX_RAM_REG       ( 3u )
#define UT_OSPI_MTYP_HYPERBUS_REG           ( 4u )
#define UT_OSPI_MTYP_HYPERBUS_REGSPACE_REG  ( 5u )
#define UT_OSPI_FMODE_WRITE_REG             ( 0u )
#define UT_OSPI_FMODE_READ_REG              ( 1u )
#define UT_OSPI_FMODE_POLL_REG              ( 2u )
#define UT_OSPI_FMODE_MAPPED_REG            ( 3u )
#define UT_OSPI_FTHRES_WORD_REG             ( 3u )

/** Commands of the tests */
#define UT_OSPI_INSTR_WRITE_ENABLE          ( 0x06u )
#define UT_OSPI_INSTR_QUAD_READ             ( 0xEBu )
#define UT_OSPI_INSTR_PAGE_PROGRAM          ( 0x02u )
#define UT_OSPI_INSTR_READ_STATUS           ( 0x05u )
#define UT_OSPI_ADDRESS                     ( 0x123456u )
#define UT_OSPI_DUMMY_CYCLES                ( 6u )
#define UT_OSPI_ALTERNATE_BYTES             ( 0xA0u )
#define UT_OSPI_READ_LENGTH                 ( 3u )
#define UT_OSPI_WRITE_LENGTH                ( 40u )
#define UT_OSPI_FIFO_BYTES                  ( 32u )
#define UT_OSPI_FILL_BYTE                   ( 0xA5u )

/** Data length that needs two DMA blocks and the sizes of the two blocks */
#define UT_OSPI_DMA_LONG_LENGTH             ( 70000u )
#define UT_OSPI_DMA_FIRST_BLOCK             ( 65532u )
#define UT_OSPI_DMA_SECOND_BLOCK            ( 4468u )

/** Length of a DMA transfer of a few words */
#define UT_OSPI_DMA_SHORT_LENGTH            ( 16u )

/** Polling request */
#define UT_OSPI_POLL_MASK                   ( 0x01u )
#define UT_OSPI_POLL_MATCH                  ( 0x00u )
#define UT_OSPI_POLL_INTERVAL               ( 16u )
#define UT_OSPI_POLL_TIMEOUT_CALLS          ( 3u )
#define UT_OSPI_POLL_LENGTH_TOO_LONG        ( 5u )
#define UT_OSPI_POLL_MASK_TWO_BYTES         ( 0xFFFFu )
#define UT_OSPI_POLL_MASK_TOO_WIDE          ( 0x1FFu )

/** Memory-mapped timeout (memory clock cycles) and a timeout that is too long */
#define UT_OSPI_MAPPED_TIMEOUT              ( 1000u )
#define UT_OSPI_MAPPED_TIMEOUT_TOO_LONG     ( 0x10000u )

/** Base addresses of the memory-mapped windows */
#define UT_OSPI_MAPPED_BASE_1               ( 0x90000000u )
#define UT_OSPI_MAPPED_BASE_2               ( 0x70000000u )

/** HyperBus timing */
#define UT_OSPI_HYPER_ACCESS_CYCLES         ( 7u )

/** HyperBus access time below the six cycles of ES0491 */
#define UT_OSPI_HYPER_ACCESS_FIVE           ( 5u )
#define UT_OSPI_HYPER_RECOVERY_CYCLES       ( 4u )
#define UT_OSPI_HYPER_CYCLES_TOO_LONG       ( 256u )

/** Priorities, tuning phases */
#define UT_OSPI_IRQ_PRIO                    ( 5u )
#define UT_OSPI_PHASE_FIRST                 ( 2u )
#define UT_OSPI_PHASE_LAST                  ( 9u )
#define UT_OSPI_PHASE_MIN_WIDTH             ( 3u )
#define UT_OSPI_PHASE_PASS_FIRST            ( 4u )
#define UT_OSPI_PHASE_PASS_LAST             ( 7u )
#define UT_OSPI_UNIT_COUNT                  ( 40u )

/** I/O manager */
#define UT_OSPI_REQ2ACK_CYCLES              ( 12u )
#define UT_OSPI_REQ2ACK_CYCLES_TOO_LONG     ( 257u )

/** Size of the register snapshot buffer and number of GPIO configurations stored */
#define UT_OSPI_GPIO_MAX                    ( 16u )

/** Calls of Ospi_Task that are enough to serve a request */
#define UT_OSPI_TASK_CALLS                  ( 4u )

/** Not an item of any list */
#define UT_OSPI_INVALID_ITEM                ( 99u )

/** Non power of two memory size and a memory size above the limit */
#define UT_OSPI_SIZE_NOT_POWER              ( 0x300000u )
#define UT_OSPI_SIZE_ABOVE_LIMIT            ( 0x80000001u )

/** Prescaler test values: kernel clock, target clocks and the expected prescalers and clocks */
#define UT_OSPI_PRESCALER_KERNEL_CLK        ( 100000000u )
#define UT_OSPI_PRESCALER_TARGET_ROUND      ( 30000000u )
#define UT_OSPI_PRESCALER_ROUND_FIELD       ( 3u )
#define UT_OSPI_PRESCALER_ROUND_CLK         ( 25000000u )
#define UT_OSPI_PRESCALER_TARGET_TOO_LOW    ( 300000u )
#define UT_OSPI_PRESCALER_TARGET_ABOVE      ( 400000000u )
#define UT_OSPI_PRESCALER_SENTINEL          ( 0xFFFFFFFFu )

/** Octal and quad numbers of data pins */
#define UT_OSPI_QUAD_PINS                   ( 4u )
#define UT_OSPI_OCTAL_PINS                  ( 8u )
#define UT_OSPI_DUAL_PINS                   ( 2u )
#define UT_OSPI_THREE_PINS                  ( 3u )

/** Lowest and highest memory size, the DEVSIZE field of the highest size and of 1 MiB */
#define UT_OSPI_SIZE_MIN                    ( 2u )
#define UT_OSPI_SIZE_LIMIT                  ( 0x80000000u )
#define UT_OSPI_DEVSIZE_LIMIT               ( 30u )
#define UT_OSPI_MEM_SIZE_1MIB               ( 0x100000u )
#define UT_OSPI_DEVSIZE_1MIB                ( 19u )

/** Levels of the FIFO the tests set */
#define UT_OSPI_FLEVEL_TWO                  ( 2u )
#define UT_OSPI_FLEVEL_ONE                  ( 1u )

/** Data length of a DMA transfer of two bytes beyond a word and the size of an odd-sized request */
#define UT_OSPI_ODD_LENGTH                  ( 3u )
#define UT_OSPI_EVEN_LENGTH                 ( 4u )
#define UT_OSPI_OCTAL_DUMMY_CYCLES          ( 10u )
#define UT_OSPI_MAPPED_WRITE_ALTERNATE      ( 0x5Au )

/** Value of the data length register for two bytes (device errata bug AB#2104) */
#define UT_OSPI_DLR_TWO_BYTES               ( 1u )

/** Size of the memory that a Macronix OctaRAM can address (device errata bug AB#2103) */
#define UT_OSPI_OCTARAM_LIMIT_BYTES         ( 0x800000u )

/** Bits 7 and 30 of OCTOSPI_CR: the position of the MSEL bit on the device lines (device errata bug AB#2100) */
#define UT_OSPI_CR_MSEL_BITS                ( ( 1u << 7u ) | ( 1u << 30u ) )

/** Memory of one Gbyte, the 256 Mbyte limit of the indirect write and a write of two bytes */
#define UT_OSPI_BIG_MEM_SIZE_BYTES          ( 0x40000000u )
#define UT_OSPI_WRITE_LIMIT_BYTES           ( 0x10000000u )
#define UT_OSPI_WRITE_PAIR_LENGTH           ( 2u )

/** Indices of the data pins and of the stored GPIO configurations */
#define UT_OSPI_IDX_2                       ( 2u )
#define UT_OSPI_IDX_3                       ( 3u )
#define UT_OSPI_IDX_4                       ( 4u )
#define UT_OSPI_IDX_5                       ( 5u )
#define UT_OSPI_IDX_6                       ( 6u )
#define UT_OSPI_IDX_7                       ( 7u )

/** Mask of one byte */
#define UT_OSPI_BYTE_MASK                   ( 0xFFu )

/** Memory type table size */
#define UT_OSPI_PLAIN_TYPE_CNT              ( 5u )
/** Rcc activations of the I/O manager clock: after the refused one, after the whole sequence of the test */
#define UT_OSPI_RCC_CNT_REFUSED             ( 2u )
#define UT_OSPI_RCC_CNT_SEQUENCE            ( 4u )

/* ===================== VARIANTS OF STM32H7 AND PIN SELECTION ===================== */

#if defined(OSPI_LINE_XSPI)
/** STM32H7R / STM32H7S: XSPI1 / XSPI2, XSPIM, kernel clock PLL2S, HPDMA1 */
#define UT_OSPI1                            ( XSPI1 )
#define UT_OSPI2                            ( XSPI2 )
#define UT_OSPIM                            ( XSPIM )
#define UT_OSPI_CLK_SRC_1_PLL               ( OSPI_CLK_SRC_OSPI1_PLL2S )
#define UT_OSPI_RCC_1_PLL                   ( RCC_PERIPH_XSPI1_PLL2S )
#define UT_OSPI_RCC_2_HCLK                  ( RCC_PERIPH_XSPI2_HCLK )
#define UT_OSPI_RCC_IOM                     ( RCC_PERIPH_XSPIM )
#define UT_OSPI_IRQ_1                       ( NVIC_PERIPH_IRQ_XSPI1 )
#define UT_OSPI_IRQ_2                       ( NVIC_PERIPH_IRQ_XSPI2 )
#define UT_OSPI_DMA_REQ_1                   ( GPDMA_REQ_HPDMA1_XSPI1 )
#define UT_OSPI_DMA_PERIPH                  ( OSPI_DMA_PERIPH_2 )

/** Results of the requests the errata of the OCTOSPI refuse: the XSPI accepts them */
#define UT_OSPI_QUAD_DQS_RESULT             ( OSPI_REQUEST_OK )
#define UT_OSPI_AND_MASK0_RESULT            ( OSPI_REQUEST_OK )
#define UT_OSPI_ES0478_RESULT               ( OSPI_REQUEST_OK )
#define UT_OSPI_ES0491_RESULT               ( OSPI_REQUEST_OK )

/** Routing of the XSPIM: the MODE bit of XSPIM_CR, no port configuration register */
#define UT_OSPI_IOM_MODE_BIT                ( OCTOSPIM_CR_MODE )
#define UT_OSPI_PCR_SIGNALS_OSPI1           ( 0u )
#define UT_OSPI_PCR_SIGNALS_OSPI2           ( 0u )
#define UT_OSPI_PCR_NCS_OSPI1               ( 0u )
#define UT_OSPI_PCR_NCS_OSPI2               ( 0u )

#define UT_OSPI_CLK_PIN                     OSPI_CLK_PIN_PORT1_PO4
#define UT_OSPI_NCLK_PIN                    OSPI_NCLK_PIN_PORT1_PO5
#define UT_OSPI_NCS_PIN                     OSPI_NCS_PIN_PORT1_PO0
#define UT_OSPI_DQS_PIN                     OSPI_DQS_PIN_PORT1_PO2
#define UT_OSPI_IO0_PIN                     OSPI_IO0_PIN_PORT1_PP0
#define UT_OSPI_IO1_PIN                     OSPI_IO1_PIN_PORT1_PP1
#define UT_OSPI_IO2_PIN                     OSPI_IO2_PIN_PORT1_PP2
#define UT_OSPI_IO3_PIN                     OSPI_IO3_PIN_PORT1_PP3
#define UT_OSPI_IO4_PIN                     OSPI_IO4_PIN_PORT1_PP4
#define UT_OSPI_IO5_PIN                     OSPI_IO5_PIN_PORT1_PP5
#define UT_OSPI_IO6_PIN                     OSPI_IO6_PIN_PORT1_PP6
#define UT_OSPI_IO7_PIN                     OSPI_IO7_PIN_PORT1_PP7
#define UT_OSPI_SWAPPED_CLK_PIN             OSPI_CLK_PIN_PORT2_PN6
#define UT_OSPI_SWAPPED_NCS_PIN             OSPI_NCS_PIN_PORT2_PN1
#define UT_OSPI_SWAPPED_IO0_PIN             OSPI_IO0_PIN_PORT2_PN2
#define UT_OSPI_SWAPPED_IO1_PIN             OSPI_IO1_PIN_PORT2_PN3
#define UT_OSPI_SWAPPED_IO2_PIN             OSPI_IO2_PIN_PORT2_PN4
#define UT_OSPI_SWAPPED_IO3_PIN             OSPI_IO3_PIN_PORT2_PN5
#elif defined(OSPI_LINE_HAS_PERIPH_1)
/** STM32H72x / H73x / H7A3 / H7B0 / H7B3: OCTOSPI1 / OCTOSPI2, OCTOSPIM, kernel clock PLL1Q, no DMA */
#define UT_OSPI1                            ( OCTOSPI1 )
#define UT_OSPI2                            ( OCTOSPI2 )
#define UT_OSPIM                            ( OCTOSPIM )
#define UT_OSPI_CLK_SRC_1_PLL               ( OSPI_CLK_SRC_OSPI1_PLL1Q )
#define UT_OSPI_RCC_1_PLL                   ( RCC_PERIPH_OSPI1_PLL1Q )
#define UT_OSPI_RCC_2_HCLK                  ( RCC_PERIPH_OSPI2_HCLK )
#define UT_OSPI_RCC_IOM                     ( RCC_PERIPH_IOMNGR )
#define UT_OSPI_IRQ_1                       ( NVIC_PERIPH_IRQ_OCTOSPI1 )
#define UT_OSPI_IRQ_2                       ( NVIC_PERIPH_IRQ_OCTOSPI2 )
#define UT_OSPI_DMA_REQ_1                   ( GPDMA_REQ_NONE )
#define UT_OSPI_DMA_PERIPH                  ( OSPI_DMA_PERIPH_1 )

/** Results of the requests the errata of the OCTOSPI refuse (ES0491 and ES0478 / only one of them) */
#define UT_OSPI_QUAD_DQS_RESULT             ( OSPI_REQUEST_ERROR )
#define UT_OSPI_AND_MASK0_RESULT            ( OSPI_REQUEST_ERROR )
#if defined(STM32H7A3xx)  || \
    defined(STM32H7A3xxQ) || \
    defined(STM32H7B0xx)  || \
    defined(STM32H7B0xxQ) || \
    defined(STM32H7B3xx)  || \
    defined(STM32H7B3xxQ)
#define UT_OSPI_ES0478_RESULT               ( OSPI_REQUEST_ERROR )
#define UT_OSPI_ES0491_RESULT               ( OSPI_REQUEST_OK )
#else
#define UT_OSPI_ES0478_RESULT               ( OSPI_REQUEST_OK )
#define UT_OSPI_ES0491_RESULT               ( OSPI_REQUEST_ERROR )
#endif

/** Routing of the OCTOSPIM: no MODE bit, the port configuration registers (RM0468 / RM0455 OCTOSPIM_PnCR):
 *  the clock, DQS and data signals of OCTOSPI1 (IO[3:0] / IO[7:4] of OCTOSPI1 = source 0 / 1) or of OCTOSPI2
 *  (source 2 / 3), the chip select of OCTOSPI1 / OCTOSPI2 */
#define UT_OSPI_IOM_MODE_BIT                ( 0u )
#define UT_OSPI_IO_SRC_OSPI1_HIGH           ( 1u )
#define UT_OSPI_IO_SRC_OSPI2_LOW            ( 2u )
#define UT_OSPI_IO_SRC_OSPI2_HIGH           ( 3u )
#define UT_OSPI_PCR_SIGNALS_OSPI1           ( OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_DQSEN | OCTOSPIM_PCR_IOLEN | \
                                              OCTOSPIM_PCR_IOHEN | \
                                              ( UT_OSPI_IO_SRC_OSPI1_HIGH << OCTOSPIM_PCR_IOHSRC_Pos ) )
#define UT_OSPI_PCR_SIGNALS_OSPI2           ( OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_CLKSRC | OCTOSPIM_PCR_DQSEN | \
                                              OCTOSPIM_PCR_DQSSRC | OCTOSPIM_PCR_IOLEN | OCTOSPIM_PCR_IOHEN | \
                                              ( UT_OSPI_IO_SRC_OSPI2_LOW  << OCTOSPIM_PCR_IOLSRC_Pos ) | \
                                              ( UT_OSPI_IO_SRC_OSPI2_HIGH << OCTOSPIM_PCR_IOHSRC_Pos ) )
#define UT_OSPI_PCR_NCS_OSPI1               ( OCTOSPIM_PCR_NCSEN )
#define UT_OSPI_PCR_NCS_OSPI2               ( OCTOSPIM_PCR_NCSEN | OCTOSPIM_PCR_NCSSRC )

#define UT_OSPI_CLK_PIN                     OSPI_CLK_PIN_PORT1_PB2
#define UT_OSPI_NCLK_PIN                    OSPI_NCLK_PIN_PORT1_PB12
#define UT_OSPI_NCS_PIN                     OSPI_NCS_PIN_PORT1_PE11
#define UT_OSPI_DQS_PIN                     OSPI_DQS_PIN_PORT1_PC5
#define UT_OSPI_IO0_PIN                     OSPI_IO0_PIN_PORT1_PD11
#define UT_OSPI_IO1_PIN                     OSPI_IO1_PIN_PORT1_PD12
#define UT_OSPI_IO2_PIN                     OSPI_IO2_PIN_PORT1_PE2
#define UT_OSPI_IO3_PIN                     OSPI_IO3_PIN_PORT1_PD13
#define UT_OSPI_IO4_PIN                     OSPI_IO4_PIN_PORT1_PD4
#define UT_OSPI_IO5_PIN                     OSPI_IO5_PIN_PORT1_PD5
#define UT_OSPI_IO6_PIN                     OSPI_IO6_PIN_PORT1_PD6
#define UT_OSPI_IO7_PIN                     OSPI_IO7_PIN_PORT1_PD7
#define UT_OSPI_SWAPPED_CLK_PIN             OSPI_CLK_PIN_PORT2_PF4
#define UT_OSPI_SWAPPED_NCS_PIN             OSPI_NCS_PIN_PORT2_PG12
#define UT_OSPI_SWAPPED_IO0_PIN             OSPI_IO0_PIN_PORT2_PF0
#define UT_OSPI_SWAPPED_IO1_PIN             OSPI_IO1_PIN_PORT2_PF1
#define UT_OSPI_SWAPPED_IO2_PIN             OSPI_IO2_PIN_PORT2_PF2
#define UT_OSPI_SWAPPED_IO3_PIN             OSPI_IO3_PIN_PORT2_PF3
#else
/* STM32H742 .. H757: no OCTOSPI, only the NoPeriph test runs */
#endif /* OSPI_LINE_XSPI */

/* ======================= FORWARD DECLARATIONS ============================= */

static void UtOspi_HwModel_ClearDcr1( void );

#if defined(OSPI_LINE_HAS_PERIPH_1)
static ospi_Config_t  UtOspi_Config( void );
static void           UtOspi_SetOctalPins( ospi_Config_t * const config );
static void           UtOspi_Mocks( void );
static void           UtOspi_InitOk( const ospi_Config_t * const config );
static ospi_Command_t UtOspi_ReadCommand( void );
static ospi_Command_t UtOspi_WriteCommand( void );
static ospi_Command_t UtOspi_StatusCommand( void );
static ospi_Command_t UtOspi_HyperCommand( void );
static void           UtOspi_InitMode( ospi_XferMode_t xferMode );
static void           UtOspi_SetStatus( uint32_t fifoLevel, uint32_t flags );
static uint32_t       UtOspi_Mtyp( void );
static uint32_t       UtOspi_Fthres( void );
static void           UtOspi_Snapshot( void );
static void           UtOspi_AssertUnchanged( void );
static void           UtOspi_HwModel_ClearTcfOnFcr( void );
static void           UtOspi_AssertMselCleared( void );
static void           UtOspi_AssertPorts( uint32_t port1Value, uint32_t port2Value );
static void           UtOspi_CompleteCallback( ospi_PeriphId_t periphId );
static void           UtOspi_PollCallback( ospi_PeriphId_t periphId, ospi_PollResult_t pollResult );
static void           UtOspi_ErrorCallback( ospi_PeriphId_t periphId, ospi_XferError_t xferError );
static ospi_TestResult_t UtOspi_TuningTest( ospi_PeriphId_t periphId );
#endif

/* ========================== LOCAL VARIABLES ================================ */

#if defined(OSPI_LINE_HAS_PERIPH_1)
/** Kernel clock returned by the Rcc stub and the state of the Rcc stub */
static rcc_FreqHz_t       utOspi_KernelClk;
static rcc_RequestState_t utOspi_RccClkState;

/** AHB divider returned by the Rcc stub */
static rcc_ClkBusDiv_t    utOspi_AhbDivider;

/** Rcc activation and deactivation counters and the last identifications */
static rcc_RequestState_t utOspi_RccActiveState;
static uint32_t           utOspi_RccActiveCnt;
static uint32_t           utOspi_RccInactiveCnt;
static rcc_PeriphId_t     utOspi_RccActiveId;
static rcc_PeriphId_t     utOspi_RccInactiveId;

/** GPIO configurations stored by the Gpio stub */
static gpio_Config_t      utOspi_GpioConfig[ UT_OSPI_GPIO_MAX ];
static uint32_t           utOspi_GpioCnt;
static gpio_RequestState_t utOspi_GpioState;

/** Interrupt handler and priority registered by the module */
static nvic_IsrCallback_t utOspi_Isr;
static nvic_PeriphIrqList_t utOspi_IsrLine;
static nvic_IrqPrio_t     utOspi_NvicPrio;
static nvic_RequestState_t utOspi_NvicPrioState;
static uint32_t           utOspi_NvicActiveCnt;
static uint32_t           utOspi_NvicInactiveCnt;

/** DMA configuration and transfer configuration stored by the Gpdma stub, DMA call counters */
static gpdma_ConfigStruct_t   utOspi_DmaConfig;
static gpdma_TransferConfig_t utOspi_DmaXfer;
static uint32_t           utOspi_DmaInitCnt;
static uint32_t           utOspi_DmaActiveCnt;
static uint32_t           utOspi_DmaInactiveCnt;

/** Delay block stub state */
static dlyb_Config_t      utOspi_DlybConfig;
static uint32_t           utOspi_DlybInitCnt;
static uint32_t           utOspi_DlybDeinitCnt;
static uint32_t           utOspi_DlybTuneCnt;
static dlyb_TuningConfig_t utOspi_DlybTuning;
static dlyb_RequestState_t utOspi_DlybLengthState;
static ospi_PeriphId_t    utOspi_TestPeriph;
static uint32_t           utOspi_TestCallCnt;
static uint32_t           utOspi_TestPassFirst;
static uint32_t           utOspi_TestPassLast;
static uint32_t           utOspi_TestPhase;

/** Callback counters and the last callback values */
static uint32_t           utOspi_CompleteCnt;
static uint32_t           utOspi_PollCnt;
static ospi_PollResult_t  utOspi_PollResult;
static uint32_t           utOspi_ErrorCnt;
static ospi_XferError_t   utOspi_ErrorMask;

/** Register snapshot taken by UtOspi_Snapshot */
static ospi_PeriphReg_t   utOspi_RegSnapshot;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* ============================ TEST FIXTURE ================================= */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );
#if defined(OSPI_LINE_HAS_PERIPH_1)
    utOspi_KernelClk       = UT_OSPI_KERNEL_CLK_HZ;
    utOspi_RccClkState     = RCC_REQUEST_OK;
    utOspi_AhbDivider      = RCC_AHB_DIVIDER_1;
    utOspi_RccActiveState  = RCC_REQUEST_OK;
    utOspi_RccActiveCnt    = 0u;
    utOspi_RccInactiveCnt  = 0u;
    utOspi_GpioCnt         = 0u;
    utOspi_GpioState       = GPIO_REQUEST_OK;
    utOspi_Isr             = OSPI_NULL_PTR;
    utOspi_NvicActiveCnt   = 0u;
    utOspi_NvicPrio        = 0u;
    utOspi_NvicPrioState   = NVIC_REQUEST_OK;
    utOspi_NvicInactiveCnt = 0u;
    utOspi_DmaInitCnt      = 0u;
    utOspi_DmaActiveCnt    = 0u;
    utOspi_DmaInactiveCnt  = 0u;
    utOspi_DlybInitCnt     = 0u;
    utOspi_DlybDeinitCnt   = 0u;
    utOspi_DlybTuneCnt     = 0u;
    utOspi_DlybLengthState = DLYB_REQUEST_OK;
    utOspi_TestCallCnt     = 0u;
    utOspi_TestPassFirst   = UT_OSPI_PHASE_PASS_FIRST;
    utOspi_TestPassLast    = UT_OSPI_PHASE_PASS_LAST;
    utOspi_CompleteCnt     = 0u;
    utOspi_PollCnt         = 0u;
    utOspi_ErrorCnt        = 0u;
    utOspi_ErrorMask       = 0u;
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


void tearDown( void )
{
    ( void )RegMem_Set_ModelInactive();
}

/* ============================ HELPER FUNCTIONS ============================== */

/** HW model: the device configuration register 1 does not hold what is written (the read-back fails) */
static void UtOspi_HwModel_ClearDcr1( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    __atomic_store_n( &UT_OSPI1->DCR1, 0u, __ATOMIC_SEQ_CST );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

#if defined(OSPI_LINE_HAS_PERIPH_1)

/** HW model: a write of the transfer complete clear bit to the flag clear register clears the transfer complete flag */
static void UtOspi_HwModel_ClearTcfOnFcr( void )
{
    if( 0u != ( UT_OSPI1->FCR & OCTOSPI_FCR_CTCF ) )
    {
        __atomic_store_n( &UT_OSPI1->SR, ( UT_OSPI1->SR & ~OCTOSPI_SR_TCF ), __ATOMIC_SEQ_CST );
        __atomic_store_n( &UT_OSPI1->FCR, 0u, __ATOMIC_SEQ_CST );
    }
    else
    {
        /* No flag clear request */
    }
}


/** Requires that the external memory select bit (bit 7 or bit 30 of the control register) is cleared */
static void UtOspi_AssertMselCleared( void )
{
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & UT_OSPI_CR_MSEL_BITS ) );
}


/**
 * Requires the port configuration registers OCTOSPIM_PCR1 / PCR2 of STM32H72x / H73x / H7A3 / H7B0 / H7B3 (the XSPIM of
 * STM32H7R / STM32H7S has none, nothing is checked there)
 */
static void UtOspi_AssertPorts( uint32_t port1Value, uint32_t port2Value )
{
#if defined(OCTOSPIM_PCR_CLKEN)
    TEST_ASSERT_EQUAL_HEX32( port1Value, UT_OSPIM->PCR[ OSPI_IO_PORT_1 ] );
    TEST_ASSERT_EQUAL_HEX32( port2Value, UT_OSPIM->PCR[ OSPI_IO_PORT_2 ] );
#else
    (void)port1Value;
    (void)port2Value;
#endif /* OCTOSPIM_PCR_CLKEN */
}


/** Rcc stub: the kernel clock of every OCTOSPI clock identification */
static rcc_RequestState_t UtOspi_RccClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    ( void )periphId;
    ( void )callCnt;
    *periphClk = utOspi_KernelClk;

    return ( utOspi_RccClkState );
}


/** Rcc stub: the AHB divider */
static rcc_RequestState_t UtOspi_RccDividerStub( rcc_ClkBusId_t clkBusId,
                                                 rcc_ClkBusDiv_t * const clkBusDivider,
                                                 int callCnt )
{
    ( void )clkBusId;
    ( void )callCnt;
    *clkBusDivider = utOspi_AhbDivider;

    return ( RCC_REQUEST_OK );
}


/** Rcc stub: counts the activations and stores the identification */
static rcc_RequestState_t UtOspi_RccActiveStub( rcc_PeriphId_t periphId, int callCnt )
{
    ( void )callCnt;
    utOspi_RccActiveId = periphId;
    utOspi_RccActiveCnt++;

    return ( utOspi_RccActiveState );
}


/** Rcc stub: counts the deactivations and stores the identification */
static rcc_RequestState_t UtOspi_RccInactiveStub( rcc_PeriphId_t periphId, int callCnt )
{
    ( void )callCnt;
    utOspi_RccInactiveId = periphId;
    utOspi_RccInactiveCnt++;

    return ( RCC_REQUEST_OK );
}


/** Gpio stub: stores the configuration */
static gpio_RequestState_t UtOspi_GpioStub( gpio_Config_t * gpioConfig, int callCnt )
{
    ( void )callCnt;

    if( UT_OSPI_GPIO_MAX > utOspi_GpioCnt )
    {
        utOspi_GpioConfig[ utOspi_GpioCnt ] = *gpioConfig;
    }
    else
    {
        /* The table is full, the configuration is not stored */
    }

    utOspi_GpioCnt++;

    return ( utOspi_GpioState );
}


/** Nvic stub: stores the registered handler and the line */
static nvic_RequestState_t UtOspi_NvicHandlerStub( nvic_PeriphIrqList_t irqId,
                                                   const nvic_IsrCallback_t irqHandler,
                                                   int callCnt )
{
    ( void )callCnt;
    utOspi_Isr     = irqHandler;
    utOspi_IsrLine = irqId;

    return ( NVIC_REQUEST_OK );
}


/** Nvic stub: stores the priority */
static nvic_RequestState_t UtOspi_NvicSetPrioStub( nvic_PeriphIrqList_t irqId, nvic_IrqPrio_t irqPrio, int callCnt )
{
    ( void )irqId;
    ( void )callCnt;
    utOspi_NvicPrio = irqPrio;

    return ( utOspi_NvicPrioState );
}


/** Nvic stub: returns the stored priority */
static nvic_RequestState_t UtOspi_NvicGetPrioStub( nvic_PeriphIrqList_t irqId, nvic_IrqPrio_t * irqPrio, int callCnt )
{
    ( void )irqId;
    ( void )callCnt;
    *irqPrio = utOspi_NvicPrio;

    return ( utOspi_NvicPrioState );
}


/** Nvic stub: counts the activations */
static nvic_RequestState_t UtOspi_NvicActiveStub( nvic_PeriphIrqList_t irqId, int callCnt )
{
    ( void )irqId;
    ( void )callCnt;
    utOspi_NvicActiveCnt++;

    return ( NVIC_REQUEST_OK );
}


/** Nvic stub: counts the deactivations */
static nvic_RequestState_t UtOspi_NvicInactiveStub( nvic_PeriphIrqList_t irqId, int callCnt )
{
    ( void )irqId;
    ( void )callCnt;
    utOspi_NvicInactiveCnt++;

    return ( NVIC_REQUEST_OK );
}


/** Gpdma stub: stores the configuration and the transfer configuration of the last initialization */
static gpdma_RequestState_t UtOspi_DmaInitStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    ( void )callCnt;
    utOspi_DmaConfig = *configStruct;
    utOspi_DmaXfer   = *configStruct->TransferConfig;
    utOspi_DmaInitCnt++;

    return ( GPDMA_REQUEST_OK );
}


/** Gpdma stub: counts the channel activations */
static gpdma_RequestState_t UtOspi_DmaActiveStub( gpdma_PeriphId_t periphId,
                                                  gpdma_ChannelId_t channelId,
                                                  int callCnt )
{
    ( void )periphId;
    ( void )channelId;
    ( void )callCnt;
    utOspi_DmaActiveCnt++;

    return ( GPDMA_REQUEST_OK );
}


/** Gpdma stub: counts the channel deactivations */
static gpdma_RequestState_t UtOspi_DmaInactiveStub( gpdma_PeriphId_t periphId,
                                                    gpdma_ChannelId_t channelId,
                                                    int callCnt )
{
    ( void )periphId;
    ( void )channelId;
    ( void )callCnt;
    utOspi_DmaInactiveCnt++;

    return ( GPDMA_REQUEST_OK );
}


/** Dlyb stub: the default configuration is zero */
static dlyb_RequestState_t UtOspi_DlybDefaultStub( dlyb_Config_t * const dlybConfig, int callCnt )
{
    ( void )callCnt;
    ( void )memset( dlybConfig, 0, sizeof( *dlybConfig ) );

    return ( DLYB_REQUEST_OK );
}


/** Dlyb stub: stores the configuration */
static dlyb_RequestState_t UtOspi_DlybInitStub( const dlyb_Config_t * const dlybConfig, int callCnt )
{
    ( void )callCnt;
    utOspi_DlybConfig = *dlybConfig;
    utOspi_DlybInitCnt++;

    return ( DLYB_REQUEST_OK );
}


/** Dlyb stub: counts the deinitializations */
static dlyb_RequestState_t UtOspi_DlybDeinitStub( dlyb_PeriphId_t periphId, int callCnt )
{
    ( void )periphId;
    ( void )callCnt;
    utOspi_DlybDeinitCnt++;

    return ( DLYB_REQUEST_OK );
}


/** Dlyb stub: the length detection */
static dlyb_RequestState_t UtOspi_DlybLengthStub( dlyb_PeriphId_t periphId,
                                                  dlyb_UnitCnt_t * const unitDelayCount,
                                                  int callCnt )
{
    ( void )periphId;
    ( void )callCnt;
    *unitDelayCount = UT_OSPI_UNIT_COUNT;

    return ( utOspi_DlybLengthState );
}


/** Dlyb stub: runs the test callback of the tuning configuration for every phase, the middle of the passing window
 *  is chosen like the Dlyb module does it */
static dlyb_RequestState_t UtOspi_DlybTuningStub( dlyb_PeriphId_t periphId,
                                                  const dlyb_TuningConfig_t * const tuningConfig,
                                                  dlyb_TuningResult_t * const tuningResult,
                                                  int callCnt )
{
    dlyb_RequestState_t retState   = DLYB_REQUEST_ERROR;
    dlyb_TestResult_t   testResult = DLYB_TEST_FAIL;
    uint32_t            passCnt    = 0u;

    ( void )periphId;
    ( void )callCnt;
    utOspi_DlybTuneCnt++;
    utOspi_DlybTuning = *tuningConfig;

    for( uint32_t phase = tuningConfig->FirstPhase;
         ( tuningConfig->LastPhase >= phase );
         phase++ )
    {
        utOspi_TestPhase = phase;

        testResult = tuningConfig->TestCallback( tuningConfig->Context );

        if( DLYB_TEST_PASS == testResult )
        {
            passCnt++;
        }
        else
        {
            /* The phase does not pass */
        }
    }

    if( ( 0u                           != passCnt ) &&
        ( tuningConfig->MinWindowWidth <= passCnt )    )
    {
        tuningResult->WindowWidth = (dlyb_Phase_t)passCnt;
        retState                  = DLYB_REQUEST_OK;
    }
    else
    {
        tuningResult->WindowWidth = 0u;
        retState                  = DLYB_REQUEST_ERROR;
    }

    return ( retState );
}


/** The test of the application: passes for the phases of the window of the test */
static ospi_TestResult_t UtOspi_TuningTest( ospi_PeriphId_t periphId )
{
    ospi_TestResult_t testResult = OSPI_TEST_FAIL;

    utOspi_TestPeriph = periphId;
    utOspi_TestCallCnt++;

    if( ( utOspi_TestPassFirst <= utOspi_TestPhase ) &&
        ( utOspi_TestPassLast  >= utOspi_TestPhase )    )
    {
        testResult = OSPI_TEST_PASS;
    }
    else
    {
        testResult = OSPI_TEST_FAIL;
    }

    return ( testResult );
}


/** Counts the complete callbacks */
static void UtOspi_CompleteCallback( ospi_PeriphId_t periphId )
{
    ( void )periphId;
    utOspi_CompleteCnt++;
}


/** Stores the poll callbacks */
static void UtOspi_PollCallback( ospi_PeriphId_t periphId, ospi_PollResult_t pollResult )
{
    ( void )periphId;
    utOspi_PollCnt++;
    utOspi_PollResult = pollResult;
}


/** Stores the error callbacks */
static void UtOspi_ErrorCallback( ospi_PeriphId_t periphId, ospi_XferError_t xferError )
{
    ( void )periphId;
    utOspi_ErrorCnt++;
    utOspi_ErrorMask = xferError;
}


/** Sets the mocks of the modules the Ospi module uses for the nominal behaviour (the stubs store the calls) */
static void UtOspi_Mocks( void )
{
    Rcc_Set_PeriphActive_Stub( UtOspi_RccActiveStub );
    Rcc_Set_PeriphInactive_Stub( UtOspi_RccInactiveStub );
    Rcc_Get_PeriphClk_Stub( UtOspi_RccClkStub );
    Rcc_Get_ClkBusDivider_Stub( UtOspi_RccDividerStub );
    Gpio_Init_Stub( UtOspi_GpioStub );
    Nvic_Set_PeriphIrq_Handler_Stub( UtOspi_NvicHandlerStub );
    Nvic_Set_PeriphIrq_Prio_Stub( UtOspi_NvicSetPrioStub );
    Nvic_Get_PeriphIrq_Prio_Stub( UtOspi_NvicGetPrioStub );
    Nvic_Set_PeriphIrq_Active_Stub( UtOspi_NvicActiveStub );
    Nvic_Set_PeriphIrq_Inactive_Stub( UtOspi_NvicInactiveStub );
    Gpdma_Get_DefaultConfig_IgnoreAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Init_Stub( UtOspi_DmaInitStub );
    Gpdma_Set_InterruptActive_IgnoreAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelActive_Stub( UtOspi_DmaActiveStub );
    Gpdma_Set_ChannelInactive_Stub( UtOspi_DmaInactiveStub );
    Dlyb_Get_DefaultConfig_Stub( UtOspi_DlybDefaultStub );
    Dlyb_Init_Stub( UtOspi_DlybInitStub );
    Dlyb_Deinit_Stub( UtOspi_DlybDeinitStub );
    Dlyb_Set_LengthDetect_Stub( UtOspi_DlybLengthStub );
    Dlyb_Set_Tuning_Stub( UtOspi_DlybTuningStub );
}


/** Valid configuration of the first instance: POLL mode, quad lines, standard 16 MiB memory at 50 MHz */
static ospi_Config_t UtOspi_Config( void )
{
    ospi_Config_t config;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_DefaultConfig( &config ) );

    config.PeriphId                    = OSPI_PERIPH_1;
    config.ClkSrc                      = UT_OSPI_CLK_SRC_1_PLL;
    config.XferMode                    = OSPI_XFER_MODE_POLL;
    config.ChipSelect                  = OSPI_CHIP_SELECT_1;
    config.Memory.Type                 = OSPI_MEMORY_STANDARD;
    config.Memory.SizeBytes            = UT_OSPI_MEM_SIZE_BYTES;
    config.Memory.ClkFreq              = UT_OSPI_MEM_CLK_HZ;
    config.Memory.CsHighTime           = UT_OSPI_CS_HIGH_TIME;
    config.IrqPriority                 = UT_OSPI_IRQ_PRIO;
    config.ClkPin                      = UT_OSPI_CLK_PIN;
    config.NcsPin                      = UT_OSPI_NCS_PIN;
    config.DataPin[0]                  = UT_OSPI_IO0_PIN;
    config.DataPin[1]                  = UT_OSPI_IO1_PIN;
    config.DataPin[UT_OSPI_IDX_2]                  = UT_OSPI_IO2_PIN;
    config.DataPin[UT_OSPI_IDX_3]                  = UT_OSPI_IO3_PIN;
    config.Tuning.TestCallback         = UtOspi_TuningTest;
    config.Tuning.FirstPhase           = UT_OSPI_PHASE_FIRST;
    config.Tuning.LastPhase            = UT_OSPI_PHASE_LAST;
    config.Tuning.MinWindowWidth       = UT_OSPI_PHASE_MIN_WIDTH;
    config.XferCompleteCallback        = UtOspi_CompleteCallback;
    config.PollCallback                = UtOspi_PollCallback;
    config.ErrorCallback               = UtOspi_ErrorCallback;

    return ( config );
}


/** Adds the data pins IO4 .. IO7 to a configuration (the octal interface) */
static void UtOspi_SetOctalPins( ospi_Config_t * const config )
{
    config->DataPin[UT_OSPI_IDX_4] = UT_OSPI_IO4_PIN;
    config->DataPin[UT_OSPI_IDX_5] = UT_OSPI_IO5_PIN;
    config->DataPin[UT_OSPI_IDX_6] = UT_OSPI_IO6_PIN;
    config->DataPin[UT_OSPI_IDX_7] = UT_OSPI_IO7_PIN;
}


/** Initializes the first instance with the mocks of the nominal behaviour and requires success */
static void UtOspi_InitOk( const ospi_Config_t * const config )
{
    UtOspi_Mocks();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( config ) );
}


/** Quad read command: 0xEB, 24-bit address on four lines, dummy cycles, three data bytes on four lines */
static ospi_Command_t UtOspi_ReadCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = UT_OSPI_INSTR_QUAD_READ;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.Address         = UT_OSPI_ADDRESS;
    command.AddressMode     = OSPI_LINES_4;
    command.AddressSize     = OSPI_SIZE_24_BIT;
    command.DummyCycles     = UT_OSPI_DUMMY_CYCLES;
    command.DataMode        = OSPI_LINES_4;
    command.DataLength      = UT_OSPI_READ_LENGTH;

    return ( command );
}


/** Page program command: 0x02, 24-bit address on one line, data on one line */
static ospi_Command_t UtOspi_WriteCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = UT_OSPI_INSTR_PAGE_PROGRAM;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.Address         = UT_OSPI_ADDRESS;
    command.AddressMode     = OSPI_LINES_1;
    command.AddressSize     = OSPI_SIZE_24_BIT;
    command.DataMode        = OSPI_LINES_1;
    command.DataLength      = UT_OSPI_WRITE_LENGTH;

    return ( command );
}


/** Read status command: 0x05, one status byte on one line */
static ospi_Command_t UtOspi_StatusCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = UT_OSPI_INSTR_READ_STATUS;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.DataMode        = OSPI_LINES_1;
    command.DataLength      = 1u;

    return ( command );
}


/** HyperBus read command: 32-bit address and the data on eight lines, double transfer rate, data strobe */
static ospi_Command_t UtOspi_HyperCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Address         = UT_OSPI_ADDRESS;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.AddressDtr      = OSPI_FUNCTION_ACTIVE;
    command.DataMode        = OSPI_LINES_8;
    command.DataLength      = UT_OSPI_READ_LENGTH + 1u;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.DataStrobe      = OSPI_FUNCTION_ACTIVE;

    return ( command );
}


/** Initializes the first instance in the given transfer mode (the default test configuration) */
static void UtOspi_InitMode( ospi_XferMode_t xferMode )
{
    ospi_Config_t config = UtOspi_Config();

    config.XferMode = xferMode;
    UtOspi_InitOk( &config );
}


/** Sets the FIFO level and the flags of the status register of the first instance */
static void UtOspi_SetStatus( uint32_t fifoLevel, uint32_t flags )
{
    UT_OSPI1->SR = ( ( fifoLevel << OCTOSPI_SR_FLEVEL_Pos ) | flags );
}


/** Returns the memory type field of the first instance */
static uint32_t UtOspi_Mtyp( void )
{
    return ( ( UT_OSPI1->DCR1 & OCTOSPI_DCR1_MTYP ) >> OCTOSPI_DCR1_MTYP_Pos );
}


/** Returns the FIFO threshold field of the first instance */
static uint32_t UtOspi_Fthres( void )
{
    return ( ( UT_OSPI1->CR & OCTOSPI_CR_FTHRES ) >> OCTOSPI_CR_FTHRES_Pos );
}


/** Takes the snapshot of the registers of the first instance */
static void UtOspi_Snapshot( void )
{
    ( void )memcpy( &utOspi_RegSnapshot, (const void *)UT_OSPI1, sizeof( utOspi_RegSnapshot ) );
}


/** Requires that the registers of the first instance are the ones of the snapshot */
static void UtOspi_AssertUnchanged( void )
{
    TEST_ASSERT_EQUAL_MEMORY( &utOspi_RegSnapshot, (const void *)UT_OSPI1, sizeof( utOspi_RegSnapshot ) );
}

#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Ospi_Get_ModuleVersion() returns the version of the module.
 *
 * \par Expected results
 * - Version is 1.0.0.
 */
void Ut_Ospi_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const ospi_ModuleVersion_t version = Ospi_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ========================= DEFAULT CONFIGURATION =========================== */

/**
 * \brief   Ospi_Get_DefaultConfig() rejects a null pointer.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR is returned.
 */
void Ut_Ospi_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_DefaultConfig( OSPI_NULL_PTR ) );
}


/**
 * \brief   Ospi_Get_DefaultConfig() fills a safe configuration without pins and callbacks.
 *
 * \par Expected results
 * - OSPI_REQUEST_OK is returned.
 * - The first instance, the POLL mode, a standard memory, the idle low clock, no dual-quad.
 * - Every pin item is the unused item, every callback is null.
 */
void Ut_Ospi_Get_DefaultConfig_Call_FillsSafeDefaults( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( OSPI_PERIPH_1, config.PeriphId );
    TEST_ASSERT_EQUAL( OSPI_XFER_MODE_POLL, config.XferMode );
    TEST_ASSERT_EQUAL( OSPI_MEMORY_STANDARD, config.Memory.Type );
    TEST_ASSERT_EQUAL( OSPI_CLOCK_MODE_IDLE_LOW, config.Memory.ClockMode );
    TEST_ASSERT_EQUAL( OSPI_FUNCTION_INACTIVE, config.Memory.DualQuad );
    TEST_ASSERT_EQUAL( OSPI_CLK_PIN_UNUSED, config.ClkPin );
    TEST_ASSERT_EQUAL( OSPI_NCLK_PIN_UNUSED, config.NclkPin );
    TEST_ASSERT_EQUAL( OSPI_NCS_PIN_UNUSED, config.NcsPin );
    TEST_ASSERT_EQUAL( OSPI_DQS_PIN_UNUSED, config.DqsPin );
    TEST_ASSERT_EQUAL( OSPI_DATA_LINE_CNT, sizeof( config.DataPin ) / sizeof( config.DataPin[0] ) );

    for( uint32_t line = 0u;
         ( OSPI_DATA_LINE_CNT > line );
         line++ )
    {
        TEST_ASSERT_EQUAL( OSPI_DATA_PIN_UNUSED, config.DataPin[line] );
    }

    TEST_ASSERT_NULL( (void *)config.XferCompleteCallback );
    TEST_ASSERT_NULL( (void *)config.PollCallback );
    TEST_ASSERT_NULL( (void *)config.ErrorCallback );
    TEST_ASSERT_NULL( (void *)config.Tuning.TestCallback );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Every function of the module returns the error value on a device line without the peripheral.
 *
 * \par Expected results
 * - On STM32H742 .. H757 (no OCTOSPI) Ospi_Init, Ospi_Deinit, Ospi_Set_Abort, Ospi_Get_State and the pin functions
 *   return OSPI_REQUEST_ERROR,
 *   the version is still returned.
 * - The test is ignored on the lines that have the peripheral.
 */
void Ut_Ospi_NoPeriph_AllFunctions_ReturnError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    TEST_IGNORE_MESSAGE( "The device line has the OCTOSPI peripheral." );
#else
    ospi_Config_t  config;
    ospi_State_t   state;
    ospi_Command_t command;

    ( void )memset( &config, 0, sizeof( config ) );
    ( void )memset( &command, 0, sizeof( command ) );

    TEST_ASSERT_EQUAL( 0u, OSPI_PERIPH_CNT );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Deinit( (ospi_PeriphId_t)0u ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Abort( (ospi_PeriphId_t)0u ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_State( (ospi_PeriphId_t)0u, &state ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Command( (ospi_PeriphId_t)0u, &command ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitClkGpio( OSPI_CLK_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_DefaultConfig( &config ) );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT8( 1u, Ospi_Get_ModuleVersion().Major );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ===================== PRESCALER AND DEVICE SIZE =========================== */

/**
 * \brief   OspiPriv_PrescalerOfFreq() divides exactly when the kernel clock is a multiple of the target clock.
 *
 * \par Expected results
 * - The prescaler field is the divisor minus one, the achieved clock equals the target clock.
 */
void Ut_Ospi_PrescalerOfFreq_ExactDivision_ReturnsFieldAndClock( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t            prescaler = UT_OSPI_PRESCALER_SENTINEL;
    ospi_Frequency_Hz_t achieved  = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK,
                       OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ, UT_OSPI_MEM_CLK_HZ, &prescaler, &achieved ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_PRESCALER_50MHZ, prescaler );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MEM_CLK_HZ, achieved );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   OspiPriv_PrescalerOfFreq() rounds the divisor up, so the memory clock never exceeds the target.
 *
 * \par Expected results
 * - 100 MHz for a 30 MHz target: divisor 4, field 3, achieved 25 MHz.
 */
void Ut_Ospi_PrescalerOfFreq_NoExactDivision_RoundsDivisorUp( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t            prescaler = UT_OSPI_PRESCALER_SENTINEL;
    ospi_Frequency_Hz_t achieved  = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK,
                       OspiPriv_PrescalerOfFreq( UT_OSPI_PRESCALER_KERNEL_CLK,
                                                 UT_OSPI_PRESCALER_TARGET_ROUND,
                                                 &prescaler,
                                                 &achieved ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_PRESCALER_ROUND_FIELD, prescaler );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_PRESCALER_ROUND_CLK, achieved );
    TEST_ASSERT_TRUE( UT_OSPI_PRESCALER_TARGET_ROUND >= achieved );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   OspiPriv_PrescalerOfFreq() uses the kernel clock directly when the target clock is higher.
 *
 * \par Expected results
 * - The prescaler field is zero, the achieved clock is the kernel clock.
 */
void Ut_Ospi_PrescalerOfFreq_TargetAboveKernel_UsesKernelClock( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t            prescaler = UT_OSPI_PRESCALER_SENTINEL;
    ospi_Frequency_Hz_t achieved  = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK,
                       OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ,
                                                 UT_OSPI_PRESCALER_TARGET_ABOVE,
                                                 &prescaler,
                                                 &achieved ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, prescaler );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_KERNEL_CLK_HZ, achieved );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   OspiPriv_PrescalerOfFreq() rejects a target clock that needs a divisor above 256, a zero clock
 *          and a null pointer.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR for every case, the outputs are not written.
 */
void Ut_Ospi_PrescalerOfFreq_InvalidInput_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t            prescaler = UT_OSPI_PRESCALER_SENTINEL;
    ospi_Frequency_Hz_t achieved  = UT_OSPI_PRESCALER_SENTINEL;
    ospi_RequestState_t reqState  = OSPI_REQUEST_OK;

    achieved = UT_OSPI_PRESCALER_TARGET_TOO_LOW;
    reqState = OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ, achieved, &prescaler, &achieved );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, reqState );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_PRESCALER_SENTINEL, prescaler );
    achieved = UT_OSPI_PRESCALER_SENTINEL;

    reqState = OspiPriv_PrescalerOfFreq( 0u, UT_OSPI_MEM_CLK_HZ, &prescaler, &achieved );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, reqState );
    reqState = OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ, 0u, &prescaler, &achieved );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, reqState );
    reqState = OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ, UT_OSPI_MEM_CLK_HZ, OSPI_NULL_PTR, &achieved );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, reqState );
    reqState = OspiPriv_PrescalerOfFreq( UT_OSPI_KERNEL_CLK_HZ, UT_OSPI_MEM_CLK_HZ, &prescaler, OSPI_NULL_PTR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, reqState );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   OspiPriv_DevSizeOfBytes() gives the number of the address bits minus one for a power of two.
 *
 * \par Expected results
 * - 2 bytes give 0, 16 MiB give 23, 2 GiB give 30.
 */
void Ut_Ospi_DevSizeOfBytes_PowerOfTwo_ReturnsField( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t devSize = UT_OSPI_PRESCALER_SENTINEL;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, OspiPriv_DevSizeOfBytes( UT_OSPI_SIZE_MIN, &devSize ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, devSize );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, OspiPriv_DevSizeOfBytes( UT_OSPI_MEM_SIZE_BYTES, &devSize ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_DEVSIZE_16MIB, devSize );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, OspiPriv_DevSizeOfBytes( UT_OSPI_SIZE_LIMIT, &devSize ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_DEVSIZE_LIMIT, devSize );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   OspiPriv_DevSizeOfBytes() rejects a size that is not a power of two, zero, a size above the limit and a
 *          null pointer.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR for every case, the output is not written.
 */
void Ut_Ospi_DevSizeOfBytes_InvalidSize_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    uint32_t devSize = UT_OSPI_PRESCALER_SENTINEL;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, OspiPriv_DevSizeOfBytes( UT_OSPI_SIZE_NOT_POWER, &devSize ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, OspiPriv_DevSizeOfBytes( 0u, &devSize ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, OspiPriv_DevSizeOfBytes( 1u, &devSize ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, OspiPriv_DevSizeOfBytes( UT_OSPI_SIZE_ABOVE_LIMIT, &devSize ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, OspiPriv_DevSizeOfBytes( UT_OSPI_MEM_SIZE_BYTES, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_PRESCALER_SENTINEL, devSize );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* =============================== INIT ====================================== */

/**
 * \brief   Ospi_Init() rejects a null pointer without touching the hardware.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR is returned (the strict mocks fail on any call of another module).
 */
void Ut_Ospi_Init_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( OSPI_NULL_PTR ) );
}


/**
 * \brief   Ospi_Init() enables the clock of the instance, configures the pins, writes the device configuration
 *          and enables the interface in the idle state.
 *
 * \par Expected results
 * - The Rcc is asked to activate the OCTOSPI1 kernel clock identification of the PLL1Q source once.
 * - Six pins (clock, chip select, four data pins) are configured: alternate function, very high speed, push-pull, the
 *   chip select with the pull-up, the others without a pull.
 * - DCR1: standard memory, DEVSIZE of 16 MiB, CSHT, the delay block bypassed; DCR2: prescaler of 50 MHz; DCR3, DCR4
 *   zero.
 * - CR: enabled, indirect write functional mode, no DMA, no interrupt, no dual-memory.
 * - No interrupt line is used in the POLL mode, the state is idle, the memory clock is 50 MHz.
 */
void Ut_Ospi_Init_ValidConfig_WritesDeviceRegisters( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = UtOspi_Config();
    ospi_State_t        state  = OSPI_STATE_ERROR;
    ospi_Frequency_Hz_t clkFreq = 0u;
    const uint32_t      dcr1Expected = ( ( UT_OSPI_MTYP_STANDARD_REG << OCTOSPI_DCR1_MTYP_Pos )    |
                                         ( UT_OSPI_DEVSIZE_16MIB     << OCTOSPI_DCR1_DEVSIZE_Pos ) |
                                         ( UT_OSPI_CSHT_FIELD        << OCTOSPI_DCR1_CSHT_Pos )    |
                                         OSPI_DCR1_DELAY_BYPASS );

    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccActiveCnt );
    TEST_ASSERT_EQUAL( UT_OSPI_RCC_1_PLL, utOspi_RccActiveId );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u + UT_OSPI_QUAD_PINS, utOspi_GpioCnt );

    for( uint32_t idx = 0u;
         ( utOspi_GpioCnt > idx );
         idx++ )
    {
        TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utOspi_GpioConfig[idx].PinMode );
        TEST_ASSERT_EQUAL( GPIO_PIN_SPEED_VERY_HIGH, utOspi_GpioConfig[idx].PinSpeed );
        TEST_ASSERT_EQUAL( GPIO_PIN_OUTPUT_PUSHPULL, utOspi_GpioConfig[idx].PinOutType );
    }

    TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PORT( UT_OSPI_CLK_PIN ), utOspi_GpioConfig[0].PortId );
    TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PIN( UT_OSPI_CLK_PIN ), utOspi_GpioConfig[0].PinId );
    TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_AF( UT_OSPI_CLK_PIN ), utOspi_GpioConfig[0].PinAltFunction );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utOspi_GpioConfig[0].PinPull );
    TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PIN( UT_OSPI_NCS_PIN ), utOspi_GpioConfig[1].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_UP, utOspi_GpioConfig[1].PinPull );
    TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PIN( UT_OSPI_IO0_PIN ), utOspi_GpioConfig[UT_OSPI_IDX_2].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utOspi_GpioConfig[UT_OSPI_IDX_2].PinPull );

    TEST_ASSERT_EQUAL_HEX32( dcr1Expected, UT_OSPI1->DCR1 );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_50MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI1->DCR2 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->DCR3 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->DCR4 );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_EN, UT_OSPI1->CR );

    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_NvicActiveCnt );
    TEST_ASSERT_NULL( (void *)utOspi_Isr );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_ClkFreq( OSPI_PERIPH_1, &clkFreq ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MEM_CLK_HZ, clkFreq );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() in the ISR and in the DMA mode registers the interrupt handler of the instance and
 *          activates its line.
 *
 * \par Expected results
 * - The handler is registered for the line of the first instance and the line is activated once, for both modes.
 * - STM32H72x / H73x / H7A3 / H7B0 / H7B3: the DMA mode is refused (MDMA requests only), nothing is registered; the
 *   DMA mode with GPDMA1 is refused on STM32H7R / STM32H7S (the XSPI requests are on HPDMA1).
 */
void Ut_Ospi_Init_IsrAndDmaMode_RegistersInterruptHandler( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    config.XferMode = OSPI_XFER_MODE_ISR;
    UtOspi_InitOk( &config );

    TEST_ASSERT_NOT_NULL( (void *)utOspi_Isr );
    TEST_ASSERT_EQUAL( UT_OSPI_IRQ_1, utOspi_IsrLine );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_NvicActiveCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config.XferMode = OSPI_XFER_MODE_DMA;
    utOspi_Isr      = OSPI_NULL_PTR;
#if defined(OSPI_LINE_XSPI)
    config.DmaPeriphId = OSPI_DMA_PERIPH_1;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    config.DmaPeriphId = OSPI_DMA_PERIPH_2;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_NOT_NULL( (void *)utOspi_Isr );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_NvicActiveCnt );
#else
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_NULL( (void *)utOspi_Isr );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_NvicActiveCnt );
#endif /* OSPI_LINE_XSPI */
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() rejects an invalid pin set before any hardware access.
 *
 * \par Expected results
 * - A gap between the data pins, three data pins, a missing clock pin, a missing chip select pin, a chip select pin
 *   of the other chip select output, a clock source that is not a source of the instance: OSPI_REQUEST_ERROR.
 * - The strict mocks do not see a call and the registers stay unchanged.
 */
void Ut_Ospi_Init_InvalidPins_ReturnsErrorNoHardwareAccess( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    UtOspi_Snapshot();

    config.DataPin[1] = OSPI_DATA_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config             = UtOspi_Config();
    config.DataPin[UT_OSPI_IDX_3]  = OSPI_DATA_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config          = UtOspi_Config();
    config.ClkPin   = OSPI_CLK_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config          = UtOspi_Config();
    config.NcsPin   = OSPI_NCS_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config            = UtOspi_Config();
    config.ChipSelect = OSPI_CHIP_SELECT_2;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config            = UtOspi_Config();
    config.DataPin[1] = UT_OSPI_IO2_PIN;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config        = UtOspi_Config();
    config.ClkSrc = OSPI_CLK_SRC_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    UtOspi_AssertUnchanged();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() rejects an invalid memory description, transfer mode or DMA setting before any hardware access.
 *
 * \par Expected results
 * - A size that is not a power of two, a zero clock, a chip select high time of zero or above the limit, a chip select
 *   boundary that is not a power of two, a memory type, a clock mode, a transfer mode, a DMA channel or a dual-quad
 *   configuration on a quad interface that is not in the lists: OSPI_REQUEST_ERROR.
 * - The strict mocks do not see a call and the registers stay unchanged.
 */
void Ut_Ospi_Init_InvalidDescription_ReturnsErrorNoHardwareAccess( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    UtOspi_Snapshot();

    config.Memory.SizeBytes = UT_OSPI_SIZE_NOT_POWER;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                  = UtOspi_Config();
    config.Memory.ClkFreq   = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                  = UtOspi_Config();
    config.Memory.CsHighTime = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                  = UtOspi_Config();
    config.Memory.CsHighTime = OSPI_CS_HIGH_TIME_MAX + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                          = UtOspi_Config();
    config.Memory.MaxTransferBytes  = UT_OSPI_MAX_TRANSFER_BYTES + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                          = UtOspi_Config();
    config.Memory.MaxTransferBytes  = UT_OSPI_QUAD_PINS;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config              = UtOspi_Config();
    config.Memory.Type  = OSPI_MEMORY_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                  = UtOspi_Config();
    config.Memory.ClockMode = OSPI_CLOCK_MODE_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config          = UtOspi_Config();
    config.XferMode = OSPI_XFER_MODE_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config              = UtOspi_Config();
    config.XferMode     = OSPI_XFER_MODE_DMA;
    config.DmaChannelId = OSPI_DMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    config                    = UtOspi_Config();
    config.Memory.DualQuad    = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );

    UtOspi_AssertUnchanged();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() releases the instance when the kernel clock is not available.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR, the clock of the instance is switched off again (the Rcc deactivation with the identification
 *   that was activated), the interface is not enabled, a second deinitialization finds no instance.
 */
void Ut_Ospi_Init_KernelClockZero_ReleasesInstance( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = UtOspi_Config();

    UtOspi_Mocks();
    utOspi_KernelClk = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccInactiveCnt );
    TEST_ASSERT_EQUAL( utOspi_RccActiveId, utOspi_RccInactiveId );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Deinit( OSPI_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() releases the instance when the Rcc cannot enable the clock, when a pin cannot be configured
 *          and when the memory clock cannot be derived from the kernel clock.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR in every case, the clock of the instance is switched off again, the interface is not enabled.
 */
void Ut_Ospi_Init_HardwareFailure_ReleasesInstance( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    UtOspi_Mocks();
    utOspi_RccActiveState = RCC_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccInactiveCnt );

    utOspi_RccActiveState = RCC_REQUEST_OK;
    utOspi_GpioState      = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_RccInactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );

    utOspi_GpioState       = GPIO_REQUEST_OK;
    config.Memory.ClkFreq  = UT_OSPI_PRESCALER_TARGET_TOO_LOW;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u + 1u, utOspi_RccInactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() verifies the device configuration by the read-back.
 *
 * \par Expected results
 * - With the HW model that clears DCR1 after every store the read-back differs: OSPI_REQUEST_ERROR, the instance is
 *   released (the Rcc deactivation), the interface is not enabled.
 */
void Ut_Ospi_Init_ReadBackMismatch_ReleasesInstance( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = UtOspi_Config();

    UtOspi_Mocks();
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtOspi_HwModel_ClearDcr1 ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccInactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The HCLK is accepted as the kernel clock also when it is lower than SYSCLK (STM32H7).
 *
 * \details The initialization with the HCLK kernel clock source is requested with the AHB divider 1 and with the AHB
 *          divider 2.
 *
 * \note    The STM32H5 erratum "Octo-SPI memory data failure when using HCLK as kernel clock" (ES0621 2.2.12, ES0565
 *          2.2.26) is not in the errata sheets of STM32H7 (ES0491, ES0478, ES0596): the module does not read the AHB
 *          divider, an AHB clock divided by 2 (the usual setting of STM32H7) is a valid kernel clock.
 *
 * \par Expected results
 * - HCLK and the AHB divider 1: OSPI_REQUEST_OK.
 * - HCLK and the AHB divider 2: OSPI_REQUEST_OK, the interface is enabled.
 */
void Ut_Ospi_Init_HclkKernelClockAhbDivided_Accepted( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    config.ClkSrc = OSPI_CLK_SRC_OSPI1_HCLK;
    UtOspi_InitOk( &config );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    utOspi_AhbDivider = RCC_AHB_DIVIDER_2;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_EN, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() of an initialized instance is refused.
 *
 * \par Expected results
 * - The second call returns OSPI_REQUEST_ERROR, the first initialization stays valid.
 */
void Ut_Ospi_Init_Twice_SecondReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = UtOspi_Config();
    ospi_State_t        state  = OSPI_STATE_ERROR;

    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() writes the memory type register value of every memory type of the regular-command protocol.
 *
 * \note    Device errata bug AB#2103 (ES0621 2.4.11, ES0565 2.5.11 "Transactions are limited to 8 Mbytes in OctaRAM
 *          memories"): the memory of this test has 8 Mbytes, the largest size a Macronix RAM is accepted with.
 *
 * \par Expected results
 * - Standard and AP Memory: 2, Micron: 0, Macronix: 1, Macronix RAM: 3 in the MTYP field.
 */
void Ut_Ospi_Init_MemoryTypes_WriteMtypField( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t               config = UtOspi_Config();
    const ospi_MemoryType_t     types[UT_OSPI_PLAIN_TYPE_CNT] =
    {
        OSPI_MEMORY_STANDARD, OSPI_MEMORY_MICRON, OSPI_MEMORY_MACRONIX, OSPI_MEMORY_MACRONIX_RAM, OSPI_MEMORY_APMEMORY
    };
    const uint32_t              mtyp[UT_OSPI_PLAIN_TYPE_CNT] =
    {
        UT_OSPI_MTYP_STANDARD_REG, UT_OSPI_MTYP_MICRON_REG, UT_OSPI_MTYP_MACRONIX_REG,
        UT_OSPI_MTYP_MACRONIX_RAM_REG, UT_OSPI_MTYP_STANDARD_REG
    };

    config.Memory.SizeBytes = UT_OSPI_OCTARAM_LIMIT_BYTES;
    UtOspi_Mocks();

    for( uint32_t idx = 0u;
         ( UT_OSPI_PLAIN_TYPE_CNT > idx );
         idx++ )
    {
        config.Memory.Type = types[idx];
        TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
        TEST_ASSERT_EQUAL_UINT32( mtyp[idx], UtOspi_Mtyp() );
        TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    }
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() writes the clock mode, the free running clock, the chip select boundary, the refresh counter and
 *          the dual-quad bit of a dual-quad octal memory.
 *
 * \par Expected results
 * - DCR1: CKMODE (STM32H7R / STM32H7S, clock mode 3; the OCTOSPI refuses clock mode 3, clock mode 0 is used there) and
 *   FRCK set; DCR3: the boundary exponent; DCR4: the refresh cycles; CR: DMM (DQM) and EN.
 * - A dual-quad memory on the quad interface is rejected before (see the invalid description test).
 */
void Ut_Ospi_Init_DualQuadMemory_WritesChipSelectAndDualMemoryBits( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    UtOspi_SetOctalPins( &config );
    config.Memory.DualQuad         = OSPI_FUNCTION_ACTIVE;
#if defined(OSPI_LINE_XSPI)
    config.Memory.ClockMode        = OSPI_CLOCK_MODE_IDLE_HIGH;
#else
    config.Memory.ClockMode        = OSPI_CLOCK_MODE_IDLE_LOW;
#endif /* OSPI_LINE_XSPI */
    config.Memory.FreeRunningClk   = OSPI_FUNCTION_ACTIVE;
    config.Memory.MaxTransferBytes = UT_OSPI_MAX_TRANSFER_BYTES;
    config.Memory.RefreshCycles    = UT_OSPI_REFRESH_CYCLES;
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL_HEX32( ( ( (uint32_t)config.Memory.ClockMode << OCTOSPI_DCR1_CKMODE_Pos ) | OCTOSPI_DCR1_FRCK ),
                             ( UT_OSPI1->DCR1 & ( OCTOSPI_DCR1_CKMODE | OCTOSPI_DCR1_FRCK ) ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_CSBOUND_FIELD << OCTOSPI_DCR3_CSBOUND_Pos ), UT_OSPI1->DCR3 );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_REFRESH_CYCLES, UT_OSPI1->DCR4 );
    TEST_ASSERT_EQUAL_HEX32( ( OCTOSPI_CR_DMM | OCTOSPI_CR_EN ), UT_OSPI1->CR );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u + UT_OSPI_OCTAL_PINS, utOspi_GpioCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Init() of a HyperBus memory needs the data strobe pin, eight data pins and the HyperBus timing and
 *          writes the HyperBus latency register.
 *
 * \par Expected results
 * - Without the data strobe pin, with four data pins, with a zero access time, with a recovery time above the field
 *   or with the dual-quad configuration: OSPI_REQUEST_ERROR.
 * - A valid HyperBus memory: MTYP is 4 (the register space type: 5), HLCR holds the access time, the recovery time and
 *   the write without latency bit.
 */
void Ut_Ospi_Init_HyperBusMemory_NeedsStrobeAndWritesHyperRegisters( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    UtOspi_SetOctalPins( &config );
    config.DqsPin                         = UT_OSPI_DQS_PIN;
    config.Memory.Type                    = OSPI_MEMORY_HYPERBUS_MEMORY;
    config.Memory.HyperAccessCycles       = UT_OSPI_HYPER_ACCESS_CYCLES;
    config.Memory.HyperRecoveryCycles     = UT_OSPI_HYPER_RECOVERY_CYCLES;
    config.Memory.HyperWriteZeroLatency   = OSPI_FUNCTION_ACTIVE;

    UtOspi_Snapshot();

    config.DqsPin = OSPI_DQS_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    config.DqsPin = UT_OSPI_DQS_PIN;

    config.DataPin[UT_OSPI_IDX_7] = OSPI_DATA_PIN_UNUSED;
    config.DataPin[UT_OSPI_IDX_6] = OSPI_DATA_PIN_UNUSED;
    config.DataPin[UT_OSPI_IDX_5] = OSPI_DATA_PIN_UNUSED;
    config.DataPin[UT_OSPI_IDX_4] = OSPI_DATA_PIN_UNUSED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    UtOspi_SetOctalPins( &config );

    config.Memory.HyperAccessCycles = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    config.Memory.HyperAccessCycles = UT_OSPI_HYPER_ACCESS_CYCLES;

    config.Memory.HyperRecoveryCycles = UT_OSPI_HYPER_CYCLES_TOO_LONG;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    config.Memory.HyperRecoveryCycles = UT_OSPI_HYPER_RECOVERY_CYCLES;

    config.Memory.DualQuad = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    config.Memory.DualQuad = OSPI_FUNCTION_INACTIVE;

    UtOspi_AssertUnchanged();

    UtOspi_InitOk( &config );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MTYP_HYPERBUS_REG, UtOspi_Mtyp() );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_HYPER_ACCESS_CYCLES << OCTOSPI_HLCR_TACC_Pos )   |
                               ( UT_OSPI_HYPER_RECOVERY_CYCLES << OCTOSPI_HLCR_TRWR_Pos ) |
                               OCTOSPI_HLCR_WZL ),
                             UT_OSPI1->HLCR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config.Memory.Type = OSPI_MEMORY_HYPERBUS_RAM;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_MTYP_HYPERBUS_REGSPACE_REG << OCTOSPI_DCR1_MTYP_Pos ),
                             ( UT_OSPI1->DCR1 & OCTOSPI_DCR1_MTYP ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ============================== DEINIT ===================================== */

/**
 * \brief   Ospi_Deinit() disables the interface and switches the clock of the instance off.
 *
 * \par Expected results
 * - OSPI_REQUEST_OK, the enable bit is cleared, the Rcc deactivates the identification that was activated.
 * - The instance is not initialized afterwards: a second Ospi_Deinit and Ospi_Get_State return OSPI_REQUEST_ERROR.
 */
void Ut_Ospi_Deinit_Initialized_ReleasesHardware( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = UtOspi_Config();
    ospi_State_t        state  = OSPI_STATE_IDLE;

    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_EN ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccInactiveCnt );
    TEST_ASSERT_EQUAL( utOspi_RccActiveId, utOspi_RccInactiveId );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Deinit( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Deinit() of the DMA mode disables the DMA channel and the interrupt line, an invalid instance is
 *          refused.
 *
 * \par Expected results
 * - One DMA channel deactivation and one interrupt line deactivation, OSPI_REQUEST_OK.
 * - Ospi_Deinit of an instance that does not exist returns OSPI_REQUEST_ERROR.
 */
void Ut_Ospi_Deinit_DmaMode_DisablesChannelAndInterruptLine( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Config_t config = UtOspi_Config();

    config.XferMode = OSPI_XFER_MODE_DMA;
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DmaInactiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_NvicInactiveCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Deinit( OSPI_PERIPH_CNT ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_DMA_MSG );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief   Ospi_Task() of an instance that is not initialized does nothing.
 *
 * \par Expected results
 * - The registers stay unchanged, the strict mocks do not see a call.
 */
void Ut_Ospi_Task_NotInitialized_DoesNothing( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    UtOspi_Snapshot();

    for( uint32_t idx = 0u;
         ( UT_OSPI_TASK_CALLS > idx );
         idx++ )
    {
        Ospi_Task();
    }

    UtOspi_AssertUnchanged();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ========================== CLOCK AND MEMORY =============================== */

/**
 * \brief   Ospi_Set_ClkFreq() writes the prescaler for the required frequency and Ospi_Get_ClkFreq() reads it back.
 *
 * \par Expected results
 * - 25 MHz of the 200 MHz kernel clock: prescaler field 7, the memory clock reads back as 25 MHz.
 * - The required frequency is stored in the memory description.
 */
void Ut_Ospi_Set_ClkFreq_Valid_WritesPrescalerAndReadsBack( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Frequency_Hz_t clkFreq = 0u;
    ospi_MemoryConfig_t memory;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_25MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI1->DCR2 );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_ClkFreq( OSPI_PERIPH_1, &clkFreq ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MEM_CLK_25MHZ, clkFreq );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MEM_CLK_25MHZ, memory.ClkFreq );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_ClkFreq() and Ospi_Get_ClkFreq() reject invalid requests.
 *
 * \par Expected results
 * - A frequency the prescaler cannot reach, zero, a busy interface, an uninitialized or an invalid instance, a null
 *   pointer: OSPI_REQUEST_ERROR and the registers stay unchanged.
 */
void Ut_Ospi_ClkFreq_InvalidRequest_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Frequency_Hz_t clkFreq = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_ClkFreq( OSPI_PERIPH_1, &clkFreq ) );

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    UtOspi_Snapshot();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_PRESCALER_TARGET_TOO_LOW ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_ClkFreq( OSPI_PERIPH_1, 0u ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_ClkFreq( OSPI_PERIPH_CNT, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_ClkFreq( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    UtOspi_AssertUnchanged();

    UT_OSPI1->SR = OCTOSPI_SR_BUSY;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_50MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI1->DCR2 );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_MemoryConfig() writes a new memory description and Ospi_Get_MemoryConfig() returns it.
 *
 * \par Expected results
 * - A 1 MiB Micron memory at 25 MHz: MTYP 0, DEVSIZE 19, prescaler 7, the description reads back unchanged.
 * - An invalid description (size that is not a power of two) and a null pointer are rejected without a register write.
 */
void Ut_Ospi_Set_MemoryConfig_Valid_UpdatesRegisters( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MemoryConfig_t memory;
    ospi_MemoryConfig_t readBack;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &memory ) );

    memory.Type      = OSPI_MEMORY_MICRON;
    memory.SizeBytes = UT_OSPI_MEM_SIZE_1MIB;
    memory.ClkFreq   = UT_OSPI_MEM_CLK_25MHZ;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_MTYP_MICRON_REG, UtOspi_Mtyp() );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DEVSIZE_1MIB << OCTOSPI_DCR1_DEVSIZE_Pos ),
                             ( UT_OSPI1->DCR1 & OCTOSPI_DCR1_DEVSIZE ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_25MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI1->DCR2 );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &readBack ) );
    TEST_ASSERT_EQUAL_MEMORY( &memory, &readBack, sizeof( memory ) );

    UtOspi_Snapshot();
    memory.SizeBytes = UT_OSPI_SIZE_NOT_POWER;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    UtOspi_AssertUnchanged();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/**
 * \brief   A Macronix OctaRAM memory larger than 8 Mbytes is refused by the initialization and by
 *   Ospi_Set_MemoryConfig.
 *
 * \details A Macronix RAM of 16 Mbytes is passed to Ospi_Init, then the same memory with 8 Mbytes is initialized and
 *          changed to 16 Mbytes by Ospi_Set_MemoryConfig; a standard memory of 16 Mbytes is accepted.
 *
 * \note    Device errata bug AB#2103 (ES0621 2.4.11, ES0565 2.5.11 "Transactions are limited to 8 Mbytes in OctaRAM
 *          memories"): in the Macronix OctaRAM mode (MTYP = 011) only 13 row address bits are sent, so only 8 Mbytes
 *          can be accessed and there is no workaround; the test proves that a larger memory is refused.
 *
 * \par Expected results
 * - Ospi_Init with 16 Mbytes: OSPI_REQUEST_ERROR, no register written. With 8 Mbytes: OSPI_REQUEST_OK.
 * - Ospi_Set_MemoryConfig to 16 Mbytes: OSPI_REQUEST_ERROR, the registers stay unchanged; the standard type with
 *   16 Mbytes: OSPI_REQUEST_OK.
 */
void Ut_Ospi_Init_MacronixRamAbove8Mbytes_RefusedNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t       config = UtOspi_Config();
    ospi_MemoryConfig_t memory;

    config.Memory.Type      = OSPI_MEMORY_MACRONIX_RAM;
    config.Memory.SizeBytes = UT_OSPI_MEM_SIZE_BYTES;
    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    UtOspi_AssertUnchanged();

    config.Memory.SizeBytes = UT_OSPI_OCTARAM_LIMIT_BYTES;
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    memory.SizeBytes = UT_OSPI_MEM_SIZE_BYTES;
    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    UtOspi_AssertUnchanged();

    memory.Type = OSPI_MEMORY_STANDARD;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, &memory ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ============================ INDIRECT MODE ================================ */

/**
 * \brief   Ospi_Set_Command() writes the frame of a command without data, starts it and the end is reported by the
 *          complete callback served by Ospi_Task.
 *
 * \par Expected results
 * - CR: indirect write; CCR: the instruction on one line, no address, no data; IR: the instruction; the data length
 *   register and the address register are not written.
 * - The state is busy until the transfer complete flag is set, then idle, the callback is called once, the flag is
 *   cleared by the flag clear register.
 * - A command with a data phase is refused (Ospi_Set_Write is for it).
 */
void Ut_Ospi_Set_Command_NoData_StartsAndCompletes( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Command_t command;
    ospi_State_t   state = OSPI_STATE_ERROR;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = UT_OSPI_INSTR_WRITE_ENABLE;
    command.InstructionMode = OSPI_LINES_1;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FMODE_WRITE_REG << OCTOSPI_CR_FMODE_Pos ), ( UT_OSPI1->CR & OCTOSPI_CR_FMODE ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_IMODE_Pos ), UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_INSTR_WRITE_ENABLE, UT_OSPI1->IR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->DLR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->AR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_BUSY, state );

    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_FCR_CTCF, UT_OSPI1->FCR );

    command.DataMode   = OSPI_LINES_1;
    command.DataLength = 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_Read() programs the frame of a quad read, the data are moved by Ospi_Task in the POLL mode.
 *
 * \par Expected results
 * - CR: indirect read; CCR: instruction on one line, 24-bit address on four lines, data on four lines; TCR: the dummy
 *   cycles; IR, AR: the instruction and the address; DLR: the length minus one.
 * - FIFO of two bytes then one byte with the transfer complete flag: the three bytes are in the buffer in order, the
 *   complete callback is called once after the last one.
 */
void Ut_Ospi_Set_Read_PollMode_ProgramsFrameAndMovesData( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FMODE_READ_REG << OCTOSPI_CR_FMODE_Pos ), ( UT_OSPI1->CR & OCTOSPI_CR_FMODE ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_IMODE_Pos )   |
                               ( UT_OSPI_LINES_QUAD_REG   << OCTOSPI_CCR_ADMODE_Pos )  |
                               ( UT_OSPI_SIZE_24_BIT_REG  << OCTOSPI_CCR_ADSIZE_Pos )  |
                               ( UT_OSPI_LINES_QUAD_REG   << OCTOSPI_CCR_DMODE_Pos ) ),
                             UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DUMMY_CYCLES << OCTOSPI_TCR_DCYC_Pos ), UT_OSPI1->TCR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_INSTR_QUAD_READ, UT_OSPI1->IR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_ADDRESS, UT_OSPI1->AR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_READ_LENGTH - 1u ), UT_OSPI1->DLR );

    UT_OSPI1->DR = UT_OSPI_FILL_BYTE;
    UtOspi_SetStatus( UT_OSPI_FLEVEL_TWO, 0u );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_FILL_BYTE, buffer[0] );
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_FILL_BYTE, buffer[1] );
    TEST_ASSERT_EQUAL_UINT8( 0u, buffer[UT_OSPI_READ_LENGTH - 1u] );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );

    UtOspi_SetStatus( UT_OSPI_FLEVEL_ONE, OCTOSPI_SR_TCF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_FILL_BYTE, buffer[UT_OSPI_READ_LENGTH - 1u] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   A read that completes before all data are read and a transfer error end the request with an error.
 *
 * \par Expected results
 * - The transfer complete flag with an empty FIFO: the error callback with the FIFO error bit, the state is error, the
 *   abort bit is set, Ospi_Get_XferError returns the mask.
 * - The transfer error flag: the error callback with the transfer error bit.
 * - A new request is accepted after an error.
 */
void Ut_Ospi_Set_Read_FifoAndTransferError_ReportErrorCallback( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };
    ospi_XferError_t     xferError = 0u;
    ospi_State_t         state     = OSPI_STATE_IDLE;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_FIFO, utOspi_ErrorMask );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_ABORT, ( UT_OSPI1->CR & OCTOSPI_CR_ABORT ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_ERROR, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_XferError( OSPI_PERIPH_1, &xferError ) );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_FIFO, xferError );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    UtOspi_SetStatus( 0u, OCTOSPI_SR_TEF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_TRANSFER, utOspi_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_Write() fills the FIFO in the POLL mode in steps of the free FIFO space.
 *
 * \par Expected results
 * - CR: indirect write; CCR: the instruction, the 24-bit address and the data on one line; DLR: length minus one.
 * - The first Ospi_Task writes 32 bytes (the data register holds the last byte written), the second the remaining
 *   8 bytes, the complete callback follows the transfer complete flag.
 */
void Ut_Ospi_Set_Write_PollMode_FillsFifoInSteps( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_WriteCommand();
    ospi_Data_t          buffer[UT_OSPI_WRITE_LENGTH];

    for( uint32_t idx = 0u;
         ( UT_OSPI_WRITE_LENGTH > idx );
         idx++ )
    {
        buffer[idx] = (ospi_Data_t)( idx + 1u );
    }

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FMODE_WRITE_REG << OCTOSPI_CR_FMODE_Pos ), ( UT_OSPI1->CR & OCTOSPI_CR_FMODE ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_IMODE_Pos )  |
                               ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_ADMODE_Pos ) |
                               ( UT_OSPI_SIZE_24_BIT_REG  << OCTOSPI_CCR_ADSIZE_Pos ) |
                               ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_DMODE_Pos ) ),
                             UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_WRITE_LENGTH - 1u ), UT_OSPI1->DLR );

    UtOspi_SetStatus( 0u, 0u );
    Ospi_Task();
    TEST_ASSERT_EQUAL_HEX32( buffer[UT_OSPI_FIFO_BYTES - 1u], ( UT_OSPI1->DR & UT_OSPI_BYTE_MASK ) );

    Ospi_Task();
    TEST_ASSERT_EQUAL_HEX32( buffer[UT_OSPI_WRITE_LENGTH - 1u], ( UT_OSPI1->DR & UT_OSPI_BYTE_MASK ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_Write() in the ISR mode enables the interrupts, the handler moves the data and ends the request.
 *
 * \par Expected results
 * - After the start TEIE, TCIE and FTIE are set; the first interrupt writes 32 bytes, the second the remaining 8 and
 *   clears FTIE; the transfer complete interrupt calls the complete callback and clears all enable bits.
 */
void Ut_Ospi_Set_Write_IsrMode_InterruptServesRequest( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_WriteCommand();
    ospi_Data_t          buffer[UT_OSPI_WRITE_LENGTH];
    const uint32_t       irqMask = ( OCTOSPI_CR_TEIE | OCTOSPI_CR_TCIE | OCTOSPI_CR_FTIE );

    for( uint32_t idx = 0u;
         ( UT_OSPI_WRITE_LENGTH > idx );
         idx++ )
    {
        buffer[idx] = (ospi_Data_t)( idx + 1u );
    }

    UtOspi_InitMode( OSPI_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( irqMask, ( UT_OSPI1->CR & irqMask ) );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_FTF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_HEX32( buffer[UT_OSPI_FIFO_BYTES - 1u], ( UT_OSPI1->DR & UT_OSPI_BYTE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_FTIE, ( UT_OSPI1->CR & OCTOSPI_CR_FTIE ) );

    utOspi_Isr();
    TEST_ASSERT_EQUAL_HEX32( buffer[UT_OSPI_WRITE_LENGTH - 1u], ( UT_OSPI1->DR & UT_OSPI_BYTE_MASK ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_FTIE ) );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & irqMask ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_Read() in the DMA mode configures the GPDMA channel for the data register and the buffer.
 *
 * \par Expected results
 * - Aligned buffer and length: peripheral to memory, 32-bit data, source the data register, destination the buffer,
 *   block
 *   of the length, the request of OCTOSPI1, FTHRES of four bytes, DMAEN set, the channel enabled once.
 * - The request ends when both the DMA block and the transfer complete flag are seen, in either order, then DMAEN is
 *   cleared and the callback is called.
 * - A buffer that is not word aligned uses 8-bit data and the one byte threshold.
 */
void Ut_Ospi_Set_Read_DmaMode_ConfiguresChannelAndEnds( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t *  buffer  = REGMEM_SRAM_PTR( ospi_Data_t, 0u );

    command.DataLength = UT_OSPI_DMA_SHORT_LENGTH;
    UtOspi_InitMode( OSPI_XFER_MODE_DMA );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DmaActiveCnt );
    TEST_ASSERT_EQUAL( GPDMA_DIR_PERIPH_TO_MEMORY, utOspi_DmaXfer.Direction );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_32BITS, utOspi_DmaXfer.SourceDataSize );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_32BITS, utOspi_DmaXfer.DestinationDataSize );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)&UT_OSPI1->DR, utOspi_DmaXfer.SourceAddr );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)buffer, utOspi_DmaXfer.DestinationAddr );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_DMA_SHORT_LENGTH, utOspi_DmaXfer.BlockSize );
    TEST_ASSERT_EQUAL( UT_OSPI_DMA_REQ_1, utOspi_DmaXfer.RequestSource );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC, utOspi_DmaXfer.SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT, utOspi_DmaXfer.DestinationAddrMode );
    TEST_ASSERT_NOT_NULL( (void *)utOspi_DmaConfig.TransferCompleteIsr );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_DMAEN, ( UT_OSPI1->CR & OCTOSPI_CR_DMAEN ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_FTHRES_WORD_REG, UtOspi_Fthres() );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DMA_SHORT_LENGTH - 1u ), UT_OSPI1->DLR );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );
    utOspi_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_DMAEN ) );

    UtOspi_SetStatus( 0u, 0u );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, &buffer[1] ) );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_8BITS, utOspi_DmaXfer.SourceDataSize );
    TEST_ASSERT_EQUAL_UINT32( 0u, UtOspi_Fthres() );
    utOspi_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_CompleteCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_DMA_MSG );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief   Ospi_Set_Write() in the DMA mode moves the buffer to the data register.
 *
 * \par Expected results
 * - Memory to peripheral, source the buffer (incrementing), destination the data register (static), CR: indirect write.
 */
void Ut_Ospi_Set_Write_DmaMode_ConfiguresMemoryToPeripheral( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Command_t command = UtOspi_WriteCommand();
    ospi_Data_t *  buffer  = REGMEM_SRAM_PTR( ospi_Data_t, 0u );

    command.DataLength = UT_OSPI_DMA_SHORT_LENGTH;
    UtOspi_InitMode( OSPI_XFER_MODE_DMA );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( GPDMA_DIR_MEMORY_TO_PERIPH, utOspi_DmaXfer.Direction );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)buffer, utOspi_DmaXfer.SourceAddr );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)&UT_OSPI1->DR, utOspi_DmaXfer.DestinationAddr );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT, utOspi_DmaXfer.SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC, utOspi_DmaXfer.DestinationAddrMode );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FMODE_WRITE_REG << OCTOSPI_CR_FMODE_Pos ), ( UT_OSPI1->CR & OCTOSPI_CR_FMODE ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_DMA_MSG );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief   A data phase longer than one DMA block is split into commands that continue at the next address.
 *
 * \par Expected results
 * - First block of 65532 bytes at the address, the second block of the rest at the address plus 65532 into the
 *   buffer plus
 *   65532, the data length register of each block holds its length minus one, the callback is called once at the end.
 * - A command without an address phase that is longer than one block is refused.
 */
void Ut_Ospi_Set_Read_DmaModeLongData_SplitsIntoBlocks( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t *  buffer  = REGMEM_SRAM_PTR( ospi_Data_t, 0u );

    command.DataLength = UT_OSPI_DMA_LONG_LENGTH;
    UtOspi_InitMode( OSPI_XFER_MODE_DMA );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_DMA_FIRST_BLOCK, utOspi_DmaXfer.BlockSize );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DMA_FIRST_BLOCK - 1u ), UT_OSPI1->DLR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_ADDRESS, UT_OSPI1->AR );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    utOspi_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_DMA_SECOND_BLOCK, utOspi_DmaXfer.BlockSize );
    TEST_ASSERT_EQUAL_UINT32( (uint32_t)(uintptr_t)&buffer[UT_OSPI_DMA_FIRST_BLOCK], utOspi_DmaXfer.DestinationAddr );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DMA_SECOND_BLOCK - 1u ), UT_OSPI1->DLR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_ADDRESS + UT_OSPI_DMA_FIRST_BLOCK ), UT_OSPI1->AR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );

    utOspi_DmaConfig.TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );

    command = UtOspi_StatusCommand();
    command.DataLength = UT_OSPI_DMA_LONG_LENGTH;
    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    UtOspi_AssertUnchanged();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_DMA_MSG );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief   A DMA error ends the request with the DMA error bit.
 *
 * \par Expected results
 * - The error callback is called with OSPI_XFER_ERROR_DMA, the state is error, the DMA channel is disabled.
 */
void Ut_Ospi_Set_Read_DmaError_ReportsErrorCallback( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t *  buffer  = REGMEM_SRAM_PTR( ospi_Data_t, 0u );
    ospi_State_t   state   = OSPI_STATE_IDLE;

    command.DataLength = UT_OSPI_DMA_SHORT_LENGTH;
    UtOspi_InitMode( OSPI_XFER_MODE_DMA );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_NOT_NULL( (void *)utOspi_DmaConfig.ErrorIsr );
    utOspi_DmaConfig.ErrorIsr( GPDMA_ERROR_TRANSFER );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_DMA, utOspi_ErrorMask );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DmaInactiveCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_ERROR, state );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_DMA_MSG );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief   An invalid request is refused before the first register write.
 *
 * \par Expected results
 * - Zero length, an address beyond the memory, a data phase that leaves the memory, a null buffer, a read without a
 *   data
 *   phase, a quad read without dummy cycles, an octal phase on a quad interface, the send instruction only once option,
 *   the data strobe without the pin, the sampling shift with the double transfer rate (memory description) and a
 *   command
 *   without any phase: OSPI_REQUEST_ERROR, the registers stay unchanged, the state stays idle.
 */
void Ut_Ospi_Set_Read_InvalidCommand_ReturnsErrorNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t    buffer[UT_OSPI_READ_LENGTH] = { 0u };
    ospi_State_t   state = OSPI_STATE_ERROR;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    UtOspi_Snapshot();

    command.DataLength = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command         = UtOspi_ReadCommand();
    command.Address = UT_OSPI_MEM_SIZE_BYTES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command         = UtOspi_ReadCommand();
    command.Address = UT_OSPI_MEM_SIZE_BYTES - 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command = UtOspi_ReadCommand();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, OSPI_NULL_PTR, buffer ) );

    command          = UtOspi_ReadCommand();
    command.DataMode = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command             = UtOspi_ReadCommand();
    command.DummyCycles = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command          = UtOspi_ReadCommand();
    command.DataMode = OSPI_LINES_8;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command               = UtOspi_ReadCommand();
    command.SendInstrOnce = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command             = UtOspi_ReadCommand();
    command.DataStrobe  = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command                 = UtOspi_ReadCommand();
    command.InstructionMode = OSPI_LINES_NONE;
    command.AddressMode     = OSPI_LINES_NONE;
    command.DataMode        = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command                 = UtOspi_ReadCommand();
    command.InstructionMode = OSPI_LINES_NONE;
    command.AddressMode     = OSPI_LINES_NONE;
    command.DummyCycles     = 0u;
    command.DataMode        = OSPI_LINES_1;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command                  = UtOspi_ReadCommand();
    command.InstructionSize  = OSPI_SIZE_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    UtOspi_AssertUnchanged();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The dual-quad configuration refuses octal phases and an odd address or length.
 *
 * \par Expected results
 * - On the octal interface with the dual-quad configuration a quad read is accepted, an octal data phase, an odd
 *   address
 *   and an odd length are refused.
 */
void Ut_Ospi_Set_Read_DualQuad_RefusesOctalAndOddAlignment( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t  config  = UtOspi_Config();
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t    buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.Memory.DualQuad = OSPI_FUNCTION_ACTIVE;
    UtOspi_InitOk( &config );

    command.DataLength = UT_OSPI_EVEN_LENGTH;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    command.DataMode = OSPI_LINES_8;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command            = UtOspi_ReadCommand();
    command.DataLength = UT_OSPI_EVEN_LENGTH;
    command.Address    = UT_OSPI_ADDRESS + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    command.Address    = UT_OSPI_ADDRESS;
    command.DataLength = UT_OSPI_ODD_LENGTH;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   A request is refused while another one runs and on an instance that is not initialized.
 *
 * \par Expected results
 * - Ospi_Set_Read, Ospi_Set_Write, Ospi_Set_Command on an uninitialized instance: OSPI_REQUEST_ERROR.
 * - A second request while the first one runs, a request while the busy flag is set: OSPI_REQUEST_ERROR.
 */
void Ut_Ospi_SetRequest_BusyOrNotInitialized_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_ReadCommand();
    const ospi_Command_t writeCommand = UtOspi_WriteCommand();
    ospi_Data_t          buffer[UT_OSPI_WRITE_LENGTH] = { 0u };

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &writeCommand, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    UT_OSPI1->SR = OCTOSPI_SR_BUSY;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    UT_OSPI1->SR = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &writeCommand, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, OSPI_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ============================== ABORT AND STATE ============================ */

/**
 * \brief   Ospi_Set_Abort() stops the running request, the interface becomes idle and no callback is called.
 *
 * \par Expected results
 * - The abort bit is set, the interrupts are disabled, the state is idle, a following Ospi_Task changes nothing.
 * - A busy flag that does not clear makes the abort fail (OSPI_REQUEST_ERROR), the state is idle anyway.
 * - Ospi_Set_Abort of an uninitialized instance returns OSPI_REQUEST_ERROR.
 */
void Ut_Ospi_Set_Abort_RunningRequest_StopsAndIdles( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };
    ospi_State_t         state = OSPI_STATE_ERROR;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    UtOspi_InitMode( OSPI_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_ABORT, ( UT_OSPI1->CR & OCTOSPI_CR_ABORT ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & ( OCTOSPI_CR_TEIE | OCTOSPI_CR_TCIE | OCTOSPI_CR_FTIE ) ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );

    UtOspi_SetStatus( UT_OSPI_FLEVEL_TWO, OCTOSPI_SR_TCF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_ErrorCnt );

    UT_OSPI1->SR = OCTOSPI_SR_BUSY;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   A transfer complete flag left over from an aborted transfer is cleared before the next request starts, so
 *   it is not taken for the end of the new request.
 *
 * \details The HW model emulates the write-1-to-clear behaviour of OCTOSPI_FCR.CTCF on OCTOSPI_SR.TCF. A request is
 *          started and aborted, then the second TCF of the abort arrives (TCF set after the abort) and a command
 *          without data is started.
 *
 * \note    Device errata bug AB#2095 (ES0621 2.4.2, ES0565 2.5.2 "TCF set twice on an abort"): after an aborted
 *          memory-mapped write TCF is set a second time when the burst transfer finishes; the workaround is to clear
 *          TCF before the transfers are restarted, the test proves that the module clears it at the start of a
 *          request.
 *
 * \par Expected results
 * - The stale TCF does not complete the new command (no complete callback, the state stays busy).
 * - The TCF set after the start completes the command once.
 */
void Ut_Ospi_Set_Command_StaleTcfAfterAbort_ClearedBeforeStart( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Command_t command;
    ospi_State_t   state = OSPI_STATE_ERROR;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = UT_OSPI_INSTR_WRITE_ENABLE;
    command.InstructionMode = OSPI_LINES_1;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtOspi_HwModel_ClearTcfOnFcr ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );

    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_CompleteCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_BUSY, state );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_TCF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_CompleteCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The abort of the memory-mapped mode is preceded by a data synchronization barrier, the abort of an indirect
 *   request is not.
 *
 * \details The data synchronization barriers are counted by the emulation of the core intrinsics: an indirect read is
 *          aborted, then the memory-mapped mode is started and aborted (Ospi_Set_Abort) and started and stopped
 *          (Ospi_Set_MemoryMappedStop).
 *
 * \note    Device errata bug AB#2101 (ES0621 2.4.9, ES0565 2.5.9 "Setting the ABORT bit does not generate an error on
 *          the AHB bus for undefined-length incremental burst transfers"): ABORT gives no AHB error to an ongoing
 *          undefined-length incremental burst; the workaround is to wait for the end of the transfer before ABORT, the
 *          test proves that the module finishes the accesses of the CPU (barrier) before it sets ABORT.
 *
 * \par Expected results
 * - The abort of the indirect read executes no barrier.
 * - The abort and the stop of the memory-mapped mode execute one barrier each (besides the one of the start).
 */
void Ut_Ospi_Set_Abort_MemoryMapped_BarrierBeforeAbort( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_MappedConfig_t  mapped;
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };
    uint32_t             dsbCnt = 0u;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    CmsisHost_Reset();
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    dsbCnt = CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( ( dsbCnt + 1u ), CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    dsbCnt = CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( ( dsbCnt + 1u ), CmsisHost_Get_InstrCnt( CMSISHOST_INSTR_DSB ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The state and error getters reject invalid parameters and return the state of the instance.
 *
 * \par Expected results
 * - A null pointer, an invalid instance and an uninitialized instance: OSPI_REQUEST_ERROR.
 * - An initialized idle instance: OSPI_STATE_IDLE and no error.
 */
void Ut_Ospi_GetState_InvalidParameter_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_State_t     state     = OSPI_STATE_ERROR;
    ospi_XferError_t xferError = UT_OSPI_PRESCALER_SENTINEL;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_XferError( OSPI_PERIPH_1, &xferError ) );

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_State( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_State( OSPI_PERIPH_CNT, &state ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_XferError( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_XferError( OSPI_PERIPH_1, &xferError ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, xferError );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_IrqPriority() and Ospi_Get_IrqPriority() use the NVIC priority of the instance line.
 *
 * \par Expected results
 * - The priority of the configuration is set at the initialization, a new priority is forwarded and read back.
 * - A failing Nvic, a null pointer and an uninitialized instance: OSPI_REQUEST_ERROR.
 */
void Ut_Ospi_IrqPriority_SetAndGet_ForwardToNvic( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_IrqPrio_t irqPriority = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_IrqPriority( OSPI_PERIPH_1, UT_OSPI_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_IrqPriority( OSPI_PERIPH_1, &irqPriority ) );

    UtOspi_InitMode( OSPI_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_IRQ_PRIO, utOspi_NvicPrio );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_IrqPriority( OSPI_PERIPH_1, UT_OSPI_IRQ_PRIO + 1u ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_IrqPriority( OSPI_PERIPH_1, &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_IRQ_PRIO + 1u, irqPriority );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_IrqPriority( OSPI_PERIPH_1, OSPI_NULL_PTR ) );

    utOspi_NvicPrioState = NVIC_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_IrqPriority( OSPI_PERIPH_1, UT_OSPI_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_IrqPriority( OSPI_PERIPH_1, &irqPriority ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ================================== PINS =================================== */

/**
 * \brief   The pin functions configure the decoded pin as an alternate function pin and reject the unused item.
 *
 * \par Expected results
 * - The clock, inverted clock, chip select, data strobe and data pin: alternate mode, very high speed, push-pull, the
 *   port, pin and alternate function of the item; pull none, none, up, down, none.
 * - The unused items and a failing Gpio module: OSPI_REQUEST_ERROR (the unused items do not call the Gpio module).
 */
void Ut_Ospi_InitGpio_PinItems_ConfigureAlternateFunction( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const uint32_t pinCodes[] =
    {
        (uint32_t)UT_OSPI_CLK_PIN, (uint32_t)UT_OSPI_NCLK_PIN, (uint32_t)UT_OSPI_NCS_PIN,
        (uint32_t)UT_OSPI_DQS_PIN, (uint32_t)UT_OSPI_IO0_PIN
    };
    const gpio_PinPullCfg_t pulls[] =
    {
        GPIO_PIN_PULL_NONE, GPIO_PIN_PULL_NONE, GPIO_PIN_PULL_UP, GPIO_PIN_PULL_DOWN, GPIO_PIN_PULL_NONE
    };

    UtOspi_Mocks();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitClkGpio( UT_OSPI_CLK_PIN ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitNclkGpio( UT_OSPI_NCLK_PIN ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitNcsGpio( UT_OSPI_NCS_PIN ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitDqsGpio( UT_OSPI_DQS_PIN ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitDataGpio( UT_OSPI_IO0_PIN ) );
    TEST_ASSERT_EQUAL_UINT32( sizeof( pinCodes ) / sizeof( pinCodes[0] ), utOspi_GpioCnt );

    for( uint32_t idx = 0u;
         ( utOspi_GpioCnt > idx );
         idx++ )
    {
        TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, utOspi_GpioConfig[idx].PinMode );
        TEST_ASSERT_EQUAL( GPIO_PIN_SPEED_VERY_HIGH, utOspi_GpioConfig[idx].PinSpeed );
        TEST_ASSERT_EQUAL( GPIO_PIN_OUTPUT_PUSHPULL, utOspi_GpioConfig[idx].PinOutType );
        TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PORT( pinCodes[idx] ), utOspi_GpioConfig[idx].PortId );
        TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_PIN( pinCodes[idx] ), utOspi_GpioConfig[idx].PinId );
        TEST_ASSERT_EQUAL( OSPI_BIT_MASK_DECODE_AF( pinCodes[idx] ), utOspi_GpioConfig[idx].PinAltFunction );
        TEST_ASSERT_EQUAL( pulls[idx], utOspi_GpioConfig[idx].PinPull );
    }

    utOspi_GpioCnt = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitClkGpio( OSPI_CLK_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitNclkGpio( OSPI_NCLK_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitNcsGpio( OSPI_NCS_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitDqsGpio( OSPI_DQS_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitDataGpio( OSPI_DATA_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_GpioCnt );

    utOspi_GpioState = GPIO_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitClkGpio( UT_OSPI_CLK_PIN ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ============================== I/O MANAGER ================================ */

/**
 * \brief   Ospi_InitIoManager() returns the error value on a device line without the I/O manager.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR for any configuration (ignored on the lines that have the I/O manager).
 */
void Ut_Ospi_InitIoManager_NoIoManager_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_IO_MANAGER)
    TEST_IGNORE_MESSAGE( "The device line has the I/O manager." );
#else
    ospi_IoManagerConfig_t ioManager;

    ( void )memset( &ioManager, 0, sizeof( ioManager ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( OSPI_NULL_PTR ) );
#endif /* OSPI_LINE_HAS_IO_MANAGER */
}


/**
 * \brief   Ospi_InitIoManager() writes the routing mode and the arbitration time, the routing decides the port the
 *          pins of an instance must belong to.
 *
 * \par Expected results
 * - Direct: CR zero; swapped: MODE; multiplexed to port 1: MUXEN and the arbitration time minus one; to port 2: MUXEN,
 *   MODE and the time (XSPIM of STM32H7R / STM32H7S). The OCTOSPIM of STM32H72x / H73x / H7A3 / H7B0 / H7B3 has no
 *   MODE bit: the routing is in PCR1 / PCR2 (direct: the reset values, swapped: exchanged, multiplexed: the signals of
 *   OCTOSPI1 on the shared port, the chip select of OCTOSPIn on the port n).
 * - An arbitration time out of 1 .. 256 for a multiplexed mode, a mode that is not in the list and a null pointer:
 *   OSPI_REQUEST_ERROR without a register write.
 * - In the swapped mode the first instance takes the pins of port 2 and refuses the pins of port 1.
 * - The I/O manager cannot be changed while an instance is initialized.
 * - The clock of the I/O manager (UT_OSPI_RCC_IOM) is enabled once per valid call before the register write; an
 *   invalid configuration does not enable it; when the Rcc refuses the clock the call returns OSPI_REQUEST_ERROR and
 *   the register is not written.
 */
void Ut_Ospi_InitIoManager_Modes_WriteRegisterAndRoutePins( void )
{
#if defined(OSPI_LINE_HAS_IO_MANAGER)
    ospi_IoManagerConfig_t ioManager;
    ospi_Config_t          config      = UtOspi_Config();
    const uint32_t         req2AckBits = ( ( UT_OSPI_REQ2ACK_CYCLES - 1u ) << OCTOSPIM_CR_REQ2ACK_TIME_Pos );

    UtOspi_Mocks();

    ioManager.Mode          = OSPI_IO_MANAGER_MULTIPLEXED_PORT1;
    ioManager.Req2AckCycles = UT_OSPI_REQ2ACK_CYCLES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_HEX32( ( OCTOSPIM_CR_MUXEN | req2AckBits ), UT_OSPIM->CR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_RccActiveCnt );
    TEST_ASSERT_EQUAL( UT_OSPI_RCC_IOM, utOspi_RccActiveId );
    UtOspi_AssertPorts( ( UT_OSPI_PCR_SIGNALS_OSPI1 | UT_OSPI_PCR_NCS_OSPI1 ), UT_OSPI_PCR_NCS_OSPI2 );

    utOspi_RccActiveState = RCC_REQUEST_ERROR;
    ioManager.Mode        = OSPI_IO_MANAGER_SWAPPED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_RCC_CNT_REFUSED, utOspi_RccActiveCnt );
    TEST_ASSERT_EQUAL_HEX32( ( OCTOSPIM_CR_MUXEN | req2AckBits ), UT_OSPIM->CR );
    utOspi_RccActiveState = RCC_REQUEST_OK;

    ioManager.Mode = OSPI_IO_MANAGER_MULTIPLEXED_PORT2;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_HEX32( ( OCTOSPIM_CR_MUXEN | UT_OSPI_IOM_MODE_BIT | req2AckBits ), UT_OSPIM->CR );
    UtOspi_AssertPorts( UT_OSPI_PCR_NCS_OSPI1, ( UT_OSPI_PCR_SIGNALS_OSPI1 | UT_OSPI_PCR_NCS_OSPI2 ) );

    ioManager.Mode = OSPI_IO_MANAGER_DIRECT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPIM->CR );
    UtOspi_AssertPorts( ( UT_OSPI_PCR_SIGNALS_OSPI1 | UT_OSPI_PCR_NCS_OSPI1 ),
                        ( UT_OSPI_PCR_SIGNALS_OSPI2 | UT_OSPI_PCR_NCS_OSPI2 ) );

    ioManager.Mode          = OSPI_IO_MANAGER_MULTIPLEXED_PORT1;
    ioManager.Req2AckCycles = UT_OSPI_REQ2ACK_CYCLES_TOO_LONG;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    ioManager.Req2AckCycles = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    ioManager.Mode = OSPI_IO_MANAGER_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPIM->CR );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_RCC_CNT_SEQUENCE, utOspi_RccActiveCnt );

    ioManager.Mode          = OSPI_IO_MANAGER_SWAPPED;
    ioManager.Req2AckCycles = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_IOM_MODE_BIT, UT_OSPIM->CR );
    UtOspi_AssertPorts( ( UT_OSPI_PCR_SIGNALS_OSPI2 | UT_OSPI_PCR_NCS_OSPI2 ),
                        ( UT_OSPI_PCR_SIGNALS_OSPI1 | UT_OSPI_PCR_NCS_OSPI1 ) );

    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    UtOspi_AssertUnchanged();

    config.ClkPin        = UT_OSPI_SWAPPED_CLK_PIN;
    config.NcsPin        = UT_OSPI_SWAPPED_NCS_PIN;
    config.DataPin[0]    = UT_OSPI_SWAPPED_IO0_PIN;
    config.DataPin[1]    = UT_OSPI_SWAPPED_IO1_PIN;
    config.DataPin[UT_OSPI_IDX_2]    = UT_OSPI_SWAPPED_IO2_PIN;
    config.DataPin[UT_OSPI_IDX_3]    = UT_OSPI_SWAPPED_IO3_PIN;
    UtOspi_InitOk( &config );

    ioManager.Mode = OSPI_IO_MANAGER_DIRECT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_IOM_MODE_BIT, UT_OSPIM->CR );
#else
    TEST_IGNORE_MESSAGE( "The device line has no I/O manager." );
#endif /* OSPI_LINE_HAS_IO_MANAGER */
}

/* ============================ AUTOMATIC POLLING ============================ */

/**
 * \brief   Ospi_Set_AutoPolling() programs the polling registers and the frame and Ospi_Task reports the match.
 *
 * \par Expected results
 * - CR: polling functional mode, the automatic stop, the AND match; PSMKR, PSMAR, PIR, DLR (length minus one), IR.
 * - The state is polling; the status match flag makes the poll callback report OSPI_POLL_MATCH once, the state becomes
 *   idle (the polling stopped by itself) and further calls do not report again.
 */
void Ut_Ospi_Set_AutoPolling_StopOnMatch_ProgramsAndReportsMatch( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_StatusCommand();
    ospi_PollConfig_t    poll;
    ospi_State_t         state = OSPI_STATE_ERROR;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Match    = UT_OSPI_POLL_MATCH;
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Interval = UT_OSPI_POLL_INTERVAL;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_FMODE_POLL_REG << OCTOSPI_CR_FMODE_Pos ) | OCTOSPI_CR_APMS | OCTOSPI_CR_EN ),
                             UT_OSPI1->CR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_POLL_MASK, UT_OSPI1->PSMKR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_POLL_MATCH, UT_OSPI1->PSMAR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_POLL_INTERVAL, UT_OSPI1->PIR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->DLR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_INSTR_READ_STATUS, UT_OSPI1->IR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_POLLING, state );

    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_PollCnt );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_SMF );
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_PollCnt );
    TEST_ASSERT_EQUAL( OSPI_POLL_MATCH, utOspi_PollResult );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );

    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_PollCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The polling of a one-byte status reads two bytes when the I/O manager multiplexes the instances.
 *
 * \details The I/O manager is set to the multiplexed mode and the polling of a one-byte status is started; then the I/O
 *          manager is set to the direct mode and the same polling is started again.
 *
 * \note    Device errata bug AB#2104 (ES0621 2.4.13, ES0565 2.5.13 "In automatic status-polling and multiplexed modes,
 *          the controller does not request the port if less than two bytes are sent per cycle when OCTOSPI_DLR is
 *          cleared"): the workaround is DLR = 1 (two bytes) with the mask of the second byte cleared in OCTOSPI_PSMKR,
 *          the test proves both in the multiplexed mode and that the direct mode is not changed.
 *
 * \par Expected results
 * - Multiplexed mode: DLR is 1, PSMKR holds the mask of the first byte only (the second byte is masked).
 * - Direct mode: DLR is 0.
 * - Ignored on the device lines without the I/O manager.
 */
void Ut_Ospi_Set_AutoPolling_MultiplexedIoManager_ReadsTwoBytesMasksSecond( void )
{
#if defined(OSPI_LINE_HAS_IO_MANAGER)
    ospi_IoManagerConfig_t ioManager;
    ospi_Config_t          config  = UtOspi_Config();
    const ospi_Command_t   command = UtOspi_StatusCommand();
    ospi_PollConfig_t      poll;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Match    = UT_OSPI_POLL_MATCH;
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Interval = UT_OSPI_POLL_INTERVAL;

    UtOspi_Mocks();

    ioManager.Mode          = OSPI_IO_MANAGER_MULTIPLEXED_PORT1;
    ioManager.Req2AckCycles = UT_OSPI_REQ2ACK_CYCLES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_DLR_TWO_BYTES, UT_OSPI1->DLR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_POLL_MASK, UT_OSPI1->PSMKR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_POLL_MATCH, UT_OSPI1->PSMAR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    ioManager.Mode = OSPI_IO_MANAGER_DIRECT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_InitIoManager( &ioManager ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->DLR );
#else
    TEST_IGNORE_MESSAGE( "The device line has no I/O manager." );
#endif /* OSPI_LINE_HAS_IO_MANAGER */
}


/**
 * \brief   The polling without the automatic stop reports every match until Ospi_Set_Abort, the OR match is selected.
 *
 * \par Expected results
 * - CR: the OR match bit set, the automatic stop bit cleared.
 * - Two matches: two reports, the state stays polling; Ospi_Set_Abort makes the state idle.
 */
void Ut_Ospi_Set_AutoPolling_StopNever_ReportsEveryMatch( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_StatusCommand();
    ospi_PollConfig_t    poll;
    ospi_State_t         state = OSPI_STATE_ERROR;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask      = UT_OSPI_POLL_MASK;
    poll.Interval  = UT_OSPI_POLL_INTERVAL;
    poll.MatchMode = OSPI_MATCH_OR;
    poll.AutoStop  = OSPI_POLL_STOP_NEVER;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_PMM, ( UT_OSPI1->CR & ( OCTOSPI_CR_PMM | OCTOSPI_CR_APMS ) ) );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_SMF );
    Ospi_Task();
    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_PollCnt );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_POLLING, state );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The polling ends with the timeout after the number of calls of Ospi_Task of the request.
 *
 * \par Expected results
 * - No report before the last call; at the last call the poll callback reports OSPI_POLL_TIMEOUT, the abort bit is
 *   set, the state is error and the error mask holds the timeout bit.
 */
void Ut_Ospi_Set_AutoPolling_Timeout_ReportsTimeoutAndAborts( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_StatusCommand();
    ospi_PollConfig_t    poll;
    ospi_State_t         state     = OSPI_STATE_IDLE;
    ospi_XferError_t     xferError = 0u;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask          = UT_OSPI_POLL_MASK;
    poll.Interval      = UT_OSPI_POLL_INTERVAL;
    poll.TimeoutCycles = UT_OSPI_POLL_TIMEOUT_CALLS;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );

    for( uint32_t idx = 1u;
         ( UT_OSPI_POLL_TIMEOUT_CALLS > idx );
         idx++ )
    {
        Ospi_Task();
        TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_PollCnt );
    }

    Ospi_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_PollCnt );
    TEST_ASSERT_EQUAL( OSPI_POLL_TIMEOUT, utOspi_PollResult );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_ABORT, ( UT_OSPI1->CR & OCTOSPI_CR_ABORT ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_ERROR, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_XferError( OSPI_PERIPH_1, &xferError ) );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_TIMEOUT, xferError );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The polling in the ISR mode enables the match and error interrupts and the handler reports the match and the
 *          transfer error.
 *
 * \par Expected results
 * - SMIE and TEIE are set; the handler with the match flag reports OSPI_POLL_MATCH; the polling with the transfer error
 *   flag calls the error callback with the transfer error bit.
 */
void Ut_Ospi_Set_AutoPolling_IsrMode_InterruptReportsMatchAndError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Command_t command = UtOspi_StatusCommand();
    ospi_PollConfig_t    poll;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Interval = UT_OSPI_POLL_INTERVAL;

    UtOspi_InitMode( OSPI_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_SMIE, ( UT_OSPI1->CR & OCTOSPI_CR_SMIE ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_TEIE, ( UT_OSPI1->CR & OCTOSPI_CR_TEIE ) );

    UtOspi_SetStatus( 0u, OCTOSPI_SR_SMF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_PollCnt );
    TEST_ASSERT_EQUAL( OSPI_POLL_MATCH, utOspi_PollResult );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    UtOspi_SetStatus( 0u, OCTOSPI_SR_TEF );
    utOspi_Isr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_XFER_ERROR_TRANSFER, utOspi_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   An invalid polling request is refused before the first register write.
 *
 * \par Expected results
 * - More than four status bytes, a mask or a match value wider than the status bytes, a zero interval, an interval
 *   above the register, a match mode or stop mode that is not in the list, null pointers, a command without data:
 *   OSPI_REQUEST_ERROR, the registers stay unchanged.
 * - A two byte status with a 16-bit mask is accepted.
 */
void Ut_Ospi_Set_AutoPolling_InvalidRequest_ReturnsErrorNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Command_t    command = UtOspi_StatusCommand();
    ospi_PollConfig_t poll;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Interval = UT_OSPI_POLL_INTERVAL;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    UtOspi_Snapshot();

    command.DataLength = UT_OSPI_POLL_LENGTH_TOO_LONG;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );

    command = UtOspi_StatusCommand();
    poll.Mask = UT_OSPI_POLL_MASK_TOO_WIDE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.Mask  = UT_OSPI_POLL_MASK;
    poll.Match = UT_OSPI_POLL_MASK_TOO_WIDE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.Match = UT_OSPI_POLL_MATCH;

    poll.Interval = 0u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.Interval = OSPI_POLL_INTERVAL_MAX + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.Interval = UT_OSPI_POLL_INTERVAL;

    poll.MatchMode = OSPI_MATCH_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.MatchMode = OSPI_MATCH_AND;
    poll.AutoStop  = OSPI_POLL_STOP_CNT;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    poll.AutoStop = OSPI_POLL_STOP_ON_MATCH;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, OSPI_NULL_PTR, &poll ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, OSPI_NULL_PTR ) );
    command.DataMode = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    UtOspi_AssertUnchanged();

    command            = UtOspi_StatusCommand();
    command.DataLength = UT_OSPI_FLEVEL_TWO;
    poll.Mask          = UT_OSPI_POLL_MASK_TWO_BYTES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FLEVEL_TWO - 1u ), UT_OSPI1->DLR );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ============================ MEMORY-MAPPED MODE =========================== */

/**
 * \brief   Ospi_Set_MemoryMapped() selects the mode and writes the read frame, Ospi_Get_MappedBaseAddress gives the
 *   window.
 *
 * \par Expected results
 * - CR: memory-mapped mode without the timeout counter; CCR, TCR, IR: the read command; the write frame is empty
 *   (WCCR zero: a write access is refused by the hardware); the state is memory-mapped.
 * - The window of OCTOSPI1 starts at 0x90000000.
 * - Requests of the indirect mode are refused until Ospi_Set_MemoryMappedStop.
 */
void Ut_Ospi_Set_MemoryMapped_ReadOnly_SelectsModeAndWritesReadFrame( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MappedConfig_t mapped;
    ospi_Address_t      baseAddress = 0u;
    ospi_State_t        state       = OSPI_STATE_IDLE;
    ospi_Data_t         buffer[UT_OSPI_READ_LENGTH] = { 0u };
    const ospi_Command_t readCommand = UtOspi_ReadCommand();

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_FMODE_MAPPED_REG << OCTOSPI_CR_FMODE_Pos ) | OCTOSPI_CR_EN ), UT_OSPI1->CR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DUMMY_CYCLES << OCTOSPI_TCR_DCYC_Pos ), UT_OSPI1->TCR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_INSTR_QUAD_READ, UT_OSPI1->IR );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_CCR_IMODE_Pos )  |
                               ( UT_OSPI_LINES_QUAD_REG   << OCTOSPI_CCR_ADMODE_Pos ) |
                               ( UT_OSPI_SIZE_24_BIT_REG  << OCTOSPI_CCR_ADSIZE_Pos ) |
                               ( UT_OSPI_LINES_QUAD_REG   << OCTOSPI_CCR_DMODE_Pos ) ),
                             UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WCCR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_MEMORY_MAPPED, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_MAPPED_BASE_1, baseAddress );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &readCommand, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The memory-mapped mode with the write access and the inactivity timeout writes the write frame and the
 *   timer.
 *
 * \note    Device errata bug AB#2094 (ES0621 2.4.1, ES0565 2.5.1 "Memory-mapped write error response when DQS output is
 *          disabled"): a cleared DQSE bit of OCTOSPI_WCCR gives an error response to every memory-mapped write; the
 *          expected write frame has DQSE set although the write command has no data strobe.
 *
 * \par Expected results
 * - CR: the timeout counter enable bit set; LPTR: the timeout; WCCR (with DQSE), WTCR, WIR, WABR: the write command.
 */
void Ut_Ospi_Set_MemoryMapped_WriteAccessAndTimeout_WritesWriteFrame( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MappedConfig_t mapped;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand                   = UtOspi_ReadCommand();
    mapped.WriteCommand                  = UtOspi_WriteCommand();
    mapped.WriteCommand.DummyCycles      = UT_OSPI_DUMMY_CYCLES;
    mapped.WriteCommand.AlternateBytes   = UT_OSPI_MAPPED_WRITE_ALTERNATE;
    mapped.WriteAccess                   = OSPI_FUNCTION_ACTIVE;
    mapped.TimeoutCycles                 = UT_OSPI_MAPPED_TIMEOUT;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_TCEN, ( UT_OSPI1->CR & OCTOSPI_CR_TCEN ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_MAPPED_TIMEOUT, UT_OSPI1->LPTR );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_WCCR_IMODE_Pos )  |
                               ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_WCCR_ADMODE_Pos ) |
                               ( UT_OSPI_SIZE_24_BIT_REG  << OCTOSPI_WCCR_ADSIZE_Pos ) |
                               ( UT_OSPI_LINES_SINGLE_REG << OCTOSPI_WCCR_DMODE_Pos ) |
                               OCTOSPI_WCCR_DQSE ),
                             UT_OSPI1->WCCR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_INSTR_PAGE_PROGRAM, UT_OSPI1->WIR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_DUMMY_CYCLES << OCTOSPI_WTCR_DCYC_Pos ), UT_OSPI1->WTCR );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_MAPPED_WRITE_ALTERNATE, UT_OSPI1->WABR );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The write frame of the memory-mapped mode has the data strobe enable bit set for a memory without a data
 *   strobe pin, the read frame is not changed.
 *
 * \details A serial memory without the DQS pin is configured (no data strobe pin, no data strobe in the commands); the
 *          memory-mapped mode is started without and with the write access.
 *
 * \note    Device errata bug AB#2094 (ES0621 2.4.1, ES0565 2.5.1 "Memory-mapped write error response when DQS output is
 *          disabled"): a cleared DQSE bit of OCTOSPI_WCCR gives an error response to every memory-mapped write; the
 *          test proves that the module sets DQSE in the write frame for a memory without DQS pin.
 *
 * \par Expected results
 * - With the write access: OCTOSPI_WCCR.DQSE is set, OCTOSPI_CCR.DQSE (read frame) is cleared.
 * - Without the write access the write frame stays empty (WCCR is zero).
 */
void Ut_Ospi_Set_MemoryMapped_WriteWithoutStrobePin_SetsDqseOfWriteFrame( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MappedConfig_t mapped;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand  = UtOspi_ReadCommand();
    mapped.WriteCommand = UtOspi_WriteCommand();

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WCCR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );

    mapped.WriteAccess = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_WCCR_DQSE, ( UT_OSPI1->WCCR & OCTOSPI_WCCR_DQSE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CCR & OCTOSPI_CCR_DQSE ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   An invalid memory-mapped request is refused before the first register write.
 *
 * \par Expected results
 * - A read command without a data phase, a timeout above the register, an invalid write command, a write access state
 *   that is not in the list, a null pointer, a busy interface: OSPI_REQUEST_ERROR, the registers stay unchanged.
 */
void Ut_Ospi_Set_MemoryMapped_InvalidRequest_ReturnsErrorNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MappedConfig_t mapped;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    UtOspi_Snapshot();

    mapped.ReadCommand.DataMode = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    mapped.TimeoutCycles = UT_OSPI_MAPPED_TIMEOUT_TOO_LONG;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    mapped.TimeoutCycles = 0u;

    mapped.WriteAccess = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    mapped.WriteAccess = (ospi_FunctionState_t)UT_OSPI_INVALID_ITEM;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    UtOspi_AssertUnchanged();

    mapped.WriteAccess = OSPI_FUNCTION_INACTIVE;
    UT_OSPI1->SR       = OCTOSPI_SR_BUSY;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The memory-mapped mode never programs the wrap registers, with and without the data strobe.
 *
 * \details A quad memory without the data strobe and an octal DTR memory with the data strobe are started in the
 *          memory-mapped mode (read and write frame); the wrap registers are read back after both.
 *
 * \note    Device errata bug AB#2097 (ES0621 2.4.4, ES0565 2.5.4 "Memory wrap instruction not enabled when DQS is
 *          disabled"): the memory wrap instruction of OCTOSPI_WPxxx is not generated when DQS is disabled and has no
 *          workaround; the module avoids the erratum by not using the memory wrap instruction, the test proves that
 *          OCTOSPI_WPCCR, WPTCR, WPIR and WPABR are never written.
 *
 * \par Expected results
 * - OCTOSPI_WPCCR, OCTOSPI_WPTCR, OCTOSPI_WPIR and OCTOSPI_WPABR are zero in both configurations.
 */
void Ut_Ospi_Set_MemoryMapped_WithAndWithoutStrobe_WrapRegistersNotWritten( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t       config  = UtOspi_Config();
    ospi_Command_t      command = UtOspi_WriteCommand();
    ospi_MappedConfig_t mapped;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand  = UtOspi_ReadCommand();
    mapped.WriteCommand = UtOspi_WriteCommand();
    mapped.WriteAccess  = OSPI_FUNCTION_ACTIVE;

    UtOspi_InitOk( &config );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPCCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPTCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPIR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPABR );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    UtOspi_SetOctalPins( &config );
    config.DqsPin = UT_OSPI_DQS_PIN;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );

    command.InstructionMode = OSPI_LINES_8;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.DataMode        = OSPI_LINES_8;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.DataStrobe      = OSPI_FUNCTION_ACTIVE;
    mapped.ReadCommand      = UtOspi_ReadCommand();
    mapped.ReadCommand.DataMode   = OSPI_LINES_8;
    mapped.ReadCommand.DataDtr    = OSPI_FUNCTION_ACTIVE;
    mapped.ReadCommand.DataStrobe = OSPI_FUNCTION_ACTIVE;
    mapped.WriteCommand     = command;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_WCCR_DQSE, ( UT_OSPI1->WCCR & OCTOSPI_WCCR_DQSE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPCCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPTCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPIR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPABR );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The memory-mapped mode is refused for a memory in clock mode 3 and accepted in clock mode 0.
 *
 * \details The instance is initialized with the clock mode 3 (clock high while the chip select is released); the
 *          memory-mapped mode and an indirect read are requested, then the memory is configured in clock mode 0.
 *
 * \note    Device errata bug AB#2096 (ES0621 2.4.3, ES0565 2.5.3 "Deadlock in clock mode 3 when prefetching the 64
 *          upper memory bytes"): in clock mode 3 a memory-mapped request one memory clock cycle after an access to the
 *          64 upper memory bytes may deadlock the interface; the module cannot keep the bus masters away from these
 *          bytes, the test proves that the memory-mapped mode needs clock mode 0.
 *
 * \note    STM32H72x / H73x / H7A3 / H7B0 / H7B3: clock mode 3 is refused by Ospi_Init already (ES0491 / ES0478 "Byte
 *          possibly dropped during an SDR read in clock mode 3 when a transfer gets automatically split", ES0491
 *          "Received data corrupted after arbitration ownership toggles when using clock mode 3 and no DQS for read
 *          direction").
 *
 * \par Expected results
 * - Clock mode 3: Ospi_Set_MemoryMapped returns OSPI_REQUEST_ERROR and writes no register; the indirect read is
 *   accepted (OCTOSPI: Ospi_Init returns OSPI_REQUEST_ERROR without a register write).
 * - Clock mode 0: Ospi_Set_MemoryMapped returns OSPI_REQUEST_OK.
 */
void Ut_Ospi_Set_MemoryMapped_ClockMode3_RefusedClockMode0_Accepted( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1) && \
    !defined(OSPI_LINE_XSPI)
    ospi_Config_t       config = UtOspi_Config();
    ospi_MappedConfig_t mapped;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    config.Memory.ClockMode = OSPI_CLOCK_MODE_IDLE_HIGH;
    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Init( &config ) );
    UtOspi_AssertUnchanged();

    config.Memory.ClockMode = OSPI_CLOCK_MODE_IDLE_LOW;
    UtOspi_InitOk( &config );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
#elif defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t        config  = UtOspi_Config();
    ospi_MappedConfig_t  mapped;
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    config.Memory.ClockMode = OSPI_CLOCK_MODE_IDLE_HIGH;
    UtOspi_InitOk( &config );
    UtOspi_Snapshot();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    UtOspi_AssertUnchanged();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    config.Memory.ClockMode = OSPI_CLOCK_MODE_IDLE_LOW;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_MemoryMappedStop() aborts the memory-mapped mode and the indirect mode works again.
 *
 * \par Expected results
 * - Not in the memory-mapped mode: OSPI_REQUEST_ERROR.
 * - After the stop: the abort bit is set, the timeout counter is disabled, the functional mode is indirect write, the
 *   state is idle and a read is accepted.
 * - Ospi_Get_MappedBaseAddress rejects a null pointer and an uninitialized instance.
 */
void Ut_Ospi_Set_MemoryMappedStop_Mapped_AbortsAndIdles( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_MappedConfig_t  mapped;
    const ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };
    ospi_Address_t       baseAddress = 0u;
    ospi_State_t         state       = OSPI_STATE_MEMORY_MAPPED;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand   = UtOspi_ReadCommand();
    mapped.TimeoutCycles = UT_OSPI_MAPPED_TIMEOUT;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress ) );

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, OSPI_NULL_PTR ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_ABORT, ( UT_OSPI1->CR & OCTOSPI_CR_ABORT ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->CR & OCTOSPI_CR_TCEN ) );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_FMODE_WRITE_REG << OCTOSPI_CR_FMODE_Pos ), ( UT_OSPI1->CR & OCTOSPI_CR_FMODE ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The second instance (OCTOSPI2 / XSPI2) has its own window at 0x70000000 and its own registers.
 *
 * \par Expected results
 * - The second instance initialized with the pins of port 2 (direct I/O manager mode): its registers hold the device
 *   configuration, the registers of the first instance stay untouched, the Rcc activates the kernel clock of the
 *   second instance, the window base is 0x70000000.
 * - Ignored on the lines without OCTOSPI.
 */
void Ut_Ospi_Init_SecondInstance_UsesOwnRegistersAndWindow( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_2) && \
    defined(OSPI_LINE_HAS_IO_MANAGER)
    ospi_Config_t  config = UtOspi_Config();
    ospi_Address_t baseAddress = 0u;

    config.PeriphId   = OSPI_PERIPH_2;
    config.ClkSrc     = OSPI_CLK_SRC_OSPI2_HCLK;
    config.ClkPin     = UT_OSPI_SWAPPED_CLK_PIN;
    config.NcsPin     = UT_OSPI_SWAPPED_NCS_PIN;
    config.DataPin[0] = UT_OSPI_SWAPPED_IO0_PIN;
    config.DataPin[1] = UT_OSPI_SWAPPED_IO1_PIN;
    config.DataPin[UT_OSPI_IDX_2] = UT_OSPI_SWAPPED_IO2_PIN;
    config.DataPin[UT_OSPI_IDX_3] = UT_OSPI_SWAPPED_IO3_PIN;

    UtOspi_Snapshot();
    UtOspi_InitOk( &config );

    UtOspi_AssertUnchanged();
    TEST_ASSERT_EQUAL( UT_OSPI_RCC_2_HCLK, utOspi_RccActiveId );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_CR_EN, UT_OSPI2->CR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_50MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI2->DCR2 );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_2, &baseAddress ) );
    TEST_ASSERT_EQUAL_HEX32( UT_OSPI_MAPPED_BASE_2, baseAddress );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress ) );
#else
    TEST_IGNORE_MESSAGE( "The device line has one OCTOSPI instance." );
#endif /* OSPI_LINE_HAS_PERIPH_2 */
}

/* ===================== DOUBLE TRANSFER RATE AND DATA STROBE ================ */

/**
 * \brief   An octal read with the double transfer rate and the data strobe programs the DTR and DQS bits.
 *
 * \par Expected results
 * - CCR: instruction on eight lines, 16 bits, DTR; address on eight lines, 32 bits, DTR; data on eight lines, DTR,
 *   data strobe; TCR: the dummy cycles.
 */
void Ut_Ospi_Set_Read_OctalDtrWithStrobe_ProgramsDtrAndStrobeBits( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t  config  = UtOspi_Config();
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t    buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.DqsPin            = UT_OSPI_DQS_PIN;
    config.Memory.Type       = OSPI_MEMORY_MICRON;
    UtOspi_InitOk( &config );

    command.InstructionMode = OSPI_LINES_8;
    command.InstructionSize = OSPI_SIZE_16_BIT;
    command.InstructionDtr  = OSPI_FUNCTION_ACTIVE;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.AddressDtr      = OSPI_FUNCTION_ACTIVE;
    command.DataMode        = OSPI_LINES_8;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.DataStrobe      = OSPI_FUNCTION_ACTIVE;
    command.DummyCycles     = UT_OSPI_OCTAL_DUMMY_CYCLES;
    command.Address         = UT_OSPI_ADDRESS - 1u;
    command.DataLength      = UT_OSPI_EVEN_LENGTH;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_OCTAL_REG << OCTOSPI_CCR_IMODE_Pos )  |
                               ( 1u << OCTOSPI_CCR_ISIZE_Pos )                       |
                               OCTOSPI_CCR_IDTR                                      |
                               ( UT_OSPI_LINES_OCTAL_REG << OCTOSPI_CCR_ADMODE_Pos ) |
                               ( UT_OSPI_SIZE_32_BIT_REG << OCTOSPI_CCR_ADSIZE_Pos ) |
                               OCTOSPI_CCR_ADDTR                                     |
                               ( UT_OSPI_LINES_OCTAL_REG << OCTOSPI_CCR_DMODE_Pos )  |
                               OCTOSPI_CCR_DDTR                                      |
                               OCTOSPI_CCR_DQSE ),
                             UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_OCTAL_DUMMY_CYCLES << OCTOSPI_TCR_DCYC_Pos ), UT_OSPI1->TCR );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The commands refused by the device errata of the OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3.
 *
 * \par Expected results
 * - A quad read with the data strobe: OSPI_REQUEST_ERROR on the OCTOSPI ("Single-, dual- and quad-SPI modes not
 *   functional with DQS input enabled", ES0491 / ES0478), started on the XSPI of STM32H7R / STM32H7S.
 * - An octal double transfer rate read without the data strobe ("OCTOSPI DDR mode not supported with DQS disabled")
 *   and an octal read without an address phase ("Indirect read and automatic status-polling transfers without
 *   address phase not starting"): OSPI_REQUEST_ERROR on STM32H7A3 / H7B0 / H7B3 (ES0478), started on the other lines.
 */
void Ut_Ospi_Set_Read_OctospiErrata_CommandsRefused( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t  config  = UtOspi_Config();
    ospi_Command_t command = UtOspi_ReadCommand();
    ospi_Data_t    buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.DqsPin      = UT_OSPI_DQS_PIN;
    config.Memory.Type = OSPI_MEMORY_MICRON;
    UtOspi_InitOk( &config );

    command.DataStrobe = OSPI_FUNCTION_ACTIVE;
    command.DataLength = UT_OSPI_EVEN_LENGTH;
    TEST_ASSERT_EQUAL( UT_OSPI_QUAD_DQS_RESULT, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    command                 = UtOspi_ReadCommand();
    command.InstructionMode = OSPI_LINES_8;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.DataMode        = OSPI_LINES_8;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.DataLength      = UT_OSPI_EVEN_LENGTH;
    TEST_ASSERT_EQUAL( UT_OSPI_ES0478_RESULT, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    command.DataDtr     = OSPI_FUNCTION_INACTIVE;
    command.AddressMode = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( UT_OSPI_ES0478_RESULT, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The polling and the HyperBus settings refused by the device errata of the OCTOSPI.
 *
 * \par Expected results
 * - The AND match with the mask 0: OSPI_REQUEST_ERROR without a register write on the OCTOSPI ("Spurious interrupt in
 *   AND-match polling mode with full data masking", ES0491 / ES0478), started on the XSPI.
 * - A HyperBus memory with an access time of five cycles: OSPI_REQUEST_ERROR on STM32H72x / H73x ("At least six cycles
 *   memory latency must be set when DQS is used for HyperBus memories", ES0491), accepted on the other lines.
 */
void Ut_Ospi_OctospiErrata_PollingAndHyperBusRefused( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t     config  = UtOspi_Config();
    ospi_Command_t    command = UtOspi_StatusCommand();
    ospi_PollConfig_t poll;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.MatchMode = OSPI_MATCH_AND;
    poll.Mask      = 0u;
    poll.Interval  = UT_OSPI_POLL_INTERVAL;

    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( UT_OSPI_AND_MASK0_RESULT, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    UtOspi_SetOctalPins( &config );
    config.DqsPin                     = UT_OSPI_DQS_PIN;
    config.Memory.Type                = OSPI_MEMORY_HYPERBUS_MEMORY;
    config.Memory.HyperAccessCycles   = UT_OSPI_HYPER_ACCESS_FIVE;
    config.Memory.HyperRecoveryCycles = UT_OSPI_HYPER_RECOVERY_CYCLES;
    TEST_ASSERT_EQUAL( UT_OSPI_ES0491_RESULT, Ospi_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   The data strobe and the double transfer rate rules of the commands are checked before a register write.
 *
 * \par Expected results
 * - The data strobe without the data strobe pin, the sampling shift with the double transfer rate, an indirect octal
 *   DTR write without the data strobe and an odd length, a memory-mapped octal DTR write without the data strobe:
 *   OSPI_REQUEST_ERROR.
 * - The same write with an even length is accepted (STM32H7A3 / H7B0 / H7B3: refused, "OCTOSPI DDR mode not supported
 *   with DQS disabled", ES0478); the memory-mapped write with the data strobe is accepted.
 */
void Ut_Ospi_Set_Write_DtrRules_RefuseInvalidStrobeAndShift( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t       config  = UtOspi_Config();
    ospi_Command_t      command = UtOspi_WriteCommand();
    ospi_Command_t      readCommand = UtOspi_ReadCommand();
    ospi_MappedConfig_t mapped;
    ospi_Data_t         buffer[UT_OSPI_EVEN_LENGTH + 1u] = { 0u };

    UtOspi_SetOctalPins( &config );
    UtOspi_InitOk( &config );

    command.InstructionMode = OSPI_LINES_8;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.DataMode        = OSPI_LINES_8;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.Address         = UT_OSPI_ADDRESS;

    command.DataStrobe = OSPI_FUNCTION_ACTIVE;
    command.DataLength = UT_OSPI_EVEN_LENGTH;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );

    command.DataStrobe = OSPI_FUNCTION_INACTIVE;
    command.DataLength = UT_OSPI_ODD_LENGTH;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    command.DataLength = UT_OSPI_EVEN_LENGTH;
    TEST_ASSERT_EQUAL( UT_OSPI_ES0478_RESULT, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    readCommand.DataMode    = OSPI_LINES_8;
    readCommand.DataDtr     = OSPI_FUNCTION_ACTIVE;
    mapped.ReadCommand      = readCommand;
    mapped.WriteCommand     = command;
    mapped.WriteAccess      = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    config.DqsPin = UT_OSPI_DQS_PIN;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    mapped.WriteCommand.DataStrobe = OSPI_FUNCTION_ACTIVE;
    mapped.ReadCommand.DataStrobe  = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config.Memory.SamplingShift = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    command.DataStrobe = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/**
 * \brief   An indirect octal DTR write with the data strobe at an odd address is refused before a register is written.
 *
 * \details An octal memory with the data strobe pin is initialized; indirect writes with the data strobe are requested
 *          at an odd and at an even address in octal DTR, and at an odd address without the double transfer rate.
 *
 * \note    Device errata bug AB#2098 (ES0621 2.4.5, ES0565 2.5.5 "Deadlock or write-data corruption after spurious
 *          write to a misaligned address in OCTOSPI_AR register"): an odd address in OCTOSPI_AR with FMODE = 00 and
 *          DQSE = 1 for two bytes per clock cycle may deadlock the first memory-mapped request or corrupt the writes
 *          when the write is not triggered before the memory-mapped mode starts, there is no workaround; the module
 *          never writes a misaligned address to OCTOSPI_AR in this configuration, the test proves the refusal.
 *
 * \par Expected results
 * - Octal DTR write with the data strobe at an odd address: OSPI_REQUEST_ERROR, the registers stay unchanged.
 * - The same write at an even address and the write at the odd address without the double transfer rate are accepted.
 */
void Ut_Ospi_Set_Write_OctalDtrStrobeOddAddress_RefusedNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t  config  = UtOspi_Config();
    ospi_Command_t command = UtOspi_WriteCommand();
    ospi_Data_t    buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.DqsPin = UT_OSPI_DQS_PIN;
    UtOspi_InitOk( &config );

    command.InstructionMode = OSPI_LINES_8;
    command.AddressMode     = OSPI_LINES_8;
    command.AddressSize     = OSPI_SIZE_32_BIT;
    command.DataMode        = OSPI_LINES_8;
    command.DataDtr         = OSPI_FUNCTION_ACTIVE;
    command.DataStrobe      = OSPI_FUNCTION_ACTIVE;
    command.DataLength      = UT_OSPI_EVEN_LENGTH;
    command.Address         = ( UT_OSPI_ADDRESS + 1u );

    UtOspi_Snapshot();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    UtOspi_AssertUnchanged();

    command.Address = UT_OSPI_ADDRESS;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    command.Address = ( UT_OSPI_ADDRESS + 1u );
    command.DataDtr = OSPI_FUNCTION_INACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/**
 * \brief   An indirect write that reaches beyond the first 256 Mbytes of the memory is refused, the reads and the
 *   writes inside are accepted.
 *
 * \details A memory of 1 Gbyte is initialized; writes are requested ending at, crossing and starting at the 256 Mbyte
 *          limit and a read is requested above the limit.
 *
 * \note    Device errata bug AB#2099 (ES0621 2.4.7, ES0565 2.5.7 "Indirect write mode limited to 256 Mbytes"): an
 *          indirect write above 256 Mbytes is performed inside the first 256 Mbytes and corrupts the memory; the
 *          workaround is to write inside the first 256 Mbytes, the test proves the refusal of the writes beyond.
 *
 * \par Expected results
 * - The write whose last byte is the last byte of the first 256 Mbytes is accepted.
 * - The write that crosses the limit and the write that starts at the limit: OSPI_REQUEST_ERROR, no register written.
 * - The read above the limit is accepted.
 */
void Ut_Ospi_Set_Write_Beyond256Mbytes_RefusedNoRegisterWrite( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t  config  = UtOspi_Config();
    ospi_Command_t command = UtOspi_WriteCommand();
    ospi_Command_t readCommand = UtOspi_ReadCommand();
    ospi_Data_t    buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    config.Memory.SizeBytes = UT_OSPI_BIG_MEM_SIZE_BYTES;
    UtOspi_InitOk( &config );

    command.AddressSize = OSPI_SIZE_32_BIT;
    command.DataLength  = UT_OSPI_WRITE_PAIR_LENGTH;
    command.Address     = ( UT_OSPI_WRITE_LIMIT_BYTES - UT_OSPI_WRITE_PAIR_LENGTH );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    UtOspi_Snapshot();
    command.Address = ( UT_OSPI_WRITE_LIMIT_BYTES - UT_OSPI_WRITE_PAIR_LENGTH + 1u );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    command.Address = UT_OSPI_WRITE_LIMIT_BYTES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Write( OSPI_PERIPH_1, &command, buffer ) );
    UtOspi_AssertUnchanged();

    readCommand.AddressSize = OSPI_SIZE_32_BIT;
    readCommand.Address     = UT_OSPI_WRITE_LIMIT_BYTES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &readCommand, buffer ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/**
 * \brief   The external memory select bit of the control register is never set by the module, in no mode.
 *
 * \details The control register is read after the initialization, after an indirect read, an indirect write, the
 *          automatic polling, the memory-mapped mode and its stop, and after the initialization of a dual-quad memory.
 *
 * \note    Device errata bug AB#2100 (ES0621 2.4.8, ES0565 2.5.8 "Read-modify-write operation does not clear the MSEL
 *          bit"): MSEL of OCTOSPI_CR stays set when it is cleared by a read-modify-write, only a single write that
 *          clears bit 7 and bit 30 clears it; the module avoids the erratum by never setting MSEL, the test proves
 *          that bit 7 and bit 30 of OCTOSPI_CR stay cleared.
 *
 * \par Expected results
 * - Bit 7 and bit 30 of OCTOSPI_CR are zero in every step.
 */
void Ut_Ospi_AllModes_ControlRegister_MselNeverSet( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t        config  = UtOspi_Config();
    const ospi_Command_t readCommand  = UtOspi_ReadCommand();
    const ospi_Command_t writeCommand = UtOspi_WriteCommand();
    const ospi_Command_t statusCommand = UtOspi_StatusCommand();
    ospi_PollConfig_t    poll;
    ospi_MappedConfig_t  mapped;
    ospi_Data_t          buffer[UT_OSPI_READ_LENGTH] = { 0u };

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Match    = UT_OSPI_POLL_MATCH;
    poll.Interval = UT_OSPI_POLL_INTERVAL;
    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_ReadCommand();

    UtOspi_InitOk( &config );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &readCommand, buffer ) );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Write( OSPI_PERIPH_1, &writeCommand, buffer ) );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &statusCommand, &poll ) );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    UtOspi_AssertMselCleared();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    UtOspi_SetOctalPins( &config );
    config.Memory.DualQuad = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    UtOspi_AssertMselCleared();
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ================================ HYPERBUS ================================= */

/**
 * \brief   A HyperBus read programs the HyperBus frame and the latency mode, the other commands and the polling are
 *   refused.
 *
 * \par Expected results
 * - CCR: address on eight lines, 32 bits, DTR; data on eight lines, DTR, data strobe; no instruction; HLCR.LM is
 *   cleared for the variable latency and set for the fixed latency.
 * - An odd address, an instruction phase, dummy cycles, a command without the data strobe, a command without a data
 *   phase (Ospi_Set_Command) and the automatic polling: OSPI_REQUEST_ERROR.
 * - The memory-mapped mode of the HyperBus memory writes the latency mode of the read command, a write command with
 *   another latency mode is refused.
 */
void Ut_Ospi_Set_Read_HyperBus_ProgramsHyperFrameAndLatencyMode( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t       config  = UtOspi_Config();
    ospi_Command_t      command = UtOspi_HyperCommand();
    ospi_PollConfig_t   poll;
    ospi_MappedConfig_t mapped;
    ospi_Data_t         buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.DqsPin                       = UT_OSPI_DQS_PIN;
    config.Memory.Type                  = OSPI_MEMORY_HYPERBUS_MEMORY;
    config.Memory.HyperAccessCycles     = UT_OSPI_HYPER_ACCESS_CYCLES;
    config.Memory.HyperRecoveryCycles   = UT_OSPI_HYPER_RECOVERY_CYCLES;
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( ( ( UT_OSPI_LINES_OCTAL_REG << OCTOSPI_CCR_ADMODE_Pos ) |
                               ( UT_OSPI_SIZE_32_BIT_REG << OCTOSPI_CCR_ADSIZE_Pos ) |
                               OCTOSPI_CCR_ADDTR                                     |
                               ( UT_OSPI_LINES_OCTAL_REG << OCTOSPI_CCR_DMODE_Pos )  |
                               OCTOSPI_CCR_DDTR                                      |
                               OCTOSPI_CCR_DQSE ),
                             UT_OSPI1->CCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->HLCR & OCTOSPI_HLCR_LM ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    command.HyperbusLatency = OSPI_HYPERBUS_LATENCY_FIXED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_HLCR_LM, ( UT_OSPI1->HLCR & OCTOSPI_HLCR_LM ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    UtOspi_Snapshot();
    command = UtOspi_HyperCommand();
    command.Address = UT_OSPI_ADDRESS + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    command                 = UtOspi_HyperCommand();
    command.InstructionMode = OSPI_LINES_1;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    command             = UtOspi_HyperCommand();
    command.DummyCycles = UT_OSPI_DUMMY_CYCLES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    command            = UtOspi_HyperCommand();
    command.DataStrobe = OSPI_FUNCTION_INACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    command          = UtOspi_HyperCommand();
    command.DataMode = OSPI_LINES_NONE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );

    command = UtOspi_HyperCommand();
    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Mask     = UT_OSPI_POLL_MASK;
    poll.Interval = UT_OSPI_POLL_INTERVAL;
    command.DataLength = 1u + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );
    UtOspi_AssertUnchanged();

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand                  = UtOspi_HyperCommand();
    mapped.ReadCommand.HyperbusLatency  = OSPI_HYPERBUS_LATENCY_FIXED;
    mapped.WriteCommand                 = UtOspi_HyperCommand();
    mapped.WriteAccess                  = OSPI_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    mapped.WriteCommand.HyperbusLatency = OSPI_HYPERBUS_LATENCY_FIXED;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL_HEX32( OCTOSPI_HLCR_LM, ( UT_OSPI1->HLCR & OCTOSPI_HLCR_LM ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/**
 * \brief   The reads of a HyperBus memory (indirect and memory-mapped) are linear, the wrap registers are never
 *   written.
 *
 * \details A HyperBus memory (the protocol that has the hybrid wrap) is read by two indirect reads at consecutive
 *          addresses and then started in the memory-mapped mode.
 *
 * \note    Device errata bug AB#2102 (ES0621 2.4.10, ES0565 2.5.10 "Read data corruption when a wrap transaction is
 *          followed by a linear read to the same MSB address"): a linear read after a wrap transaction with the same
 *          start address bits ADDR[27:2] takes back the prefetched data and corrupts the data, there is no
 *          workaround; the module avoids the erratum by never configuring a wrapped read, the test proves that
 *          OCTOSPI_WPCCR, WPTCR, WPIR and WPABR are never written.
 *
 * \par Expected results
 * - OCTOSPI_WPCCR, OCTOSPI_WPTCR, OCTOSPI_WPIR and OCTOSPI_WPABR are zero after the reads and after the start of the
 *   memory-mapped mode.
 */
void Ut_Ospi_Set_Read_HyperBusLinearReads_WrapRegistersNotWritten( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t       config  = UtOspi_Config();
    ospi_Command_t      command = UtOspi_HyperCommand();
    ospi_MappedConfig_t mapped;
    ospi_Data_t         buffer[UT_OSPI_EVEN_LENGTH] = { 0u };

    UtOspi_SetOctalPins( &config );
    config.DqsPin                       = UT_OSPI_DQS_PIN;
    config.Memory.Type                  = OSPI_MEMORY_HYPERBUS_MEMORY;
    config.Memory.HyperAccessCycles     = UT_OSPI_HYPER_ACCESS_CYCLES;
    config.Memory.HyperRecoveryCycles   = UT_OSPI_HYPER_RECOVERY_CYCLES;
    UtOspi_InitOk( &config );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    command.Address = ( command.Address + command.DataLength );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = UtOspi_HyperCommand();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPCCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPTCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPIR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_OSPI1->WPABR );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}

/* ================================= TUNING ================================== */

/**
 * \brief   Ospi_Set_Tuning() calibrates the delay block, tries the phases with the test of the application and keeps
 *   the
 *          delay block in the sampling path.
 *
 * \par Expected results
 * - The delay block of OCTOSPI1 is initialized with the kernel clock and the first phase, the tuning runs once with
 *   the phase range and the minimum width of the configuration, the test of the application is called for every phase
 *   with the instance identification.
 * - The delay block bypass bit is cleared afterwards.
 * - A second tuning releases the first one (Dlyb_Deinit) before it starts again.
 * - STM32H7R / STM32H7S (no delay block): the prescaler is written again with its value (a new calibration of the
 *   high-speed interface), the test of the application runs once, the Dlyb module is not called.
 */
void Ut_Ospi_Set_Tuning_PassingWindow_KeepsDelayBlockInPath( void )
{
#if defined(OSPI_LINE_XSPI)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    utOspi_TestPhase = UT_OSPI_PHASE_PASS_FIRST;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_TestCallCnt );
    TEST_ASSERT_EQUAL( OSPI_PERIPH_1, utOspi_TestPeriph );
    TEST_ASSERT_EQUAL_HEX32( ( UT_OSPI_PRESCALER_50MHZ << OCTOSPI_DCR2_PRESCALER_Pos ), UT_OSPI1->DCR2 );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybTuneCnt );
#elif defined(OSPI_LINE_HAS_PERIPH_1)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL_HEX32( OSPI_DCR1_DELAY_BYPASS, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybInitCnt );
    TEST_ASSERT_EQUAL( DLYB_PERIPH_OCTOSPI1, utOspi_DlybConfig.PeriphId );
    TEST_ASSERT_EQUAL_UINT32( UT_OSPI_KERNEL_CLK_HZ, utOspi_DlybConfig.InputClockHz );
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_PHASE_FIRST, utOspi_DlybConfig.StartPhase );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybTuneCnt );
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_PHASE_FIRST, utOspi_DlybTuning.FirstPhase );
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_PHASE_LAST, utOspi_DlybTuning.LastPhase );
    TEST_ASSERT_EQUAL_UINT8( UT_OSPI_PHASE_MIN_WIDTH, utOspi_DlybTuning.MinWindowWidth );
    TEST_ASSERT_EQUAL_UINT32( ( UT_OSPI_PHASE_LAST - UT_OSPI_PHASE_FIRST + 1u ), utOspi_TestCallCnt );
    TEST_ASSERT_EQUAL( OSPI_PERIPH_1, utOspi_TestPeriph );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybDeinitCnt );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybDeinitCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_DlybInitCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   A tuning without a passing window or with a failing length detection releases and bypasses the delay block.
 *
 * \par Expected results
 * - No phase passes: OSPI_REQUEST_ERROR, the bypass bit is set, the delay block is deinitialized.
 * - The length detection fails: OSPI_REQUEST_ERROR, no tuning run, the bypass bit is set.
 * - STM32H7R / STM32H7S: the test of the application fails after the calibration: OSPI_REQUEST_ERROR, no Dlyb call.
 */
void Ut_Ospi_Set_Tuning_NoWindowOrLengthFailure_BypassesDelayBlock( void )
{
#if defined(OSPI_LINE_XSPI)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    utOspi_TestPhase     = UT_OSPI_PHASE_FIRST;
    utOspi_TestPassFirst = UT_OSPI_PHASE_LAST + 1u;
    utOspi_TestPassLast  = UT_OSPI_PHASE_LAST + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_TestCallCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybDeinitCnt );
#elif defined(OSPI_LINE_HAS_PERIPH_1)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );

    utOspi_TestPassFirst = UT_OSPI_PHASE_LAST + 1u;
    utOspi_TestPassLast  = UT_OSPI_PHASE_LAST + 1u;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_HEX32( OSPI_DCR1_DELAY_BYPASS, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybDeinitCnt );

    utOspi_DlybLengthState = DLYB_REQUEST_ERROR;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybTuneCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_DCR1_DELAY_BYPASS, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   Ospi_Set_Tuning() refuses a missing test, an invalid phase range, a busy interface and an uninitialized
 *   instance.
 *
 * \par Expected results
 * - OSPI_REQUEST_ERROR, the delay block is not touched.
 */
void Ut_Ospi_Set_Tuning_InvalidRequest_ReturnsError( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_Config_t config = UtOspi_Config();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );

    config.Tuning.TestCallback = OSPI_NULL_PTR;
    UtOspi_InitOk( &config );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config                   = UtOspi_Config();
    config.Tuning.FirstPhase = UT_OSPI_PHASE_LAST;
    config.Tuning.LastPhase  = UT_OSPI_PHASE_FIRST;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config = UtOspi_Config();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    UT_OSPI1->SR = OCTOSPI_SR_BUSY;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybTuneCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief   A change of the memory clock and the deinitialization drop the tuning.
 *
 * \par Expected results
 * - Ospi_Set_ClkFreq to another frequency: the delay block is deinitialized and the bypass bit is set again.
 * - Ospi_Set_ClkFreq to the same achieved frequency keeps the tuning.
 * - Ospi_Deinit of a tuned instance deinitializes the delay block.
 * - STM32H7R / STM32H7S: no delay block, the clock change and the deinitialization of a tuned instance succeed without
 *   a Dlyb call.
 */
void Ut_Ospi_Set_ClkFreq_TuningActive_DropsTuningOnChange( void )
{
#if defined(OSPI_LINE_XSPI)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    utOspi_TestPhase = UT_OSPI_PHASE_PASS_FIRST;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybDeinitCnt );
#elif defined(OSPI_LINE_HAS_PERIPH_1)
    UtOspi_InitMode( OSPI_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_HZ ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utOspi_DlybDeinitCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_ClkFreq( OSPI_PERIPH_1, UT_OSPI_MEM_CLK_25MHZ ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utOspi_DlybDeinitCnt );
    TEST_ASSERT_EQUAL_HEX32( OSPI_DCR1_DELAY_BYPASS, ( UT_OSPI1->DCR1 & OSPI_DCR1_DELAY_BYPASS ) );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, utOspi_DlybDeinitCnt );
#else
    TEST_IGNORE_MESSAGE( UT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}
