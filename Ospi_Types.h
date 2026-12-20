/**
 * \author Mr.Nobody
 * \defgroup Ospi Ospi
 * \brief Ospi module
 */

/**
 * \author Mr.Nobody
 * \file Ospi_Types.h
 * \ingroup Ospi
 * \brief Ospi module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file. STM32H7 has two variants of the
 * interface (see the module README, chapter "STM32H7 implementation"):
 * - STM32H723 / H725 / H730 / H733 / H735, STM32H7A3 / H7B0 / H7B3: OCTOSPI1 / OCTOSPI2 with the
 *   I/O manager OCTOSPIM (port configuration registers) and the delay blocks DLYB_OCTOSPI1 / 2;
 * - STM32H7R3 / H7R7 / H7S3 / H7S7: XSPI1 / XSPI2 with the I/O manager XSPIM, the IP of the OCTOSPI
 *   of STM32H5 (the STM32H5 CMSIS header names it XSPI as well) with an integrated calibration;
 * - STM32H742 .. H757 have no OCTOSPI (QUADSPI): every function returns an error.
 *
 */

#ifndef OSPI_OSPI_TYPES_H
#define OSPI_OSPI_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
#include "Nvic_Port.h"                      /* NVIC Port module definitions   */
#include "Gpdma_Types.h"                    /* GPDMA types definitions        */
#include "Stm32.h"                          /* Instances of the device line   */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/**
 * \brief Instances of the device line: OSPI_LINE_HAS_PERIPH_1 / _2 (OCTOSPI1 / OCTOSPI2 or XSPI1 / XSPI2),
 *        OSPI_LINE_HAS_IO_MANAGER (OCTOSPIM or XSPIM), OSPI_LINE_XSPI (the XSPI of STM32H7R / STM32H7S).
 */
#if defined(OCTOSPI1) || \
    defined(XSPI1)
#define OSPI_LINE_HAS_PERIPH_1                  ( 1u )
#endif
#if defined(OCTOSPI2) || \
    defined(XSPI2)
#define OSPI_LINE_HAS_PERIPH_2                  ( 1u )
#endif
#if defined(OCTOSPIM) || \
    defined(XSPIM)
#define OSPI_LINE_HAS_IO_MANAGER                ( 1u )
#endif
#if defined(XSPI1)
#define OSPI_LINE_XSPI                          ( 1u )
#endif

/** Null pointer definition */
#define OSPI_NULL_PTR                           ( ( void* ) 0u )

/** Number of data lines of the interface (IO0 .. IO7), size of the data pin array of ospi_Config_t */
#define OSPI_DATA_LINE_CNT                      ( 8u )

/** Highest number of dummy cycles of a command (DCYC field) */
#define OSPI_DUMMY_CYCLES_MAX                   ( 31u )

/** Lowest chip select high time between two commands in clock cycles (CSHT = 0) */
#define OSPI_CS_HIGH_TIME_MIN                   ( 1u )

#if defined(OSPI_LINE_XSPI)
/** Highest chip select high time between two commands in clock cycles (CSHT = 63) */
#define OSPI_CS_HIGH_TIME_MAX                   ( 64u )
#else
/** Highest chip select high time between two commands in clock cycles (CSHT = 7, the field has 3 bits) */
#define OSPI_CS_HIGH_TIME_MAX                   ( 8u )
#endif /* OSPI_LINE_XSPI */

/** Highest number of status bytes read by one automatic polling access */
#define OSPI_POLL_BYTES_MAX                     ( 4u )

/** Highest polling interval in clock cycles (PIR register) */
#define OSPI_POLL_INTERVAL_MAX                  ( 0xFFFFu )

/** Highest inactivity timeout of the memory-mapped mode in clock cycles (LPTR register) */
#define OSPI_MAPPED_TIMEOUT_MAX                 ( 0xFFFFu )

/** Transfer error bit mask: the address or the length leaves the memory (transfer error flag) */
#define OSPI_XFER_ERROR_TRANSFER                ( 0x00000001u )

/** Transfer error bit mask: a polling or a memory-mapped timeout elapsed */
#define OSPI_XFER_ERROR_TIMEOUT                 ( 0x00000002u )

/** Transfer error bit mask: the command was refused as invalid by the module */
#define OSPI_XFER_ERROR_INVALID_COMMAND         ( 0x00000004u )

/** Transfer error bit mask: FIFO overrun or underrun of the data movement */
#define OSPI_XFER_ERROR_FIFO                    ( 0x00000008u )

/** Transfer error bit mask: DMA transfer error */
#define OSPI_XFER_ERROR_DMA                     ( 0x00000010u )

/** Unit identification bit offset in an encoded pin value (the instance or the I/O manager port) */
#define OSPI_BIT_MASK_UNIT_BIT_OFFSET          ( 15u )

/** Port identification bit offset in an encoded pin value */
#define OSPI_BIT_MASK_PORT_BIT_OFFSET           ( 10u )

/** Pin identification bit offset in an encoded pin value */
#define OSPI_BIT_MASK_PIN_BIT_OFFSET            ( 5u )

/** Alternate function identification bit offset in an encoded pin value */
#define OSPI_BIT_MASK_AF_BIT_OFFSET             ( 0u )

/** Line (data line number or chip select number) identification bit offset in an encoded pin value */
#define OSPI_BIT_MASK_LINE_BIT_OFFSET           ( 20u )

/** Peripheral identification bit offset in an encoded kernel clock source value */
#define OSPI_CLK_SRC_BIT_MASK_PERIPH_BIT_OFFSET ( 8u )

/** Source identification bit offset in an encoded kernel clock source value */
#define OSPI_CLK_SRC_BIT_MASK_SOURCE_BIT_OFFSET ( 0u )

/** Field mask of the peripheral and of the source identification of an encoded kernel clock source value */
#define OSPI_CLK_SRC_BIT_MASK_FIELD             ( 0xFFu )

/* ========================== EXPORTED MACROS =============================== */

/** Encode a pin without a line (clock, inverted clock, data strobe) into a single bit-mask */
#define OSPI_PIN_ENCODE( UNIT_ID, PORT_ID, PIN_ID, AF_ID ) \
            ( ( (uint32_t)(UNIT_ID) << OSPI_BIT_MASK_UNIT_BIT_OFFSET ) | \
              ( (uint32_t)(PORT_ID)  << OSPI_BIT_MASK_PORT_BIT_OFFSET  ) | \
              ( (uint32_t)(PIN_ID)   << OSPI_BIT_MASK_PIN_BIT_OFFSET   ) | \
              ( (uint32_t)(AF_ID)    << OSPI_BIT_MASK_AF_BIT_OFFSET    )   )

/** Encode a pin with a line (data line IO0 .. IO7, chip select NCS = 0 / NCS2 = 1) into a single bit-mask */
#define OSPI_LINE_PIN_ENCODE( LINE_NO, UNIT_ID, PORT_ID, PIN_ID, AF_ID ) \
            ( ( (uint32_t)(LINE_NO)  << OSPI_BIT_MASK_LINE_BIT_OFFSET  ) | \
              ( (uint32_t)(UNIT_ID) << OSPI_BIT_MASK_UNIT_BIT_OFFSET ) | \
              ( (uint32_t)(PORT_ID)  << OSPI_BIT_MASK_PORT_BIT_OFFSET  ) | \
              ( (uint32_t)(PIN_ID)   << OSPI_BIT_MASK_PIN_BIT_OFFSET   ) | \
              ( (uint32_t)(AF_ID)    << OSPI_BIT_MASK_AF_BIT_OFFSET    )   )

/** Extract the unit (instance or I/O manager port) identification from an encoded pin value */
#define OSPI_BIT_MASK_DECODE_UNIT( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_BIT_MASK_UNIT_BIT_OFFSET ) & 0x1Fu )

/** Extract the port identification from an encoded pin value */
#define OSPI_BIT_MASK_DECODE_PORT( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_BIT_MASK_PORT_BIT_OFFSET ) & 0x1Fu )

/** Extract the pin identification from an encoded pin value */
#define OSPI_BIT_MASK_DECODE_PIN( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_BIT_MASK_PIN_BIT_OFFSET ) & 0x1Fu )

/** Extract the alternate function identification from an encoded pin value */
#define OSPI_BIT_MASK_DECODE_AF( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_BIT_MASK_AF_BIT_OFFSET ) & 0x1Fu )

/** Extract the line (data line or chip select number) from an encoded pin value */
#define OSPI_BIT_MASK_DECODE_LINE( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_BIT_MASK_LINE_BIT_OFFSET ) & 0xFu )

/** Encode a kernel clock source (instance and source identification) into a single value */
#define OSPI_CLK_SRC_ENCODE( PERIPH_ID, SOURCE_ID ) \
            ( ( (uint32_t)(PERIPH_ID) << OSPI_CLK_SRC_BIT_MASK_PERIPH_BIT_OFFSET ) | \
              ( (uint32_t)(SOURCE_ID) << OSPI_CLK_SRC_BIT_MASK_SOURCE_BIT_OFFSET )   )

/** Extract the instance identification from an encoded kernel clock source value */
#define OSPI_CLK_SRC_DECODE_PERIPH( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_CLK_SRC_BIT_MASK_PERIPH_BIT_OFFSET ) & OSPI_CLK_SRC_BIT_MASK_FIELD )

/** Extract the source identification from an encoded kernel clock source value */
#define OSPI_CLK_SRC_DECODE_SOURCE( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> OSPI_CLK_SRC_BIT_MASK_SOURCE_BIT_OFFSET ) & OSPI_CLK_SRC_BIT_MASK_FIELD )

/* ============================== TYPEDEFS ================================== */

/** Major version number of the module */
typedef uint8_t ospi_MajorVersion_t;

/** Minor version number of the module */
typedef uint8_t ospi_MinorVersion_t;

/** Patch version number of the module */
typedef uint8_t ospi_PatchVersion_t;

/** Module version */
typedef struct
{
    ospi_MajorVersion_t Major; /**< Major version number */
    ospi_MinorVersion_t Minor; /**< Minor version number */
    ospi_PatchVersion_t Patch; /**< Patch version number */
}   ospi_ModuleVersion_t;

/** Result of a module request */
typedef enum
{
    OSPI_REQUEST_ERROR = 0u, /**< The request failed (bad parameter, bad state, hardware timeout) */
    OSPI_REQUEST_OK          /**< The request succeeded                                           */
}   ospi_RequestState_t;

/** Generic active / inactive function state of the module */
typedef enum
{
    OSPI_FUNCTION_INACTIVE = 0u, /**< The function is inactive */
    OSPI_FUNCTION_ACTIVE         /**< The function is active   */
}   ospi_FunctionState_t;

/** Generic active / inactive flag state of the module */
typedef enum
{
    OSPI_FLAG_INACTIVE = 0u, /**< The flag is not set */
    OSPI_FLAG_ACTIVE         /**< The flag is set     */
}   ospi_FlagState_t;

/** List of the OCTOSPI / XSPI instances of the device line */
typedef enum
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    OSPI_PERIPH_1 = 0u, /**< OCTOSPI1 / XSPI1 instance                      */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    OSPI_PERIPH_2,      /**< OCTOSPI2 / XSPI2 instance                      */
#endif
    OSPI_PERIPH_CNT     /**< Number of OCTOSPI instances of the device line */
}   ospi_PeriphId_t;

/** List of the ports of the I/O manager OCTOSPIM / XSPIM (every pin of STM32H7 belongs to a port) */
typedef enum
{
#if defined(OSPI_LINE_HAS_IO_MANAGER)
    OSPI_IO_PORT_1 = 0u, /**< Port 1 of the I/O manager              */
    OSPI_IO_PORT_2,      /**< Port 2 of the I/O manager              */
#endif
    OSPI_IO_PORT_CNT     /**< Number of the ports of the I/O manager */
}   ospi_IoPortId_t;

/* ========================= PIN ENUMERATIONS, EARLY ========================= */
/* Ospi_Pins.h uses OSPI_PERIPH_x / OSPI_IO_PORT_x / OSPI_PERIPH_CNT, defined just above, and its
 * items (ospi_ClkPin_t, ospi_NclkPin_t, ospi_NcsPin_t, ospi_DqsPin_t, ospi_DataPin_t) are used by
 * ospi_Config_t below, so it is included here rather than at the end of this file. */
#include "Ospi_Pins.h"                      /* Generated pin enumerations     */

/** Memory type, selects the protocol details of the hardware (MTYP field) */
typedef enum
{
    OSPI_MEMORY_STANDARD = 0u,   /**< Standard memory, the mode for any memory that fits no other item     */
    OSPI_MEMORY_MICRON,          /**< Micron octal memory (D0 / D1 order in DTR, DQS polarity inverted)    */
    OSPI_MEMORY_MACRONIX,        /**< Macronix octal flash (D1 / D0 order in DTR)                          */
    OSPI_MEMORY_MACRONIX_RAM,    /**< Macronix octal RAM (D1 / D0 order, row and column address)           */
    OSPI_MEMORY_APMEMORY,        /**< AP Memory 8-bit memory (the standard mode of the hardware)           */
    OSPI_MEMORY_HYPERBUS_MEMORY, /**< HyperBus memory (HyperFlash, HyperRAM memory space)                  */
    OSPI_MEMORY_HYPERBUS_RAM,    /**< HyperBus register space (non-cacheable window or indirect mode only) */
    OSPI_MEMORY_CNT              /**< Number of memory type items                                          */
}   ospi_MemoryType_t;

/** Number of lines of a phase of a command (the modes of the IMODE, ADMODE, ABMODE and DMODE fields) */
typedef enum
{
    OSPI_LINES_NONE = 0u, /**< The phase is not used  */
    OSPI_LINES_1,         /**< One line               */
    OSPI_LINES_2,         /**< Two lines              */
    OSPI_LINES_4,         /**< Four lines             */
    OSPI_LINES_8,         /**< Eight lines            */
    OSPI_LINES_CNT        /**< Number of line items   */
}   ospi_Lines_t;

/** Size of the instruction, the address and the alternate bytes (the ISIZE, ADSIZE and ABSIZE fields) */
typedef enum
{
    OSPI_SIZE_8_BIT = 0u, /**< 8 bits           */
    OSPI_SIZE_16_BIT,     /**< 16 bits          */
    OSPI_SIZE_24_BIT,     /**< 24 bits          */
    OSPI_SIZE_32_BIT,     /**< 32 bits          */
    OSPI_SIZE_CNT         /**< Number of sizes  */
}   ospi_Size_t;

/** Level of the clock between the commands (the clock mode 0 / 3) */
typedef enum
{
    OSPI_CLOCK_MODE_IDLE_LOW = 0u, /**< The clock stays low while the chip select is released (mode 0)  */
    OSPI_CLOCK_MODE_IDLE_HIGH,     /**< The clock stays high while the chip select is released (mode 3) */
    OSPI_CLOCK_MODE_CNT            /**< Number of clock mode items                                      */
}   ospi_ClockMode_t;

/** Transfer mode of the data movement of a request */
typedef enum
{
    OSPI_XFER_MODE_POLL = 0u, /**< Served by Ospi_Task, no DMA, no interrupt data path */
    OSPI_XFER_MODE_ISR,       /**< Served by the peripheral interrupt, no DMA          */
    OSPI_XFER_MODE_DMA,       /**< Served by a DMA channel (HPDMA1 of STM32H7R / H7S)  */
    OSPI_XFER_MODE_CNT        /**< Number of transfer mode items                       */
}   ospi_XferMode_t;

#if defined(OSPI_LINE_XSPI)
/** Identification of the kernel clock source of the instance (RCC_CCIPR1.XSPI1SEL / XSPI2SEL of RM0477) */
typedef enum
{
    OSPI_CLK_SRC_ID_HCLK = 0u, /**< AHB clock (HCLK5)                                   */
    OSPI_CLK_SRC_ID_PLL2S,     /**< PLL2 output S                                       */
    OSPI_CLK_SRC_ID_PLL2T,     /**< PLL2 output T                                       */
    OSPI_CLK_SRC_ID_CNT        /**< Number of kernel clock source identifications       */
}   ospi_ClkSrcId_t;

/** List of the kernel clock sources of the XSPI instances, one item per instance and source */
typedef enum
{
    OSPI_CLK_SRC_OSPI1_HCLK  = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_HCLK  ), /**< XSPI1: HCLK5   */
    OSPI_CLK_SRC_OSPI1_PLL2S = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_PLL2S ), /**< XSPI1: PLL2S   */
    OSPI_CLK_SRC_OSPI1_PLL2T = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_PLL2T ), /**< XSPI1: PLL2T   */
    OSPI_CLK_SRC_OSPI2_HCLK  = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_HCLK  ), /**< XSPI2: HCLK5   */
    OSPI_CLK_SRC_OSPI2_PLL2S = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_PLL2S ), /**< XSPI2: PLL2S   */
    OSPI_CLK_SRC_OSPI2_PLL2T = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_PLL2T ), /**< XSPI2: PLL2T   */
    OSPI_CLK_SRC_UNUSED      = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_CNT, OSPI_CLK_SRC_ID_CNT   )  /**< No clock source */
}   ospi_ClkSrc_t;
#else
/** Identification of the kernel clock source of the instance (RCC_D1CCIPR / CDCCIPR.OCTOSPISEL) */
typedef enum
{
    OSPI_CLK_SRC_ID_HCLK = 0u, /**< AHB clock (HCLK)                                    */
    OSPI_CLK_SRC_ID_PLL1Q,     /**< PLL1 output Q                                       */
    OSPI_CLK_SRC_ID_PLL2R,     /**< PLL2 output R                                       */
    OSPI_CLK_SRC_ID_PER,       /**< Peripheral clock (HSI, CSI or HSE of the PER mux)   */
    OSPI_CLK_SRC_ID_CNT        /**< Number of kernel clock source identifications       */
}   ospi_ClkSrcId_t;

/** List of the kernel clock sources of the OCTOSPI instances, one item per instance and source (one mux for both) */
typedef enum
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    OSPI_CLK_SRC_OSPI1_HCLK  = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_HCLK  ), /**< OCTOSPI1: HCLK  */
    OSPI_CLK_SRC_OSPI1_PLL1Q = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_PLL1Q ), /**< OCTOSPI1: PLL1Q */
    OSPI_CLK_SRC_OSPI1_PLL2R = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_PLL2R ), /**< OCTOSPI1: PLL2R */
    OSPI_CLK_SRC_OSPI1_PER   = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_1  , OSPI_CLK_SRC_ID_PER   ), /**< OCTOSPI1: PER   */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    OSPI_CLK_SRC_OSPI2_HCLK  = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_HCLK  ), /**< OCTOSPI2: HCLK  */
    OSPI_CLK_SRC_OSPI2_PLL1Q = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_PLL1Q ), /**< OCTOSPI2: PLL1Q */
    OSPI_CLK_SRC_OSPI2_PLL2R = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_PLL2R ), /**< OCTOSPI2: PLL2R */
    OSPI_CLK_SRC_OSPI2_PER   = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_2  , OSPI_CLK_SRC_ID_PER   ), /**< OCTOSPI2: PER   */
#endif
    OSPI_CLK_SRC_UNUSED      = OSPI_CLK_SRC_ENCODE( OSPI_PERIPH_CNT, OSPI_CLK_SRC_ID_CNT   )  /**< No clock source */
}   ospi_ClkSrc_t;
#endif /* OSPI_LINE_XSPI */

/** Chip select output of the instance (the instances with a second chip select output) */
typedef enum
{
    OSPI_CHIP_SELECT_1 = 0u, /**< Chip select output NCS1 (the only one on the devices without NCS2) */
    OSPI_CHIP_SELECT_2,      /**< Chip select output NCS2                                           */
    OSPI_CHIP_SELECT_CNT     /**< Number of chip select items                                       */
}   ospi_ChipSelect_t;

/** Match mode of the automatic status polling */
typedef enum
{
    OSPI_MATCH_AND = 0u, /**< Match when every unmasked bit equals the match value */
    OSPI_MATCH_OR,       /**< Match when any unmasked bit equals the match value   */
    OSPI_MATCH_CNT       /**< Number of match mode items                           */
}   ospi_MatchMode_t;

/** Behaviour of the automatic status polling after a match */
typedef enum
{
    OSPI_POLL_STOP_ON_MATCH = 0u, /**< The polling stops at the first match (the automatic stop) */
    OSPI_POLL_STOP_NEVER,         /**< The polling continues until Ospi_Set_Abort                */
    OSPI_POLL_STOP_CNT            /**< Number of polling stop items                              */
}   ospi_PollStop_t;

/** Result of the automatic status polling, reported by the poll callback */
typedef enum
{
    OSPI_POLL_MATCH = 0u, /**< The status matched the mask and the match value */
    OSPI_POLL_TIMEOUT,    /**< The timeout of the request elapsed first        */
    OSPI_POLL_RESULT_CNT  /**< Number of polling result items                  */
}   ospi_PollResult_t;

/** State of the interface */
typedef enum
{
    OSPI_STATE_IDLE = 0u,     /**< No command is running                                         */
    OSPI_STATE_BUSY,          /**< A command (indirect mode) is running                          */
    OSPI_STATE_POLLING,       /**< The automatic status polling is running                       */
    OSPI_STATE_MEMORY_MAPPED, /**< The memory-mapped mode is active                              */
    OSPI_STATE_ERROR,         /**< The last command ended with an error (see Ospi_Get_XferError) */
    OSPI_STATE_CNT            /**< Number of state items                                         */
}   ospi_State_t;

/** Latency mode of the HyperBus memories (the latency mode of the HLCR register) */
typedef enum
{
    OSPI_HYPERBUS_LATENCY_VARIABLE = 0u, /**< Variable initial latency (the only mode of the HyperFlash) */
    OSPI_HYPERBUS_LATENCY_FIXED,         /**< Fixed latency                                              */
    OSPI_HYPERBUS_LATENCY_CNT            /**< Number of HyperBus latency items                           */
}   ospi_HyperbusLatency_t;

/** Mode of the I/O manager OCTOSPIM / XSPIM (instance 1 / 2 = OCTOSPI1 / 2 or XSPI1 / 2) */
typedef enum
{
    OSPI_IO_MANAGER_DIRECT = 0u,       /**< Instance 1 drives port 1 and instance 2 drives port 2   */
    OSPI_IO_MANAGER_SWAPPED,           /**< Instance 1 drives port 2 and instance 2 drives port 1   */
    OSPI_IO_MANAGER_MULTIPLEXED_PORT1, /**< Both instances share port 1 with arbitration            */
    OSPI_IO_MANAGER_MULTIPLEXED_PORT2, /**< Both instances share port 2 with arbitration            */
    OSPI_IO_MANAGER_CNT                /**< Number of I/O manager mode items                        */
}   ospi_IoManagerMode_t;

/** Result of one tuning test of the sampling, returned by the test callback of the application */
typedef enum
{
    OSPI_TEST_FAIL = 0u, /**< The tested sampling phase does not read the memory correctly */
    OSPI_TEST_PASS,      /**< The tested sampling phase reads the memory correctly         */
    OSPI_TEST_RESULT_CNT /**< Number of test result items                                  */
}   ospi_TestResult_t;

/**
 * \brief List of the DMA peripherals of the Gpdma module. STM32H7R / STM32H7S: the XSPI1 / XSPI2 requests exist on
 *        HPDMA1 only (OSPI_DMA_PERIPH_2), GPDMA1 is rejected. STM32H72x / H73x / H7A3 / H7B0 / H7B3: the OCTOSPI has
 *        MDMA requests only, the DMA mode is rejected.
 */
typedef enum
{
    OSPI_DMA_PERIPH_1 = GPDMA_PERIPH_1, /**< GPDMA1 (no OCTOSPI / XSPI request on STM32H7)    */
#if defined(HPDMA1)
    OSPI_DMA_PERIPH_2 = GPDMA_PERIPH_2, /**< HPDMA1, the DMA of the XSPI requests             */
#endif
    OSPI_DMA_PERIPH_CNT                 /**< Number of DMA peripherals                       */
}   ospi_DmaPeriphId_t;

/** List of the DMA channels usable by the module (the linear channels of the GPDMA) */
typedef enum
{
    OSPI_DMA_CHANNEL_0 = GPDMA_CHANNEL_0, /**< DMA channel 0 */
    OSPI_DMA_CHANNEL_1 = GPDMA_CHANNEL_1, /**< DMA channel 1 */
    OSPI_DMA_CHANNEL_2 = GPDMA_CHANNEL_2, /**< DMA channel 2 */
    OSPI_DMA_CHANNEL_3 = GPDMA_CHANNEL_3, /**< DMA channel 3 */
    OSPI_DMA_CHANNEL_4 = GPDMA_CHANNEL_4, /**< DMA channel 4 */
    OSPI_DMA_CHANNEL_5 = GPDMA_CHANNEL_5, /**< DMA channel 5 */
    OSPI_DMA_CHANNEL_6 = GPDMA_CHANNEL_6, /**< DMA channel 6 */
    OSPI_DMA_CHANNEL_7 = GPDMA_CHANNEL_7, /**< DMA channel 7 */
    OSPI_DMA_CHANNEL_CNT                  /**< Number of DMA channels */
}   ospi_DmaChannelId_t;

/** List of the DMA channel priorities */
typedef enum
{
    OSPI_DMA_PRIORITY_LOW      = GPDMA_PRIORITY_LOW     , /**< Priority level: low       */
    OSPI_DMA_PRIORITY_MEDIUM   = GPDMA_PRIORITY_MEDIUM  , /**< Priority level: medium    */
    OSPI_DMA_PRIORITY_HIGH     = GPDMA_PRIORITY_HIGH    , /**< Priority level: high      */
    OSPI_DMA_PRIORITY_VERYHIGH = GPDMA_PRIORITY_VERYHIGH, /**< Priority level: very high */
    OSPI_DMA_PRIORITY_CNT                                 /**< Number of DMA priorities  */
}   ospi_DmaPriority_t;

/** Transfer error bit mask type (OSPI_XFER_ERROR_* bits) */
typedef uint32_t ospi_XferError_t;

/** Clock frequency type (Hz) */
typedef uint32_t ospi_Frequency_Hz_t;

/** Address type of the memory (byte address inside the memory or the base address of the memory-mapped window) */
typedef uint32_t ospi_Address_t;

/** Size type of the memory and of the boundaries (byte count) */
typedef uint32_t ospi_MemorySize_t;

/** Length type of the data phase (byte count) */
typedef uint32_t ospi_DataLength_t;

/** Raw data buffer element type */
typedef uint8_t ospi_Data_t;

/** Instruction of a command (up to 32 bits) */
typedef uint32_t ospi_Instruction_t;

/** Alternate bytes of a command (up to 32 bits) */
typedef uint32_t ospi_AlternateBytes_t;

/** Number of dummy cycles of a command (0 .. OSPI_DUMMY_CYCLES_MAX) */
typedef uint8_t ospi_DummyCycles_t;

/** Chip select high time between two commands in clock cycles (OSPI_CS_HIGH_TIME_MIN .. OSPI_CS_HIGH_TIME_MAX) */
typedef uint8_t ospi_CsHighTime_t;

/** Cycle count type (clock cycles of the memory clock or calls of Ospi_Task, see the member) */
typedef uint32_t ospi_Cycles_t;

/** Raw status value or mask of the automatic polling (up to OSPI_POLL_BYTES_MAX status bytes) */
typedef uint32_t ospi_PollValue_t;

/** Sampling phase of the delay block */
typedef uint8_t ospi_Phase_t;

/** Interrupt priority type of the instance (forwarded to Nvic) */
typedef nvic_IrqPrio_t ospi_IrqPrio_t;

/** Callback reporting the end of a request (command, read, write) without an error */
typedef void ( *ospi_XferCompleteCallback_t )( ospi_PeriphId_t periphId );

/** Callback reporting the end of the automatic status polling (match or timeout) */
typedef void ( *ospi_PollCallback_t )( ospi_PeriphId_t periphId, ospi_PollResult_t pollResult );

/** Callback reporting an error of a request (bit mask, see OSPI_XFER_ERROR_*), the interface is idle again */
typedef void ( *ospi_ErrorCallback_t )( ospi_PeriphId_t periphId, ospi_XferError_t xferError );

/**
 * Callback of the application for the tuning of the sampling: reads the memory at the sampling phase that
 * is set at the moment of the call and tells whether the data are correct (see Ospi_Set_Tuning).
 */
typedef ospi_TestResult_t ( *ospi_TuningTestCallback_t )( ospi_PeriphId_t periphId );

/** Command of the memory, described exactly as the datasheet of the memory does (the phases of a command) */
typedef struct
{
    ospi_Instruction_t     Instruction;        /**< Instruction value                                           */
    ospi_Lines_t           InstructionMode;    /**< Lines of the instruction phase (none: no instruction)       */
    ospi_Size_t            InstructionSize;    /**< Size of the instruction                                     */
    ospi_FunctionState_t   InstructionDtr;     /**< Double transfer rate of the instruction phase               */
    ospi_Address_t         Address;            /**< Address value (not used in memory-mapped mode)              */
    ospi_Lines_t           AddressMode;        /**< Lines of the address phase (none: no address)               */
    ospi_Size_t            AddressSize;        /**< Size of the address                                         */
    ospi_FunctionState_t   AddressDtr;         /**< Double transfer rate of the address phase                   */
    ospi_AlternateBytes_t  AlternateBytes;     /**< Alternate bytes value (the mode bits of the quad read)      */
    ospi_Lines_t           AlternateBytesMode; /**< Lines of the alternate bytes phase (none: no alternate)     */
    ospi_Size_t            AlternateBytesSize; /**< Size of the alternate bytes                                 */
    ospi_FunctionState_t   AlternateBytesDtr;  /**< Double transfer rate of the alternate bytes phase           */
    ospi_DummyCycles_t     DummyCycles;        /**< Dummy cycles before the data                                */
    ospi_Lines_t           DataMode;           /**< Lines of the data phase (none: no data)                     */
    ospi_DataLength_t      DataLength;         /**< Number of data bytes (not used in memory-mapped mode)       */
    ospi_FunctionState_t   DataDtr;            /**< Double transfer rate of the data phase                      */
    ospi_FunctionState_t   DataStrobe;         /**< Data strobe (DQS) of the data phase                         */
    ospi_FunctionState_t   SendInstrOnce;      /**< Send the instruction only once (not offered, must be inactive) */
    ospi_HyperbusLatency_t HyperbusLatency;    /**< Latency mode of the HyperBus memories                       */
}   ospi_Command_t;

/** Request of the automatic status polling (the status is read by the command given with the request) */
typedef struct
{
    ospi_PollValue_t Match;         /**< Value compared with the masked status                                     */
    ospi_PollValue_t Mask;          /**< Mask of the status bits that are compared                                 */
    ospi_MatchMode_t MatchMode;     /**< AND / OR match of the unmasked bits                                       */
    ospi_Cycles_t    Interval;      /**< Interval between two status reads in clock cycles (1 .. 65535)            */
    ospi_PollStop_t  AutoStop;      /**< Stop at the first match or continue until Ospi_Set_Abort                  */
    ospi_Cycles_t    TimeoutCycles; /**< Calls of Ospi_Task after which the polling reports the timeout (0: none)  */
}   ospi_PollConfig_t;

/** Request of the memory-mapped mode */
typedef struct
{
    ospi_Command_t       ReadCommand;   /**< Read command, the address phase is given by the accesses of the CPU    */
    ospi_Command_t       WriteCommand;  /**< Write command, used when WriteAccess is active                         */
    ospi_FunctionState_t WriteAccess;   /**< The memory is written in the memory-mapped mode (PSRAM, HyperRAM)      */
    ospi_Cycles_t        TimeoutCycles; /**< Inactivity timeout in memory clock cycles (0: the chip select stays)   */
}   ospi_MappedConfig_t;

/** Description of the memory and of the bus (the memory configuration of an instance) */
typedef struct
{
    ospi_MemoryType_t      Type;                  /**< Memory type                                                  */
    ospi_MemorySize_t      SizeBytes;             /**< Size of the memory in bytes (power of two)                   */
    ospi_Frequency_Hz_t    ClkFreq;               /**< Memory clock in Hz                                           */
    ospi_ClockMode_t       ClockMode;             /**< Clock level between the commands                             */
    ospi_FunctionState_t   FreeRunningClk;        /**< Free running clock (for the calibration of the delay only)   */
    ospi_FunctionState_t   SamplingShift;         /**< Sample the data half a clock cycle later (SDR only)          */
    ospi_FunctionState_t   HoldDelay;             /**< Delay the data output by a quarter of a clock cycle          */
    ospi_CsHighTime_t      CsHighTime;            /**< Chip select high time between the commands in clock cycles   */
    ospi_MemorySize_t      MaxTransferBytes;      /**< Chip select boundary in bytes (power of two, 0: none)        */
    ospi_Cycles_t          RefreshCycles;         /**< Maximum chip select low time in clock cycles (0: none)       */
    ospi_FunctionState_t   DualQuad;              /**< Two quad memories in parallel as one octal memory            */
    ospi_Cycles_t          HyperAccessCycles;     /**< HyperBus access time in clock cycles                         */
    ospi_Cycles_t          HyperRecoveryCycles;   /**< HyperBus read-write recovery time in clock cycles            */
    ospi_FunctionState_t   HyperWriteZeroLatency; /**< HyperBus writes without latency                              */
}   ospi_MemoryConfig_t;

/** Tuning of the sampling with the delay block (the Dlyb module) */
typedef struct
{
    ospi_TuningTestCallback_t TestCallback;   /**< Test of the application at one phase (null: no tuning possible) */
    ospi_Phase_t              FirstPhase;     /**< First phase to try                                               */
    ospi_Phase_t              LastPhase;      /**< Last phase to try                                                */
    ospi_Phase_t              MinWindowWidth; /**< Narrowest window of passing phases that is accepted              */
}   ospi_TuningConfig_t;

/** Configuration of the I/O manager OCTOSPIM / XSPIM, see Ospi_InitIoManager */
typedef struct
{
    ospi_IoManagerMode_t Mode;          /**< Routing of the instances to the ports                                  */
    ospi_Cycles_t        Req2AckCycles; /**< Clock cycles between two bus units in the multiplexed modes (1 .. 256)*/
}   ospi_IoManagerConfig_t;

/** Configuration structure of one OCTOSPI instance, see Ospi_Init / Ospi_Get_DefaultConfig */
typedef struct
{
    ospi_PeriphId_t             PeriphId;                       /**< Instance to configure                        */
    ospi_ClkSrc_t               ClkSrc;                         /**< Kernel clock source of the instance          */
    ospi_XferMode_t             XferMode;                       /**< Data movement serving mode                   */
    ospi_ChipSelect_t           ChipSelect;                     /**< Chip select output of the memory             */
    ospi_MemoryConfig_t         Memory;                         /**< Description of the memory and of the clock   */
    ospi_DmaPeriphId_t          DmaPeriphId;                    /**< DMA peripheral of the DMA mode               */
    ospi_DmaChannelId_t         DmaChannelId;                   /**< DMA channel of the DMA mode                  */
    ospi_DmaPriority_t          DmaPriority;                    /**< DMA channel priority of the DMA mode         */
    ospi_IrqPrio_t              IrqPriority;                    /**< NVIC priority of the instance interrupt      */
    ospi_ClkPin_t               ClkPin;                         /**< Clock pin                                    */
    ospi_NclkPin_t              NclkPin;                        /**< Inverted clock pin, only 1.8 V HyperBus      */
    ospi_NcsPin_t               NcsPin;                         /**< Chip select pin                              */
    ospi_DqsPin_t               DqsPin;                         /**< Data strobe pin, optional                    */
    ospi_DataPin_t              DataPin[ OSPI_DATA_LINE_CNT ];  /**< IO0 .. IO7 pins, unused above the lines used */
    ospi_TuningConfig_t         Tuning;                         /**< Tuning of the sampling, optional             */
    ospi_XferCompleteCallback_t XferCompleteCallback;           /**< End of a request, optional                   */
    ospi_PollCallback_t         PollCallback;                   /**< End of the automatic polling, optional       */
    ospi_ErrorCallback_t        ErrorCallback;                  /**< Error of a request, optional                 */
}   ospi_Config_t;

#endif /* OSPI_OSPI_TYPES_H */
