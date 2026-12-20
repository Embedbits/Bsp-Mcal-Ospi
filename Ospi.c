/**
 * \author Mr.Nobody
 * \file Ospi.c
 * \ingroup Ospi
 * \brief Ospi module source file (STM32H7 OCTOSPI, STM32H7R / STM32H7S XSPI)
 *
 * The module owns the OCTOSPI / XSPI instances of the device line. The configuration of the memory and of the
 * clock and the commands of the indirect mode with the data movement in the POLL, ISR and DMA mode are served
 * here. The registers are accessed through the Reg component (Ospi_Reg.c), the clocks, the interrupts, the
 * pins and the DMA through the API of the Rcc, Nvic, Gpio and Gpdma modules.
 *
 * STM32H7 variants (the logic of the STM32H5 module is kept):
 * - STM32H723 / H725 / H730 / H733 / H735, STM32H7A3 / H7B0 / H7B3: OCTOSPI1 / OCTOSPI2 (RM0468 / RM0455), every pin
 *   over the I/O manager OCTOSPIM (port configuration registers, see Ospi_InitIoManager), the delay blocks
 *   DLYB_OCTOSPI1 / 2 for the tuning, one kernel clock mux for both instances (OCTOSPISEL), no chip select NCS2, the
 *   dual-quad bit DQM, CSHT of 3 bits; the OCTOSPI has MDMA requests only: the DMA mode is refused.
 * - STM32H7R3 / H7R7 / H7S3 / H7S7: XSPI1 / XSPI2 (RM0477 chapter 24, the IP of STM32H5) with the XSPIM, the requests
 *   on HPDMA1 only, the calibration of the high-speed interface instead of the delay block (Ospi_Set_Tuning starts
 *   a recalibration), the kernel clocks HCLK5 / PLL2S / PLL2T; the 16-bit memories of XSPI1 are not offered.
 * - STM32H742 .. H757 have no OCTOSPI (QUADSPI): every function returns OSPI_REQUEST_ERROR.
 *
 * Device errata (ES0491 section 2.8 for STM32H72x / H73x, ES0478 section 2.6 for STM32H7A3 / H7B0 / H7B3, ES0596
 * section 2.4 / 2.5 for STM32H7R / STM32H7S). Handled by the module:
 * - "Memory-mapped write error response when DQS output is disabled" (all three): DQSE is always set in the write
 *   frame of the memory-mapped mode (OspiPriv_StartMapped).
 * - "Deadlock or write-data corruption after spurious write to a misaligned address" (ES0491, ES0596): an indirect
 *   octal DTR write without the data mask needs an even address and length.
 * - "Transactions are limited to 8 Mbytes in OctaRAM memories" (ES0491, ES0596): a Macronix RAM above 8 Mbytes is
 *   refused.
 * - "In automatic status-polling and multiplexed modes, the controller does not request the port if less than two
 *   bytes are sent per cycle when XSPI_DLR is cleared" (ES0596): a one-byte status is polled with two bytes.
 * - "Hybrid wrap registers not functional", "Hybrid wrap data transfer corruption upon an internal event" (ES0491,
 *   ES0478), "Memory wrap instruction not enabled when DQS is disabled", "Read data corruption when a wrap transaction
 *   is followed by a linear read to the same MSB address" (ES0491, ES0596), "Read-modify-write operation does not
 *   clear the MSEL bit" (ES0596): avoided, the wrap registers and MSEL are never written.
 * - "Byte possibly dropped during an SDR read in clock mode 3 ..." (ES0491, ES0478), "Received data corrupted after
 *   arbitration ownership toggles when using clock mode 3 ..." (ES0491): clock mode 3 is refused on the OCTOSPI.
 * - "Single-, dual- and quad-SPI modes not functional with DQS input enabled" (ES0491, ES0478), "OCTOSPI DDR mode not
 *   supported with DQS disabled", "Indirect read and automatic status-polling transfers without address phase not
 *   starting" (ES0478): the commands are refused (OspiPriv_CheckCommandErrata).
 * - "Spurious interrupt in AND-match polling mode with full data masking" (ES0491, ES0478): the AND match with the
 *   mask 0 is refused; "Automatic status-polling mode cannot be used with HyperFlash memories" (ES0491): the polling
 *   is refused for the HyperBus memories.
 * - "At least six cycles memory latency must be set when DQS is used for HyperBus memories" (ES0491): the HyperBus
 *   access time starts at six cycles.
 * - "DTR octal-SPI indirect read data corrupted if last two bytes are read at a specific condition" (ES0478): avoided,
 *   the CPU reads the FIFO byte by byte (the workaround of the erratum), there is no DMA mode on the OCTOSPI.
 * Left to the application (documented in the README): "Odd address alignment and odd byte number not supported at
 * specific conditions", "Data not sampled correctly on reads without DQS and with less than two cycles before the
 * data phase", "Additional bytes read in indirect mode with DQS input enabled when data length is too short",
 * "Deadlock can occur under certain conditions" (multiplexed mode), "Period defined in MAXTRAN bitfield not respected
 * in specific condition", "XSPI deadlock or RAM content corrupted on CSBOUND split during prefetch, when DQS is
 * disabled" (16-bit / dual-octal DTR), "CALMAX bit not set when the PHY reaches the DLL maximum value" (not read),
 * "Variable latency is not supported when a refresh collision occurs during a write access to some OctaRAM
 * memories", "Certain quad memories may be reset during arbitration while in single-SPI mode" (XSPIM) and the
 * documentation erratum of the IO states during the dummy cycles of a write.
 *
 */

/* ============================= INCLUDES =================================== */
#include "Ospi.h"                           /* Own private declarations       */
#include "Ospi_Reg.h"                       /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */
#include "Rcc_Port.h"                       /* RCC Port module definitions    */
#include "Nvic_Port.h"                      /* NVIC Port module definitions   */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
#include "Gpdma_Port.h"                     /* GPDMA Port module definitions  */
#include "Dlyb_Port.h"                      /* DLYB Port module definitions   */

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Major version of the module */
#define OSPI_VERSION_MAJOR                  ( 1u )

/** Minor version of the module */
#define OSPI_VERSION_MINOR                  ( 0u )

/** Patch version of the module */
#define OSPI_VERSION_PATCH                  ( 0u )

#if defined(OSPI_LINE_HAS_PERIPH_1)

#if defined(STM32H7A3xx)  || \
    defined(STM32H7A3xxQ) || \
    defined(STM32H7B0xx)  || \
    defined(STM32H7B0xxQ) || \
    defined(STM32H7B3xx)  || \
    defined(STM32H7B3xxQ)
/** The OCTOSPI errata of ES0478 (STM32H7A3 / H7B0 / H7B3) apply */
#define OSPI_LINE_ERRATA_ES0478             ( 1u )
#elif !defined(OSPI_LINE_XSPI)
/** The OCTOSPI errata of ES0491 (STM32H723 / H725 / H730 / H733 / H735) apply */
#define OSPI_LINE_ERRATA_ES0491             ( 1u )
#else
/* STM32H7R / STM32H7S: the XSPI errata of ES0596 */
#endif

/** Functional mode of the interface: indirect write (FMODE field) */
#define OSPI_FMODE_INDIRECT_WRITE           ( 0u )

/** Functional mode of the interface: indirect read (FMODE field) */
#define OSPI_FMODE_INDIRECT_READ            ( 1u )

/** Functional mode of the interface: automatic status polling (FMODE field) */
#define OSPI_FMODE_POLL                     ( 2u )

/** Functional mode of the interface: memory-mapped (FMODE field) */
#define OSPI_FMODE_MAPPED                   ( 3u )

/** Highest value of the HyperBus access and recovery time fields (8 bits) */
#define OSPI_HYPER_CYCLES_MAX               ( 255u )

#if defined(OSPI_LINE_ERRATA_ES0491)
/** Lowest HyperBus access time in clock cycles (ES0491 "At least six cycles memory latency must be set when DQS is
 *  used for HyperBus memories": a lower TACC deadlocks the read operations, HyperBus memories always use the DQS) */
#define OSPI_HYPER_ACCESS_CYCLES_MIN        ( 6u )
#else
/** Lowest HyperBus access time in clock cycles */
#define OSPI_HYPER_ACCESS_CYCLES_MIN        ( 1u )
#endif /* OSPI_LINE_ERRATA_ES0491 */

/** Count of the bits of a byte */
#define OSPI_BITS_PER_BYTE                  ( 8u )

/** Memory type register value: Micron (MTYP field) */
#define OSPI_MTYP_MICRON                    ( 0u )

/** Memory type register value: Macronix (MTYP field) */
#define OSPI_MTYP_MACRONIX                  ( 1u )

/** Memory type register value: standard (MTYP field) */
#define OSPI_MTYP_STANDARD                  ( 2u )

/** Memory type register value: Macronix RAM (MTYP field) */
#define OSPI_MTYP_MACRONIX_RAM              ( 3u )

/** Memory type register value: HyperBus memory space (MTYP field) */
#define OSPI_MTYP_HYPERBUS_MEMORY           ( 4u )

/** Memory type register value: HyperBus register space (MTYP field) */
#define OSPI_MTYP_HYPERBUS_REGISTER         ( 5u )

/** Lowest size of the memory in bytes (DEVSIZE = 0) */
#define OSPI_MEMORY_SIZE_MIN                ( 2u )

/** Highest size of the memory in bytes the 32-bit size type holds (DEVSIZE = 30) */
#define OSPI_MEMORY_SIZE_MAX                ( 0x80000000u )

/** Size of the memory space an indirect write can address in bytes (256 Mbytes, device errata bug AB#2099) */
#define OSPI_INDIRECT_WRITE_SPACE_BYTES     ( 0x10000000u )

/** Value of the data length register for two bytes (device errata bug AB#2104) */
#define OSPI_POLL_DLR_TWO_BYTES             ( 1u )

/** Highest size of a Macronix OctaRAM the controller can address in bytes (8 Mbytes, device errata bug AB#2103) */
#define OSPI_OCTARAM_SIZE_MAX               ( 0x800000u )

/** Highest divisor of the kernel clock (PRESCALER = 255 divides by 256) */
#define OSPI_CLK_DIVISOR_MAX                ( 256u )

/** Lowest exponent of the chip select boundary (the boundary of 2^3 bytes is the lowest recommended one) */
#define OSPI_CSBOUND_EXPONENT_MIN           ( 3u )

/** Highest exponent of the chip select boundary (CSBOUND field, 5 bits) */
#define OSPI_CSBOUND_EXPONENT_MAX           ( 31u )

/** FIFO threshold register value for the byte access (the threshold of one byte) */
#define OSPI_FTHRES_BYTE                    ( 0u )

/** FIFO threshold register value for the word access (the threshold of four bytes) */
#define OSPI_FTHRES_WORD                    ( 3u )

/** Count of the bytes of one word access of the DMA */
#define OSPI_WORD_BYTES                     ( 4u )

/** Count of the data pins of a quad interface (IO0 .. IO3) */
#define OSPI_QUAD_DATA_LINE_CNT             ( 4u )

/** Count of the data pins of a dual interface (IO0 .. IO1), the lowest count of the data pins */
#define OSPI_DUAL_DATA_LINE_CNT             ( 2u )

/** Highest data length of a request in bytes (the DL field holds the length minus one) */
#define OSPI_DATA_LENGTH_MAX                ( 0xFFFFFFFEu )

/** Value of a mask that selects every bit of a register */
#define OSPI_REG_MASK_ALL                   ( 0xFFFFFFFFu )

/** Size of the memory of the default configuration in bytes (1 MiB) */
#define OSPI_DEFAULT_MEMORY_SIZE_BYTES      ( 0x100000u )

/** Memory clock of the default configuration in Hz */
#define OSPI_DEFAULT_CLK_FREQ_HZ            ( 25000000u )

/** Lowest arbitration time of the multiplexed modes of the I/O manager in clock cycles (REQ2ACK_TIME = 0) */
#define OSPI_REQ2ACK_CYCLES_MIN             ( 1u )

/** Highest arbitration time of the multiplexed modes of the I/O manager in clock cycles (REQ2ACK_TIME = 255) */
#define OSPI_REQ2ACK_CYCLES_MAX             ( 256u )

#if defined(OSPI_LINE_XSPI)
/** Rcc identification of the clock of the I/O manager XSPIM */
#define OSPI_RCC_IO_MANAGER                 ( RCC_PERIPH_XSPIM )

/** Bits of XSPIM_CR written by Ospi_InitIoManager (the routing is the MODE bit) */
#define OSPI_IOM_CR_MASK                    ( OCTOSPIM_CR_MUXEN | OCTOSPIM_CR_MODE | OCTOSPIM_CR_REQ2ACK_TIME )
#else
/** Rcc identification of the clock of the I/O manager OCTOSPIM */
#define OSPI_RCC_IO_MANAGER                 ( RCC_PERIPH_IOMNGR )

/** Bits of OCTOSPIM_CR written by Ospi_InitIoManager (the routing is in OCTOSPIM_PCR1 / PCR2) */
#define OSPI_IOM_CR_MASK                    ( OCTOSPIM_CR_MUXEN | OCTOSPIM_CR_REQ2ACK_TIME )

/** Source of the data lines of an OCTOSPIM port (IOLSRC / IOHSRC fields): IO[3:0] / IO[7:4] of OCTOSPI1 / OCTOSPI2 */
#define OSPI_PCR_IO_SRC_OSPI1_LOW           ( 0u )
#define OSPI_PCR_IO_SRC_OSPI1_HIGH          ( 1u )
#define OSPI_PCR_IO_SRC_OSPI2_LOW           ( 2u )
#define OSPI_PCR_IO_SRC_OSPI2_HIGH          ( 3u )

/** OCTOSPIM_PCRn value of a port that carries the clock, DQS and data signals of OCTOSPI1 (without the chip select) */
#define OSPI_PCR_SIGNALS_OSPI1              ( OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_DQSEN | OCTOSPIM_PCR_IOLEN | \
                                              OCTOSPIM_PCR_IOHEN | \
                                              ( OSPI_PCR_IO_SRC_OSPI1_LOW  << OCTOSPIM_PCR_IOLSRC_Pos ) | \
                                              ( OSPI_PCR_IO_SRC_OSPI1_HIGH << OCTOSPIM_PCR_IOHSRC_Pos )   )

/** OCTOSPIM_PCRn value of a port that carries the clock, DQS and data signals of OCTOSPI2 (without the chip select) */
#define OSPI_PCR_SIGNALS_OSPI2              ( OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_CLKSRC | OCTOSPIM_PCR_DQSEN | \
                                              OCTOSPIM_PCR_DQSSRC | OCTOSPIM_PCR_IOLEN | OCTOSPIM_PCR_IOHEN | \
                                              ( OSPI_PCR_IO_SRC_OSPI2_LOW  << OCTOSPIM_PCR_IOLSRC_Pos ) | \
                                              ( OSPI_PCR_IO_SRC_OSPI2_HIGH << OCTOSPIM_PCR_IOHSRC_Pos )   )

/** OCTOSPIM_PCRn chip select of OCTOSPI1 / OCTOSPI2 on the port */
#define OSPI_PCR_NCS_OSPI1                  ( OCTOSPIM_PCR_NCSEN )
#define OSPI_PCR_NCS_OSPI2                  ( OCTOSPIM_PCR_NCSEN | OCTOSPIM_PCR_NCSSRC )
#endif /* OSPI_LINE_XSPI */

/** Mask of the interrupt enable bits of the control register */
#define OSPI_CR_IRQ_MASK                    ( OCTOSPI_CR_TEIE | \
                                              OCTOSPI_CR_TCIE | \
                                              OCTOSPI_CR_FTIE | \
                                              OCTOSPI_CR_SMIE | \
                                              OCTOSPI_CR_TOIE )

/** Interrupt enable bits of an indirect request served by the interrupt */
#define OSPI_CR_IRQ_ISR_XFER                ( OCTOSPI_CR_TEIE | \
                                              OCTOSPI_CR_TCIE | \
                                              OCTOSPI_CR_FTIE )

/** Interrupt enable bits of an indirect request served by the DMA */
#define OSPI_CR_IRQ_DMA_XFER                ( OCTOSPI_CR_TEIE | \
                                              OCTOSPI_CR_TCIE )

/** Mask of the flag clear register that clears every flag the module uses */
#define OSPI_FCR_CLEAR_ALL                  ( OCTOSPI_FCR_CTEF | \
                                              OCTOSPI_FCR_CTCF | \
                                              OCTOSPI_FCR_CSMF | \
                                              OCTOSPI_FCR_CTOF )

/** Burst length of the DMA transfers (data items per request) */
#define OSPI_DMA_BURST_LEN                  ( 1u )

/** Count of the transfers in the GPDMA transfer list (one block) */
#define OSPI_DMA_TRANSFERS_CNT              ( 1u )

/** GPDMA errors reported by the module */
#define OSPI_DMA_ERROR_MASK                 ( (gpdma_ErrorMaskId_t)( (uint32_t)GPDMA_ERROR_TRANSFER      | \
                                                                     (uint32_t)GPDMA_ERROR_CONFIG_ERROR  | \
                                                                     (uint32_t)GPDMA_ERROR_CONFIG_UPDATE | \
                                                                     (uint32_t)GPDMA_ERROR_TRIG_OVERRUN    ) )

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Run-time state of every available OCTOSPI instance, indexed by ospi_PeriphId_t */
static ospi_InstanceData_t ospi_Instance[ OSPI_PERIPH_CNT ];

#if defined(OSPI_LINE_XSPI)
/** \brief Transfer list of the DMA channel of every instance (the DMA mode exists on STM32H7R / STM32H7S only) */
static gpdma_XferList_t ospi_DmaXferList[ OSPI_PERIPH_CNT ];
#endif /* OSPI_LINE_XSPI */

#if defined(OSPI_LINE_HAS_IO_MANAGER)
/** \brief Routing of the instances to the ports of the I/O manager (the mode set by Ospi_InitIoManager) */
static ospi_IoManagerMode_t ospi_IoManagerMode = OSPI_IO_MANAGER_DIRECT;
#endif /* OSPI_LINE_HAS_IO_MANAGER */

#if defined(OSPI_LINE_XSPI)
/** \brief Kernel clock RCC identification of every instance and kernel clock source (XSPI1SEL / XSPI2SEL) */
static const rcc_PeriphId_t ospi_KernelClkPeriph[ OSPI_PERIPH_CNT ][ OSPI_CLK_SRC_ID_CNT ] =
{
    { RCC_PERIPH_XSPI1_HCLK, RCC_PERIPH_XSPI1_PLL2S, RCC_PERIPH_XSPI1_PLL2T },
    { RCC_PERIPH_XSPI2_HCLK, RCC_PERIPH_XSPI2_PLL2S, RCC_PERIPH_XSPI2_PLL2T },
};

/** \brief NVIC interrupt line of every available XSPI instance */
static const nvic_PeriphIrqList_t ospi_IrqLine[ OSPI_PERIPH_CNT ] =
{
    NVIC_PERIPH_IRQ_XSPI1, /**< OSPI_PERIPH_1 interrupt */
    NVIC_PERIPH_IRQ_XSPI2, /**< OSPI_PERIPH_2 interrupt */
};

/** \brief HPDMA1 hardware request of every available XSPI instance (GPDMA1 has no XSPI request) */
static const gpdma_PeriphReqId_t ospi_DmaRequest[ OSPI_PERIPH_CNT ] =
{
    GPDMA_REQ_HPDMA1_XSPI1, /**< OSPI_PERIPH_1 request */
    GPDMA_REQ_HPDMA1_XSPI2, /**< OSPI_PERIPH_2 request */
};

/** \brief Base address of the memory-mapped window of every available XSPI instance */
static const ospi_Address_t ospi_MappedBase[ OSPI_PERIPH_CNT ] =
{
    (ospi_Address_t)XSPI1_BASE, /**< OSPI_PERIPH_1 window */
    (ospi_Address_t)XSPI2_BASE, /**< OSPI_PERIPH_2 window */
};
#else
/** \brief Kernel clock RCC identification of every instance and kernel clock source (one OCTOSPISEL for both) */
static const rcc_PeriphId_t ospi_KernelClkPeriph[ OSPI_PERIPH_CNT ][ OSPI_CLK_SRC_ID_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    { RCC_PERIPH_OSPI1_HCLK, RCC_PERIPH_OSPI1_PLL1Q, RCC_PERIPH_OSPI1_PLL2R, RCC_PERIPH_OSPI1_LPCLK },
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    { RCC_PERIPH_OSPI2_HCLK, RCC_PERIPH_OSPI2_PLL1Q, RCC_PERIPH_OSPI2_PLL2R, RCC_PERIPH_OSPI2_LPCLK },
#endif
};

/** \brief NVIC interrupt line of every available OCTOSPI instance */
static const nvic_PeriphIrqList_t ospi_IrqLine[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    NVIC_PERIPH_IRQ_OCTOSPI1, /**< OSPI_PERIPH_1 interrupt */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    NVIC_PERIPH_IRQ_OCTOSPI2, /**< OSPI_PERIPH_2 interrupt */
#endif
};

/** \brief DMA request of every available OCTOSPI instance: none (MDMA requests only, the DMA mode is rejected) */
static const gpdma_PeriphReqId_t ospi_DmaRequest[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    GPDMA_REQ_NONE, /**< OSPI_PERIPH_1 request */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    GPDMA_REQ_NONE, /**< OSPI_PERIPH_2 request */
#endif
};

/** \brief Delay block of every available OCTOSPI instance */
static const dlyb_PeriphId_t ospi_DlybPeriph[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    DLYB_PERIPH_OCTOSPI1, /**< OSPI_PERIPH_1 delay block */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    DLYB_PERIPH_OCTOSPI2, /**< OSPI_PERIPH_2 delay block */
#endif
};

_Static_assert( ( sizeof( ospi_DlybPeriph ) / sizeof( dlyb_PeriphId_t ) ) == OSPI_PERIPH_CNT,
                 "Ospi: ospi_DlybPeriph has incorrect size." );

/** \brief Base address of the memory-mapped window of every available OCTOSPI instance */
static const ospi_Address_t ospi_MappedBase[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    (ospi_Address_t)OCTOSPI1_BASE, /**< OSPI_PERIPH_1 window */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    (ospi_Address_t)OCTOSPI2_BASE, /**< OSPI_PERIPH_2 window */
#endif
};
#endif /* OSPI_LINE_XSPI */

_Static_assert( ( sizeof( ospi_KernelClkPeriph ) / sizeof( ospi_KernelClkPeriph[0] ) ) == OSPI_PERIPH_CNT,
                 "Ospi: ospi_KernelClkPeriph has incorrect size." );

_Static_assert( ( sizeof( ospi_IrqLine ) / sizeof( nvic_PeriphIrqList_t ) ) == OSPI_PERIPH_CNT,
                 "Ospi: ospi_IrqLine has incorrect size." );

_Static_assert( ( sizeof( ospi_DmaRequest ) / sizeof( gpdma_PeriphReqId_t ) ) == OSPI_PERIPH_CNT,
                 "Ospi: ospi_DmaRequest has incorrect size." );

_Static_assert( ( sizeof( ospi_MappedBase ) / sizeof( ospi_Address_t ) ) == OSPI_PERIPH_CNT,
                 "Ospi: ospi_MappedBase has incorrect size." );

/** \brief Memory type register value of every memory type item, indexed by ospi_MemoryType_t */
static const uint32_t ospi_MtypRegValue[ OSPI_MEMORY_CNT ] =
{
    OSPI_MTYP_STANDARD,         /**< OSPI_MEMORY_STANDARD        */
    OSPI_MTYP_MICRON,           /**< OSPI_MEMORY_MICRON          */
    OSPI_MTYP_MACRONIX,         /**< OSPI_MEMORY_MACRONIX        */
    OSPI_MTYP_MACRONIX_RAM,     /**< OSPI_MEMORY_MACRONIX_RAM    */
    OSPI_MTYP_STANDARD,         /**< OSPI_MEMORY_APMEMORY        */
    OSPI_MTYP_HYPERBUS_MEMORY,  /**< OSPI_MEMORY_HYPERBUS_MEMORY */
    OSPI_MTYP_HYPERBUS_REGISTER /**< OSPI_MEMORY_HYPERBUS_RAM    */
};

_Static_assert( ( sizeof( ospi_MtypRegValue ) / sizeof( uint32_t ) ) == OSPI_MEMORY_CNT,
                 "Ospi: ospi_MtypRegValue has incorrect size." );

/* ===================== PRIVATE FUNCTION PROTOTYPES ======================== */

static void OspiPriv_Service( ospi_PeriphId_t periphId );
static void OspiPriv_DropTuning( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance );
static void OspiPriv_IsrOfPeriph1( void );
#if defined(OSPI_LINE_HAS_PERIPH_2)
static void OspiPriv_IsrOfPeriph2( void );
#endif /* OSPI_LINE_HAS_PERIPH_2 */
#if defined(OSPI_LINE_XSPI)
static void OspiPriv_DmaDoneIsrOfPeriph1( void );
static void OspiPriv_DmaErrorIsrOfPeriph1( gpdma_ErrorMaskId_t errorMask );
static void OspiPriv_DmaDoneIsrOfPeriph2( void );
static void OspiPriv_DmaErrorIsrOfPeriph2( gpdma_ErrorMaskId_t errorMask );
#endif /* OSPI_LINE_XSPI */

/** \brief Interrupt handler of every available OCTOSPI instance */
static const nvic_IsrCallback_t ospi_IsrHandler[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    OspiPriv_IsrOfPeriph1, /**< OSPI_PERIPH_1 interrupt handler */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    OspiPriv_IsrOfPeriph2, /**< OSPI_PERIPH_2 interrupt handler */
#endif
};

#if defined(OSPI_LINE_XSPI)
/** \brief DMA transfer complete handler of every XSPI instance (the DMA mode exists on STM32H7R / STM32H7S only) */
static gpdma_IsrCallback_t * const ospi_DmaDoneIsr[ OSPI_PERIPH_CNT ] =
{
    OspiPriv_DmaDoneIsrOfPeriph1, /**< OSPI_PERIPH_1 DMA transfer complete handler */
    OspiPriv_DmaDoneIsrOfPeriph2, /**< OSPI_PERIPH_2 DMA transfer complete handler */
};

/** \brief DMA error handler of every XSPI instance */
static gpdma_IsrErrCallback_t * const ospi_DmaErrorIsr[ OSPI_PERIPH_CNT ] =
{
    OspiPriv_DmaErrorIsrOfPeriph1, /**< OSPI_PERIPH_1 DMA error handler */
    OspiPriv_DmaErrorIsrOfPeriph2, /**< OSPI_PERIPH_2 DMA error handler */
};
#endif /* OSPI_LINE_XSPI */

#endif /* OSPI_LINE_HAS_PERIPH_1 */

#if defined(OSPI_LINE_HAS_PERIPH_1)

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Returns the register bit mask when the function state is active, otherwise zero.
 *
 * \param functionState [in] : Function state.
 * \param bitMask       [in] : Bit mask returned for an active function.
 *
 * \return Bit mask or zero.
 */
static uint32_t OspiPriv_BitOfState( ospi_FunctionState_t functionState, uint32_t bitMask )
{
    uint32_t retValue = 0u;

    if( OSPI_FUNCTION_ACTIVE == functionState )
    {
        retValue = bitMask;
    }
    else
    {
        /* The function is inactive, the bits stay cleared */
        retValue = 0u;
    }

    return ( retValue );
}


/**
 * \brief Checks that a value is a power of two.
 *
 * \param value [in] : Value to check.
 *
 * \return OSPI_FLAG_ACTIVE when the value is a power of two (zero is not), otherwise OSPI_FLAG_INACTIVE.
 */
static ospi_FlagState_t OspiPriv_IsPowerOfTwo( uint32_t value )
{
    ospi_FlagState_t retFlag = OSPI_FLAG_INACTIVE;

    if( ( 0u == value                      ) ||
        ( 0u != ( value & ( value - 1u ) ) )    )
    {
        retFlag = OSPI_FLAG_INACTIVE;
    }
    else
    {
        retFlag = OSPI_FLAG_ACTIVE;
    }

    return ( retFlag );
}


/**
 * \brief Checks whether the memory type is one of the HyperBus protocol.
 *
 * \param memoryConfig [in] : Memory configuration.
 *
 * \return OSPI_FLAG_ACTIVE for a HyperBus memory type, otherwise OSPI_FLAG_INACTIVE.
 */
static ospi_FlagState_t OspiPriv_IsHyperBus( const ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_FlagState_t retFlag = OSPI_FLAG_INACTIVE;

    if( ( OSPI_MEMORY_HYPERBUS_MEMORY == memoryConfig->Type ) ||
        ( OSPI_MEMORY_HYPERBUS_RAM    == memoryConfig->Type )    )
    {
        retFlag = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* A memory of the regular-command protocol */
        retFlag = OSPI_FLAG_INACTIVE;
    }

    return ( retFlag );
}


/**
 * \brief Computes the base 2 logarithm of a power of two.
 *
 * \param value [in] : Power of two.
 *
 * \return Exponent of the value (zero for the value one).
 */
static uint32_t OspiPriv_ExponentOfPowerOfTwo( uint32_t value )
{
    uint32_t exponent = 0u;

    for( uint32_t rest = value;
         ( 1u < rest );
         rest >>= 1u )
    {
        exponent++;
    }

    return ( exponent );
}


/**
 * \brief Gets the unit (the instance or the port of the I/O manager) the pins of an instance belong to.
 *
 * On the device lines without the I/O manager the pins belong to the instance, on the others to the port that
 * the I/O manager mode routes the instance to.
 *
 * \param periphId [in] : Instance identification.
 *
 * \return Identification of the unit the pins of the instance belong to.
 */
static uint32_t OspiPriv_PinUnitOfPeriph( ospi_PeriphId_t periphId )
{
    uint32_t pinUnit = (uint32_t)periphId;

#if defined(OSPI_LINE_HAS_IO_MANAGER)
    if( OSPI_IO_MANAGER_MULTIPLEXED_PORT1 == ospi_IoManagerMode )
    {
        pinUnit = (uint32_t)OSPI_IO_PORT_1;
    }
    else if( OSPI_IO_MANAGER_MULTIPLEXED_PORT2 == ospi_IoManagerMode )
    {
        pinUnit = (uint32_t)OSPI_IO_PORT_2;
    }
    else if( OSPI_IO_MANAGER_SWAPPED == ospi_IoManagerMode )
    {
        if( OSPI_PERIPH_1 == periphId )
        {
            pinUnit = (uint32_t)OSPI_IO_PORT_2;
        }
        else
        {
            pinUnit = (uint32_t)OSPI_IO_PORT_1;
        }
    }
    else
    {
        /* Direct mode, the instance n drives the port n */
        pinUnit = (uint32_t)periphId;
    }
#endif /* OSPI_LINE_HAS_IO_MANAGER */

    return ( pinUnit );
}


/**
 * \brief Tells whether the I/O manager multiplexes the two instances (the multiplexed modes of Ospi_InitIoManager).
 *
 * \return OSPI_FLAG_ACTIVE in a multiplexed mode, otherwise OSPI_FLAG_INACTIVE (also without the I/O manager).
 */
static ospi_FlagState_t OspiPriv_IsMultiplexed( void )
{
    ospi_FlagState_t muxMode = OSPI_FLAG_INACTIVE;

#if defined(OSPI_LINE_HAS_IO_MANAGER)
    if( ( OSPI_IO_MANAGER_MULTIPLEXED_PORT1 == ospi_IoManagerMode ) ||
        ( OSPI_IO_MANAGER_MULTIPLEXED_PORT2 == ospi_IoManagerMode )    )
    {
        muxMode = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The instances are not multiplexed */
    }
#endif /* OSPI_LINE_HAS_IO_MANAGER */

    return ( muxMode );
}


#if defined(OSPI_LINE_HAS_IO_MANAGER)
/**
 * \brief Writes the routing of an I/O manager mode to the port configuration registers OCTOSPIM_PCR1 / PCR2
 *        (STM32H72x / H73x / H7A3 / H7B0 / H7B3) and verifies them by the read-back; the XSPIM of STM32H7R / STM32H7S
 *        has no port configuration register (the routing is the MODE bit of XSPIM_CR).
 *
 *        Direct: port n = OCTOSPIn (the reset values). Swapped: port 1 = OCTOSPI2, port 2 = OCTOSPI1. Multiplexed:
 *        the shared port carries the signals of OCTOSPI1 (the I/O matrix sees the multiplexed bus as OCTOSPI1), the
 *        chip select of OCTOSPIn stays on the port n.
 *
 * \param mode [in] : Validated I/O manager mode.
 *
 * \return OSPI_REQUEST_OK when both registers hold the values (always on STM32H7R / STM32H7S), otherwise
 *         OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_SetIoManagerPorts( ospi_IoManagerMode_t mode )
{
    ospi_RequestState_t retState = OSPI_REQUEST_OK;

#if defined(OCTOSPIM_PCR_CLKEN)
    uint32_t port1Value = ( OSPI_PCR_SIGNALS_OSPI1 | OSPI_PCR_NCS_OSPI1 );
    uint32_t port2Value = ( OSPI_PCR_SIGNALS_OSPI2 | OSPI_PCR_NCS_OSPI2 );
    uint32_t port1Back  = 0u;
    uint32_t port2Back  = 0u;

    if( OSPI_IO_MANAGER_SWAPPED == mode )
    {
        port1Value = ( OSPI_PCR_SIGNALS_OSPI2 | OSPI_PCR_NCS_OSPI2 );
        port2Value = ( OSPI_PCR_SIGNALS_OSPI1 | OSPI_PCR_NCS_OSPI1 );
    }
    else if( OSPI_IO_MANAGER_MULTIPLEXED_PORT1 == mode )
    {
        port1Value = ( OSPI_PCR_SIGNALS_OSPI1 | OSPI_PCR_NCS_OSPI1 );
        port2Value = OSPI_PCR_NCS_OSPI2;
    }
    else if( OSPI_IO_MANAGER_MULTIPLEXED_PORT2 == mode )
    {
        port1Value = OSPI_PCR_NCS_OSPI1;
        port2Value = ( OSPI_PCR_SIGNALS_OSPI1 | OSPI_PCR_NCS_OSPI2 );
    }
    else
    {
        /* Direct mode, the values of the reset */
    }

    Ospi_Set_IoManagerPortReg( OSPI_IO_PORT_1, port1Value );
    Ospi_Set_IoManagerPortReg( OSPI_IO_PORT_2, port2Value );
    port1Back = Ospi_Get_IoManagerPortReg( OSPI_IO_PORT_1 );
    port2Back = Ospi_Get_IoManagerPortReg( OSPI_IO_PORT_2 );

    if( ( port1Value == port1Back ) &&
        ( port2Value == port2Back )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* A port configuration register does not hold the value */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)mode;
    retState = OSPI_REQUEST_OK;
#endif /* OCTOSPIM_PCR_CLKEN */

    return ( retState );
}
#endif /* OSPI_LINE_HAS_IO_MANAGER */


/**
 * \brief Checks one encoded pin value of an instance: the unit of the pin must be the unit of the instance.
 *
 * \param periphId [in] : Instance identification.
 * \param pinCode  [in] : Encoded pin value.
 *
 * \return OSPI_REQUEST_OK when the pin belongs to the instance, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckPinUnit( ospi_PeriphId_t periphId, uint32_t pinCode )
{
    ospi_RequestState_t retState    = OSPI_REQUEST_ERROR;
    const uint32_t      pinUnit     = OSPI_BIT_MASK_DECODE_UNIT( pinCode );
    const uint32_t      periphUnit  = OspiPriv_PinUnitOfPeriph( periphId );

    if( periphUnit == pinUnit )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the chip select pin of an instance. STM32H72x / H73x / H7A3 / H7B0 / H7B3: the chip select is not
 *        multiplexed by the OCTOSPIM (RM0468 / RM0455 "Pin mapping in Multiplexed mode"), in the multiplexed modes the
 *        chip select of the instance n stays on the port n; otherwise the chip select belongs to the unit of the
 *        other pins of the instance.
 *
 * \param periphId [in] : Instance identification.
 * \param pinCode  [in] : Encoded pin value of the chip select.
 *
 * \return OSPI_REQUEST_OK when the pin belongs to the instance, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckNcsPinUnit( ospi_PeriphId_t periphId, uint32_t pinCode )
{
    ospi_RequestState_t retState   = OSPI_REQUEST_ERROR;
    const uint32_t      pinUnit    = OSPI_BIT_MASK_DECODE_UNIT( pinCode );
    uint32_t            periphUnit = OspiPriv_PinUnitOfPeriph( periphId );

#if defined(OCTOSPIM_PCR_CLKEN)
    const ospi_FlagState_t muxMode = OspiPriv_IsMultiplexed();

    if( OSPI_FLAG_ACTIVE == muxMode )
    {
        periphUnit = (uint32_t)periphId;
    }
    else
    {
        /* Not multiplexed, the chip select follows the other pins */
    }
#endif /* OCTOSPIM_PCR_CLKEN */

    if( periphUnit == pinUnit )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the data pins of the configuration and finds the highest number of lines they allow.
 *
 * The data pins are used from IO0 up without a gap, in a count of two, four or eight pins, every pin belongs
 * to the instance and the line of every data pin is its position in the array.
 *
 * \param ospiConfig [in]  : Configuration to check.
 * \param maxLines   [out] : Pointer receiving the highest number of lines of a phase (dual, quad or octal).
 *
 * \return OSPI_REQUEST_OK when the data pins are valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckDataPins( const ospi_Config_t * const ospiConfig,
                                                   ospi_Lines_t * const maxLines )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_OK;
    uint32_t            dataCount = 0u;
    uint32_t            lineValue = 0u;
    uint32_t            pinCode   = 0u;

    for( uint32_t idx = 0u;
         ( OSPI_DATA_LINE_CNT > idx           ) &&
         ( OSPI_REQUEST_OK    == retState     );
         idx++ )
    {
        pinCode = (uint32_t)ospiConfig->DataPin[idx];

        if( OSPI_DATA_PIN_UNUSED != ospiConfig->DataPin[idx] )
        {
            lineValue = OSPI_BIT_MASK_DECODE_LINE( pinCode );

            if( ( dataCount != idx ) ||
                ( lineValue != idx )    )
            {
                /* A gap in the data pins or a pin of another line at this position */
                retState = OSPI_REQUEST_ERROR;
            }
            else
            {
                retState = OspiPriv_CheckPinUnit( ospiConfig->PeriphId, pinCode );
                dataCount++;
            }
        }
        else
        {
            /* The data pin is not used */
        }
    }

    if( OSPI_REQUEST_OK == retState )
    {
        if( OSPI_DATA_LINE_CNT == dataCount )
        {
            *maxLines = OSPI_LINES_8;
        }
        else if( OSPI_QUAD_DATA_LINE_CNT == dataCount )
        {
            *maxLines = OSPI_LINES_4;
        }
        else if( OSPI_DUAL_DATA_LINE_CNT == dataCount )
        {
            *maxLines = OSPI_LINES_2;
        }
        else
        {
            /* Only two, four or eight data pins make an interface */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* A data pin is not valid */
    }

    return ( retState );
}


/**
 * \brief Checks the pins of the configuration and finds the highest number of lines the data pins allow.
 *
 * The clock, the chip select and the data pins are mandatory, the inverted clock and the data strobe are
 * optional, every pin belongs to the instance and the chip select pin is the one of the chip select output.
 *
 * \param ospiConfig [in]  : Configuration to check.
 * \param maxLines   [out] : Pointer receiving the highest number of lines of a phase (dual, quad or octal).
 *
 * \return OSPI_REQUEST_OK when the pins are valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckPins( const ospi_Config_t * const ospiConfig,
                                               ospi_Lines_t * const maxLines )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    uint32_t            lineValue = 0u;

    if( ( OSPI_CLK_PIN_UNUSED  != ospiConfig->ClkPin     ) &&
        ( OSPI_NCS_PIN_UNUSED  != ospiConfig->NcsPin     ) &&
        ( OSPI_DATA_PIN_UNUSED != ospiConfig->DataPin[0] )    )
    {
        retState = OspiPriv_CheckPinUnit( ospiConfig->PeriphId, (uint32_t)ospiConfig->ClkPin );
    }
    else
    {
        /* A mandatory pin is missing */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState  = OspiPriv_CheckNcsPinUnit( ospiConfig->PeriphId, (uint32_t)ospiConfig->NcsPin );
        lineValue = OSPI_BIT_MASK_DECODE_LINE( (uint32_t)ospiConfig->NcsPin );

        if( lineValue != (uint32_t)ospiConfig->ChipSelect )
        {
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The chip select pin is the one of the chip select output of the configuration */
        }
    }
    else
    {
        /* A mandatory pin is missing or does not belong to the instance */
    }

    if( ( OSPI_REQUEST_OK      == retState            ) &&
        ( OSPI_NCLK_PIN_UNUSED != ospiConfig->NclkPin )    )
    {
        retState = OspiPriv_CheckPinUnit( ospiConfig->PeriphId, (uint32_t)ospiConfig->NclkPin );
    }
    else
    {
        /* The inverted clock pin is optional */
    }

    if( ( OSPI_REQUEST_OK     == retState           ) &&
        ( OSPI_DQS_PIN_UNUSED != ospiConfig->DqsPin )    )
    {
        retState = OspiPriv_CheckPinUnit( ospiConfig->PeriphId, (uint32_t)ospiConfig->DqsPin );
    }
    else
    {
        /* The data strobe pin is optional */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckDataPins( ospiConfig, maxLines );
    }
    else
    {
        /* A pin is not valid */
    }

    return ( retState );
}


/**
 * \brief Checks the HyperBus items of the memory description: the access and the recovery time, the write
 *        without latency and the dual-quad configuration that HyperBus does not have.
 *
 * \param memoryConfig [in] : Memory configuration to check (the other items are valid).
 *
 * \return OSPI_REQUEST_OK when the HyperBus items are valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckHyperTiming( const ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_RequestState_t    retState  = OSPI_REQUEST_OK;
    const ospi_FlagState_t hyperType = OspiPriv_IsHyperBus( memoryConfig );

    if( OSPI_FLAG_ACTIVE == hyperType )
    {
        if( ( OSPI_HYPER_ACCESS_CYCLES_MIN <= memoryConfig->HyperAccessCycles     ) &&
            ( OSPI_HYPER_CYCLES_MAX        >= memoryConfig->HyperAccessCycles     ) &&
            ( OSPI_HYPER_CYCLES_MAX        >= memoryConfig->HyperRecoveryCycles   ) &&
            ( OSPI_FUNCTION_ACTIVE         >= memoryConfig->HyperWriteZeroLatency ) &&
            ( OSPI_FUNCTION_INACTIVE       == memoryConfig->DualQuad              )    )
        {
            retState = OSPI_REQUEST_OK;
        }
        else
        {
            /* The HyperBus timing is outside of the fields, or the dual-quad configuration is set */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* The HyperBus items are not used by the memory type */
    }

    return ( retState );
}


/**
 * \brief Checks the description of the memory and of the bus.
 *
 * \param memoryConfig [in] : Memory configuration to check.
 *
 * \return OSPI_REQUEST_OK when the description is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckMemoryConfig( const ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            devSize  = 0u;

    if( OSPI_NULL_PTR != memoryConfig )
    {
        retState = OspiPriv_DevSizeOfBytes( memoryConfig->SizeBytes, &devSize );
    }
    else
    {
        /* Invalid parameter */
    }

    if( ( OSPI_REQUEST_OK       == retState                     ) &&
        ( OSPI_MEMORY_CNT       >  memoryConfig->Type           ) &&
        ( 0u                    <  memoryConfig->ClkFreq        ) &&
        ( OSPI_CLOCK_MODE_CNT   >  memoryConfig->ClockMode      ) &&
        ( OSPI_FUNCTION_ACTIVE  >= memoryConfig->FreeRunningClk ) &&
        ( OSPI_FUNCTION_ACTIVE  >= memoryConfig->SamplingShift  ) &&
        ( OSPI_FUNCTION_ACTIVE  >= memoryConfig->HoldDelay      ) &&
        ( OSPI_FUNCTION_ACTIVE  >= memoryConfig->DualQuad       ) &&
        ( OSPI_CS_HIGH_TIME_MIN <= memoryConfig->CsHighTime     ) &&
        ( OSPI_CS_HIGH_TIME_MAX >= memoryConfig->CsHighTime     )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        retState = OSPI_REQUEST_ERROR;
    }

    if( ( OSPI_REQUEST_OK == retState                       ) &&
        ( 0u              != memoryConfig->MaxTransferBytes )    )
    {
        const ospi_FlagState_t powerFlag = OspiPriv_IsPowerOfTwo( memoryConfig->MaxTransferBytes );
        const uint32_t         exponent  = OspiPriv_ExponentOfPowerOfTwo( memoryConfig->MaxTransferBytes );

        if( ( OSPI_FLAG_ACTIVE          == powerFlag ) &&
            ( OSPI_CSBOUND_EXPONENT_MIN <= exponent  ) &&
            ( OSPI_CSBOUND_EXPONENT_MAX >= exponent  )    )
        {
            /* The chip select boundary is a power of two of at least eight bytes */
            retState = OSPI_REQUEST_OK;
        }
        else
        {
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* No chip select boundary requested or the description is not valid */
    }

    if( ( OSPI_REQUEST_OK          == retState                ) &&
        ( OSPI_MEMORY_MACRONIX_RAM == memoryConfig->Type      ) &&
        ( OSPI_OCTARAM_SIZE_MAX    <  memoryConfig->SizeBytes )    )
    {
        /* Device errata bug AB#2103: only 13 row address bits are sent to an OctaRAM memory, the controller
         * addresses the first 8 Mbytes only and there is no workaround */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* Another memory type or the size is addressable */
    }

#if !defined(OSPI_LINE_XSPI)
    if( ( OSPI_REQUEST_OK           == retState                ) &&
        ( OSPI_CLOCK_MODE_IDLE_HIGH == memoryConfig->ClockMode )    )
    {
        /* Device errata of the OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3 (ES0491 section 2.8, ES0478
         * section 2.6): "Byte possibly dropped during an SDR read in clock mode 3 when a transfer gets automatically
         * split" (workaround: clock mode 0) and "Received data corrupted after arbitration ownership toggles when
         * using clock mode 3 and no DQS for read direction" (ES0491); the multiplexed mode of the OCTOSPIM supports
         * clock mode 0 only (RM0468 / RM0455): clock mode 3 is refused */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* Clock mode 0 or the description is not valid */
    }
#endif /* OSPI_LINE_XSPI */

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckHyperTiming( memoryConfig );
    }
    else
    {
        /* The description is not valid */
    }

    return ( retState );
}


/**
 * \brief Builds the communication configuration register value of a command (the phases and their modes).
 *
 * The write communication configuration register of the memory-mapped mode has the same fields.
 *
 * \param command [in] : Command.
 *
 * \return Register value.
 */
static uint32_t OspiPriv_CcrOfCommand( const ospi_Command_t * const command )
{
    uint32_t regValue = 0u;

    regValue |= ( (uint32_t)command->InstructionMode    << OCTOSPI_CCR_IMODE_Pos  );
    regValue |= ( (uint32_t)command->InstructionSize    << OCTOSPI_CCR_ISIZE_Pos  );
    regValue |= OspiPriv_BitOfState( command->InstructionDtr, OCTOSPI_CCR_IDTR );
    regValue |= ( (uint32_t)command->AddressMode        << OCTOSPI_CCR_ADMODE_Pos );
    regValue |= ( (uint32_t)command->AddressSize        << OCTOSPI_CCR_ADSIZE_Pos );
    regValue |= OspiPriv_BitOfState( command->AddressDtr, OCTOSPI_CCR_ADDTR );
    regValue |= ( (uint32_t)command->AlternateBytesMode << OCTOSPI_CCR_ABMODE_Pos );
    regValue |= ( (uint32_t)command->AlternateBytesSize << OCTOSPI_CCR_ABSIZE_Pos );
    regValue |= OspiPriv_BitOfState( command->AlternateBytesDtr, OCTOSPI_CCR_ABDTR );
    regValue |= ( (uint32_t)command->DataMode           << OCTOSPI_CCR_DMODE_Pos  );
    regValue |= OspiPriv_BitOfState( command->DataDtr, OCTOSPI_CCR_DDTR );
    regValue |= OspiPriv_BitOfState( command->DataStrobe, OCTOSPI_CCR_DQSE );

    return ( regValue );
}


/**
 * \brief Builds the timing configuration register value of a command (the dummy cycles and the sampling).
 *
 * \param command      [in] : Command.
 * \param memoryConfig [in] : Memory configuration (the sampling shift and the hold delay).
 *
 * \return Register value.
 */
static uint32_t OspiPriv_TcrOfCommand( const ospi_Command_t * const command,
                                       const ospi_MemoryConfig_t * const memoryConfig )
{
    uint32_t regValue = 0u;

    regValue |= ( (uint32_t)command->DummyCycles << OCTOSPI_TCR_DCYC_Pos );
    regValue |= OspiPriv_BitOfState( memoryConfig->SamplingShift, OCTOSPI_TCR_SSHIFT );
    regValue |= OspiPriv_BitOfState( memoryConfig->HoldDelay, OCTOSPI_TCR_DHQC );

    return ( regValue );
}


/**
 * \brief Gets the number of the data lines a lines item needs.
 *
 * The single line mode needs the pins of the dual interface (data in and data out).
 *
 * \param lines [in] : Lines item of a phase.
 *
 * \return OSPI_LINES_NONE for a phase that uses no line, otherwise the interface that serves the lines item.
 */
static ospi_Lines_t OspiPriv_LinesNeeded( ospi_Lines_t lines )
{
    ospi_Lines_t needed = lines;

    if( OSPI_LINES_1 == lines )
    {
        needed = OSPI_LINES_2;
    }
    else
    {
        /* The number of the pins equals the number of the lines */
        needed = lines;
    }

    return ( needed );
}


/**
 * \brief Checks the fields of a command that have a list of valid items or a limit.
 *
 * \param command [in] : Command to check.
 *
 * \return OSPI_REQUEST_OK when the fields are valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandFields( const ospi_Command_t * const command )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    if( ( OSPI_LINES_CNT            >  command->InstructionMode    ) &&
        ( OSPI_LINES_CNT            >  command->AddressMode        ) &&
        ( OSPI_LINES_CNT            >  command->AlternateBytesMode ) &&
        ( OSPI_LINES_CNT            >  command->DataMode           ) &&
        ( OSPI_SIZE_CNT             >  command->InstructionSize    ) &&
        ( OSPI_SIZE_CNT             >  command->AddressSize        ) &&
        ( OSPI_SIZE_CNT             >  command->AlternateBytesSize ) &&
        ( OSPI_FUNCTION_ACTIVE      >= command->InstructionDtr     ) &&
        ( OSPI_FUNCTION_ACTIVE      >= command->AddressDtr         ) &&
        ( OSPI_FUNCTION_ACTIVE      >= command->AlternateBytesDtr  ) &&
        ( OSPI_FUNCTION_ACTIVE      >= command->DataDtr            ) &&
        ( OSPI_FUNCTION_ACTIVE      >= command->DataStrobe         ) &&
        ( OSPI_FUNCTION_INACTIVE    == command->SendInstrOnce      ) &&
        ( OSPI_HYPERBUS_LATENCY_CNT >  command->HyperbusLatency    ) &&
        ( OSPI_DUMMY_CYCLES_MAX     >= command->DummyCycles        )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* A field is outside of its list or limit, the send instruction only once option is not available */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks the phases of a command against the pins of the instance and the dual-quad configuration.
 *
 * \param instance [in] : Instance data (the lines the pins allow, the dual-quad configuration).
 * \param command  [in] : Command to check (its fields are valid).
 *
 * \return OSPI_REQUEST_OK when the phases are valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandPhases( const ospi_InstanceData_t * const instance,
                                                        const ospi_Command_t * const command )
{
    ospi_RequestState_t retState   = OSPI_REQUEST_ERROR;
    ospi_FlagState_t    octalUsed  = OSPI_FLAG_INACTIVE;
    ospi_FlagState_t    phaseValid = OSPI_FLAG_ACTIVE;
    uint32_t            phaseCount = 0u;
    const ospi_Lines_t  instrNeed  = OspiPriv_LinesNeeded( command->InstructionMode );
    const ospi_Lines_t  addrNeed   = OspiPriv_LinesNeeded( command->AddressMode );
    const ospi_Lines_t  altNeed    = OspiPriv_LinesNeeded( command->AlternateBytesMode );
    const ospi_Lines_t  dataNeed   = OspiPriv_LinesNeeded( command->DataMode );

    if( ( instance->MaxLines >= instrNeed ) &&
        ( instance->MaxLines >= addrNeed  ) &&
        ( instance->MaxLines >= altNeed   ) &&
        ( instance->MaxLines >= dataNeed  )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* A phase uses more lines than the data pins of the instance provide */
        retState = OSPI_REQUEST_ERROR;
    }

    if( ( OSPI_LINES_8 == command->InstructionMode    ) ||
        ( OSPI_LINES_8 == command->AddressMode        ) ||
        ( OSPI_LINES_8 == command->AlternateBytesMode ) ||
        ( OSPI_LINES_8 == command->DataMode           )    )
    {
        octalUsed = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* No octal phase */
        octalUsed = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_FUNCTION_ACTIVE == instance->Config.Memory.DualQuad ) &&
        ( OSPI_FLAG_ACTIVE     == octalUsed                        )    )
    {
        /* The dual-quad configuration has no octal lines */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* No octal phase in the dual-quad configuration */
    }

    if( OSPI_LINES_NONE != command->InstructionMode )
    {
        phaseCount++;
    }
    else
    {
        /* No instruction phase */
    }

    if( OSPI_LINES_NONE != command->AddressMode )
    {
        phaseCount++;
    }
    else
    {
        /* No address phase */
    }

    if( OSPI_LINES_NONE != command->AlternateBytesMode )
    {
        phaseCount++;
    }
    else
    {
        /* No alternate bytes phase */
    }

    if( OSPI_LINES_NONE != command->DataMode )
    {
        phaseCount++;
    }
    else
    {
        /* No data phase */
    }

    if( 0u == phaseCount )
    {
        /* A command has at least one phase */
        phaseValid = OSPI_FLAG_INACTIVE;
    }
    else if( 1u == phaseCount )
    {
        if( OSPI_LINES_NONE == command->InstructionMode )
        {
            /* A single phase command is the instruction only */
            phaseValid = OSPI_FLAG_INACTIVE;
        }
        else
        {
            /* The instruction only command is supported */
            phaseValid = OSPI_FLAG_ACTIVE;
        }
    }
    else
    {
        /* The number of phases is supported */
        phaseValid = OSPI_FLAG_ACTIVE;
    }

    if( OSPI_FLAG_ACTIVE != phaseValid )
    {
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The phases are supported */
    }

    return ( retState );
}


/**
 * \brief Checks the data phase of a command against the use of the command.
 *
 * \param instance   [in] : Instance data (the memory type: HyperBus has the latency in the HyperBus registers).
 * \param command    [in] : Command to check (its fields are valid).
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the data phase is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandData( const ospi_InstanceData_t * const instance,
                                                      const ospi_Command_t * const command,
                                                      ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t retState    = OSPI_REQUEST_OK;
    ospi_DataLength_t   lengthLimit = OSPI_DATA_LENGTH_MAX;
    ospi_FlagState_t    dataNeeded  = OSPI_FLAG_ACTIVE;
    ospi_FlagState_t    readUse     = OSPI_FLAG_INACTIVE;
    ospi_FlagState_t    mappedUse   = OSPI_FLAG_INACTIVE;
    ospi_FlagState_t    lengthBad   = OSPI_FLAG_INACTIVE;
    const ospi_FlagState_t hyperType = OspiPriv_IsHyperBus( &instance->Config.Memory );

    if( ( OSPI_COMMAND_USE_READ        == commandUse ) ||
        ( OSPI_COMMAND_USE_POLL        == commandUse ) ||
        ( OSPI_COMMAND_USE_MAPPED_READ == commandUse )    )
    {
        readUse = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The command writes or sends only */
        readUse = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_COMMAND_USE_MAPPED_READ  == commandUse ) ||
        ( OSPI_COMMAND_USE_MAPPED_WRITE == commandUse )    )
    {
        mappedUse = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The command is an indirect one */
        mappedUse = OSPI_FLAG_INACTIVE;
    }

    if( OSPI_COMMAND_USE_POLL == commandUse )
    {
        lengthLimit = OSPI_POLL_BYTES_MAX;
    }
    else
    {
        /* The data length is limited by the counter of the interface */
        lengthLimit = OSPI_DATA_LENGTH_MAX;
    }

    if( ( 0u          == command->DataLength ) ||
        ( lengthLimit <  command->DataLength )    )
    {
        lengthBad = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The data length is in the range of the request */
        lengthBad = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_COMMAND_USE_WRITE == commandUse        ) &&
        ( OSPI_LINES_NONE        == command->DataMode )    )
    {
        /* A command without data (the instruction, the address and the alternate bytes only) */
        dataNeeded = OSPI_FLAG_INACTIVE;
    }
    else
    {
        dataNeeded = OSPI_FLAG_ACTIVE;
    }

    if( OSPI_FLAG_ACTIVE == dataNeeded )
    {
        if( OSPI_LINES_NONE == command->DataMode )
        {
            /* The use of the command needs a data phase */
            retState = OSPI_REQUEST_ERROR;
        }
        else if( ( OSPI_FLAG_INACTIVE == mappedUse ) &&
                 ( OSPI_FLAG_ACTIVE   == lengthBad )    )
        {
            /* The data length is not in the range of the request */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The data phase is valid */
        }
    }
    else
    {
        /* No data phase to check */
    }

    if( ( OSPI_REQUEST_OK    == retState             ) &&
        ( OSPI_FLAG_ACTIVE   == readUse              ) &&
        ( OSPI_FLAG_INACTIVE == hyperType            ) &&
        ( OSPI_LINES_1       <  command->DataMode    ) &&
        ( 0u                 == command->DummyCycles )    )
    {
        /* The dual, quad and octal read needs at least one dummy cycle (the turn-around of the lines) */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The dummy cycles of the read are valid */
    }

    if( ( OSPI_REQUEST_OK          == retState                  ) &&
        ( OSPI_XFER_MODE_DMA       == instance->Config.XferMode ) &&
        ( OSPI_FLAG_INACTIVE       == mappedUse                 ) &&
        ( OSPI_LINES_NONE          == command->AddressMode      ) &&
        ( OSPI_DMA_BLOCK_BYTES_MAX <  command->DataLength       )    )
    {
        /* A data phase of the DMA mode longer than one DMA block continues at the next address */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The data phase fits one DMA block or can be continued */
    }

    return ( retState );
}


/**
 * \brief Checks the address of a command and the data phase that follows it against the memory.
 *
 * \param instance   [in] : Instance data (the size of the memory, the dual-quad configuration).
 * \param command    [in] : Command to check (its fields are valid).
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the address is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandAddress( const ospi_InstanceData_t * const instance,
                                                         const ospi_Command_t * const command,
                                                         ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t     retState = OSPI_REQUEST_OK;
    ospi_FlagState_t        oddUse   = OSPI_FLAG_INACTIVE;
    const ospi_MemorySize_t size     = instance->Config.Memory.SizeBytes;

    if( ( OSPI_COMMAND_USE_MAPPED_READ  != commandUse           ) &&
        ( OSPI_COMMAND_USE_MAPPED_WRITE != commandUse           ) &&
        ( OSPI_LINES_NONE               != command->AddressMode )    )
    {
        if( size > command->Address )
        {
            /* The address is inside of the memory, the data phase has to fit as well */
            if( ( size - command->Address ) < command->DataLength )
            {
                retState = OSPI_REQUEST_ERROR;
            }
            else
            {
                /* The data phase is inside of the memory */
            }
        }
        else
        {
            retState = OSPI_REQUEST_ERROR;
        }

        if( ( 0u != ( command->Address    & 1u ) ) ||
            ( 0u != ( command->DataLength & 1u ) )    )
        {
            oddUse = OSPI_FLAG_ACTIVE;
        }
        else
        {
            /* The address and the length are even */
            oddUse = OSPI_FLAG_INACTIVE;
        }

        if( ( OSPI_FUNCTION_ACTIVE == instance->Config.Memory.DualQuad ) &&
            ( OSPI_FLAG_ACTIVE     == oddUse                           )    )
        {
            /* The dual-quad configuration moves an even number of bytes from an even address */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The alignment of the dual-quad configuration is respected */
        }

        if( ( OSPI_COMMAND_USE_WRITE == commandUse                ) &&
            ( OSPI_LINES_8           == command->DataMode         ) &&
            ( OSPI_FUNCTION_ACTIVE   == command->DataDtr          ) &&
            ( OSPI_FUNCTION_ACTIVE   == command->DataStrobe       ) &&
            ( 0u                     != ( command->Address & 1u ) )    )
        {
            /* Device errata bug AB#2098: an odd address written to OCTOSPI_AR for a write that sends two bytes per
             * clock cycle with the data strobe may deadlock the first memory-mapped request or corrupt the writes
             * when the write is not triggered (aborted) before the memory-mapped mode starts; the dual-quad
             * configuration is refused above for every odd address */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The address is even or the write does not send two bytes per clock cycle with the data strobe */
        }

        if( ( OSPI_COMMAND_USE_WRITE == commandUse        ) &&
            ( OSPI_LINES_NONE        != command->DataMode )    )
        {
            /* Device errata bug AB#2099: an indirect write beyond the first 256 Mbytes lands inside them and
             * corrupts the memory, the whole data phase has to fit in the first 256 Mbytes */
            if( OSPI_INDIRECT_WRITE_SPACE_BYTES > command->Address )
            {
                if( ( OSPI_INDIRECT_WRITE_SPACE_BYTES - command->Address ) < command->DataLength )
                {
                    retState = OSPI_REQUEST_ERROR;
                }
                else
                {
                    /* The data phase ends inside the first 256 Mbytes */
                }
            }
            else
            {
                retState = OSPI_REQUEST_ERROR;
            }
        }
        else
        {
            /* A read, a command without data or a write of the memory-mapped mode is not limited */
        }
    }
    else
    {
        /* The address of the memory-mapped mode comes from the accesses, no address to check */
    }

    return ( retState );
}


/**
 * \brief Checks a command of the HyperBus protocol: the command has the address phase (eight lines, 32 bits,
 *        double transfer rate) and the data phase (eight lines, double transfer rate, data strobe) only, an
 *        indirect request starts at an even address and has an even length.
 *
 * \param command    [in] : Command to check (its fields are valid).
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the command is a HyperBus command, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckHyperCommand( const ospi_Command_t * const command,
                                                       ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    if( ( OSPI_LINES_NONE      == command->InstructionMode    ) &&
        ( OSPI_LINES_NONE      == command->AlternateBytesMode ) &&
        ( OSPI_LINES_8         == command->AddressMode        ) &&
        ( OSPI_SIZE_32_BIT     == command->AddressSize        ) &&
        ( OSPI_FUNCTION_ACTIVE == command->AddressDtr         ) &&
        ( OSPI_LINES_8         == command->DataMode           ) &&
        ( OSPI_FUNCTION_ACTIVE == command->DataDtr            ) &&
        ( OSPI_FUNCTION_ACTIVE == command->DataStrobe         ) &&
        ( 0u                   == command->DummyCycles        )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* The phases are not the ones of the HyperBus frame */
        retState = OSPI_REQUEST_ERROR;
    }

    if( ( OSPI_REQUEST_OK               == retState                          ) &&
        ( OSPI_COMMAND_USE_MAPPED_READ  != commandUse                        ) &&
        ( OSPI_COMMAND_USE_MAPPED_WRITE != commandUse                        ) &&
        ( ( 0u                          != ( command->Address    & 1u ) ) ||
          ( 0u                          != ( command->DataLength & 1u ) )    )    )
    {
        /* The HyperBus is word oriented */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The address and the length are even, or the address comes from the accesses */
    }

    return ( retState );
}


/**
 * \brief Checks the double transfer rate, the data strobe and the HyperBus rules of a command against the memory
 *        configuration and the pins of the instance.
 *
 * - The sampling shift must be off when the data phase has the double transfer rate.
 * - The data strobe needs the data strobe pin.
 * - The commands of a HyperBus memory have the HyperBus frame.
 * - The memory-mapped write of the octal double transfer rate, of the dual-quad configuration and of HyperBus needs
 *   the data strobe (the write data mask).
 * - The indirect write of the octal double transfer rate without the data strobe has an even address and length.
 *
 * \param instance   [in] : Instance data.
 * \param command    [in] : Command to check (its fields are valid).
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the command is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandProtocol( const ospi_InstanceData_t * const instance,
                                                          const ospi_Command_t * const command,
                                                          ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t    retState     = OSPI_REQUEST_OK;
    const ospi_FlagState_t hyperType    = OspiPriv_IsHyperBus( &instance->Config.Memory );
    ospi_FlagState_t       octalDtrData = OSPI_FLAG_INACTIVE;
    ospi_FlagState_t       strobeNeeded = OSPI_FLAG_INACTIVE;
    ospi_FlagState_t       oddUse       = OSPI_FLAG_INACTIVE;

    if( ( OSPI_LINES_8         == command->DataMode ) &&
        ( OSPI_FUNCTION_ACTIVE == command->DataDtr  )    )
    {
        octalDtrData = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The data phase is not octal with the double transfer rate */
        octalDtrData = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_FUNCTION_ACTIVE == instance->Config.Memory.SamplingShift ) &&
        ( OSPI_FUNCTION_ACTIVE == command->DataDtr                      )    )
    {
        /* The sampling shift is for the single transfer rate */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* No sampling shift with the double transfer rate */
    }

    if( ( OSPI_FUNCTION_ACTIVE == command->DataStrobe     ) &&
        ( OSPI_DQS_PIN_UNUSED  == instance->Config.DqsPin )    )
    {
        /* The data strobe needs its pin */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The data strobe is not used or its pin is configured */
    }

    if( ( OSPI_REQUEST_OK  == retState  ) &&
        ( OSPI_FLAG_ACTIVE == hyperType )    )
    {
        retState = OspiPriv_CheckHyperCommand( command, commandUse );
    }
    else
    {
        /* The memory has the regular-command protocol */
    }

    if( ( OSPI_FLAG_ACTIVE     == octalDtrData                     ) ||
        ( OSPI_FUNCTION_ACTIVE == instance->Config.Memory.DualQuad ) ||
        ( OSPI_FLAG_ACTIVE     == hyperType                        )    )
    {
        strobeNeeded = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The memory-mapped write needs no data strobe */
        strobeNeeded = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_COMMAND_USE_MAPPED_WRITE == commandUse          ) &&
        ( OSPI_FLAG_ACTIVE              == strobeNeeded        ) &&
        ( OSPI_FUNCTION_INACTIVE        == command->DataStrobe )    )
    {
        /* The write access of these configurations is refused by the hardware without the data strobe */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The data strobe is present or the command is not a memory-mapped write */
    }

    if( ( 0u != ( command->Address    & 1u ) ) ||
        ( 0u != ( command->DataLength & 1u ) )    )
    {
        oddUse = OSPI_FLAG_ACTIVE;
    }
    else
    {
        /* The address and the length are even */
        oddUse = OSPI_FLAG_INACTIVE;
    }

    if( ( OSPI_COMMAND_USE_WRITE == commandUse          ) &&
        ( OSPI_LINES_NONE        != command->DataMode   ) &&
        ( OSPI_FLAG_ACTIVE       == octalDtrData        ) &&
        ( OSPI_FUNCTION_INACTIVE == command->DataStrobe ) &&
        ( OSPI_FLAG_ACTIVE       == oddUse              )    )
    {
        /* The octal double transfer rate memory without a write data mask moves words */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The alignment rule does not apply or is respected */
    }

    return ( retState );
}


/**
 * \brief Checks a command against the device errata of the OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3 (ES0491
 *        section 2.8, ES0478 section 2.6; the XSPI of STM32H7R / STM32H7S has none of them):
 * - "Single-, dual- and quad-SPI modes not functional with DQS input enabled" (ES0491, ES0478): the data strobe is
 *   accepted with an octal data phase only.
 * - "OCTOSPI DDR mode not supported with DQS disabled" (ES0478, STM32H7A3 / H7B0 / H7B3): a double transfer rate data
 *   phase needs the data strobe on a memory with the regular-command protocol.
 * - "Indirect read and automatic status-polling transfers without address phase not starting" (ES0478): an indirect
 *   read or a polling with an octal data phase needs an address phase (the workaround of the erratum sends the
 *   command through the address register).
 *
 * \param instance   [in] : Instance data.
 * \param command    [in] : Command to check (its fields and its protocol are valid).
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the command is not affected, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckCommandErrata( const ospi_InstanceData_t * const instance,
                                                        const ospi_Command_t * const command,
                                                        ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t retState = OSPI_REQUEST_OK;

#if defined(OSPI_LINE_XSPI)
    (void)instance;
    (void)command;
    (void)commandUse;
#else
    if( ( OSPI_FUNCTION_ACTIVE == command->DataStrobe ) &&
        ( OSPI_LINES_8         != command->DataMode   )    )
    {
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* No data strobe or an octal data phase */
    }

#if defined(OSPI_LINE_ERRATA_ES0478)
    const ospi_FlagState_t hyperType = OspiPriv_IsHyperBus( &instance->Config.Memory );

    if( ( OSPI_FUNCTION_ACTIVE   == command->DataDtr    ) &&
        ( OSPI_FUNCTION_INACTIVE == command->DataStrobe ) &&
        ( OSPI_FLAG_INACTIVE     == hyperType           )    )
    {
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* Single transfer rate data, a data strobe or a HyperBus memory */
    }

    if( ( ( OSPI_COMMAND_USE_READ == commandUse      ) ||
          ( OSPI_COMMAND_USE_POLL == commandUse      )    ) &&
        ( OSPI_LINES_8            == command->DataMode    ) &&
        ( OSPI_LINES_NONE         == command->AddressMode )    )
    {
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* Not a read of an octal data phase without an address phase */
    }
#else
    (void)instance;
    (void)commandUse;
#endif /* OSPI_LINE_ERRATA_ES0478 */
#endif /* OSPI_LINE_XSPI */

    return ( retState );
}


/**
 * \brief Reads the kernel clock of an instance from the Rcc module and stores it.
 *
 * \note  The STM32H5 erratum of the HCLK kernel clock below SYSCLK (ES0621 2.2.12, ES0565 2.2.26) is not in the
 *        errata sheets of STM32H7 (ES0491, ES0478, ES0596): every kernel clock source is accepted.
 *
 * \param instance [in/out] : Instance data, the kernel clock is stored.
 *
 * \return OSPI_REQUEST_OK on success, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_ReadKernelClock( ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    rcc_FreqHz_t        kernelClk = 0u;
    const uint32_t      srcId     = OSPI_CLK_SRC_DECODE_SOURCE( (uint32_t)instance->Config.ClkSrc );
    rcc_RequestState_t  rccState  = Rcc_Get_PeriphClk( ospi_KernelClkPeriph[instance->Config.PeriphId][srcId],
                                                       &kernelClk );

    if( ( RCC_REQUEST_OK == rccState  ) &&
        ( 0u             <  kernelClk )    )
    {
        instance->KernelClk = kernelClk;
        retState            = OSPI_REQUEST_OK;
    }
    else
    {
        /* The kernel clock is not available */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the device configuration registers and the dual-memory bit of an instance (the interface
 *        is idle) and verifies them by the read-back.
 *
 * \param periphId     [in]     : Instance identification.
 * \param instance     [in/out] : Instance data, the memory configuration and the memory clock are stored.
 * \param memoryConfig [in]     : Memory configuration (validated).
 *
 * \return OSPI_REQUEST_OK on success, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_ApplyMemoryConfig( ospi_PeriphId_t periphId,
                                                       ospi_InstanceData_t * const instance,
                                                       const ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_RequestState_t retState   = OSPI_REQUEST_ERROR;
    uint32_t            devSize    = 0u;
    uint32_t            prescaler  = 0u;
    uint32_t            dcr1Value  = 0u;
    uint32_t            csBound    = 0u;
    uint32_t            dcr1Mask   = ( OCTOSPI_DCR1_MTYP | OCTOSPI_DCR1_DEVSIZE | OCTOSPI_DCR1_CSHT |
                                       OCTOSPI_DCR1_FRCK | OCTOSPI_DCR1_CKMODE  | OSPI_DCR1_DELAY_BYPASS );
    uint32_t            dcr1Back   = 0u;
    uint32_t            dcr2Back   = 0u;
    uint32_t            hlcrValue  = 0u;
    ospi_FlagState_t    hyperType  = OSPI_FLAG_INACTIVE;
    ospi_Frequency_Hz_t achieved   = 0u;

    retState = OspiPriv_DevSizeOfBytes( memoryConfig->SizeBytes, &devSize );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_PrescalerOfFreq( instance->KernelClk, memoryConfig->ClkFreq, &prescaler, &achieved );
    }
    else
    {
        /* The size of the memory is not valid */
    }

    if( ( OSPI_REQUEST_OK      == retState               ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->TuningActive ) &&
        ( achieved             != instance->ClkFreq      )    )
    {
        /* The calibration of the delay block is valid for the clock it was made at */
        OspiPriv_DropTuning( periphId, instance );
    }
    else
    {
        /* No tuning is active or the memory clock does not change */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        dcr1Value  = ( ospi_MtypRegValue[memoryConfig->Type] << OCTOSPI_DCR1_MTYP_Pos );
        dcr1Value |= ( devSize << OCTOSPI_DCR1_DEVSIZE_Pos );
        dcr1Value |= ( ( (uint32_t)memoryConfig->CsHighTime - OSPI_CS_HIGH_TIME_MIN ) << OCTOSPI_DCR1_CSHT_Pos );
        dcr1Value |= OspiPriv_BitOfState( memoryConfig->FreeRunningClk, OCTOSPI_DCR1_FRCK );
        dcr1Value |= ( (uint32_t)memoryConfig->ClockMode << OCTOSPI_DCR1_CKMODE_Pos );

        if( OSPI_FUNCTION_ACTIVE != instance->TuningActive )
        {
            /* The delay block is not used, it is bypassed */
            dcr1Value |= OSPI_DCR1_DELAY_BYPASS;
        }
        else
        {
            /* The delay block of the tuning stays in the sampling path */
        }

        if( 0u != memoryConfig->MaxTransferBytes )
        {
            csBound = OspiPriv_ExponentOfPowerOfTwo( memoryConfig->MaxTransferBytes );
        }
        else
        {
            /* The chip select boundary is disabled */
            csBound = 0u;
        }

        Ospi_Set_RegVal( periphId, OSPI_REG_DCR1, dcr1Mask, dcr1Value );
        Ospi_Set_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER, ( prescaler << OCTOSPI_DCR2_PRESCALER_Pos ) );
        Ospi_Set_RegVal( periphId, OSPI_REG_DCR3, OCTOSPI_DCR3_CSBOUND, ( csBound << OCTOSPI_DCR3_CSBOUND_Pos ) );
        Ospi_Set_RegVal( periphId, OSPI_REG_DCR4, OCTOSPI_DCR4_REFRESH, memoryConfig->RefreshCycles );

        hyperType = OspiPriv_IsHyperBus( memoryConfig );

        if( OSPI_FLAG_ACTIVE == hyperType )
        {
            hlcrValue  = ( memoryConfig->HyperAccessCycles   << OCTOSPI_HLCR_TACC_Pos );
            hlcrValue |= ( memoryConfig->HyperRecoveryCycles << OCTOSPI_HLCR_TRWR_Pos );
            hlcrValue |= OspiPriv_BitOfState( memoryConfig->HyperWriteZeroLatency, OCTOSPI_HLCR_WZL );
            Ospi_Set_RegVal( periphId,
                             OSPI_REG_HLCR,
                             ( OCTOSPI_HLCR_TACC | OCTOSPI_HLCR_TRWR | OCTOSPI_HLCR_WZL ),
                             hlcrValue );
        }
        else
        {
            /* The HyperBus registers are not used by the memory type */
        }
        /* Device errata bug AB#2100: the MSEL bit of OCTOSPI_CR (bit 7 or bit 30) cannot be cleared by a
         * read-modify-write once it is set; the module uses the first external memory only and never sets it */
        Ospi_Set_RegVal( periphId,
                         OSPI_REG_CR,
                         OCTOSPI_CR_DMM,
                         OspiPriv_BitOfState( memoryConfig->DualQuad, OCTOSPI_CR_DMM ) );

        /* Verification of the device configuration by the read-back */
        dcr1Back = Ospi_Get_RegVal( periphId, OSPI_REG_DCR1, dcr1Mask );
        dcr2Back = Ospi_Get_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER );

        if( ( dcr1Value                                   == dcr1Back ) &&
            ( ( prescaler << OCTOSPI_DCR2_PRESCALER_Pos ) == dcr2Back )    )
        {
            instance->Config.Memory = *memoryConfig;
            instance->ClkFreq       = achieved;
            retState                = OSPI_REQUEST_OK;
        }
        else
        {
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* The clock of the memory cannot be derived from the kernel clock */
    }

    return ( retState );
}

#endif /* OSPI_LINE_HAS_PERIPH_1 */

#if defined(OSPI_LINE_HAS_PERIPH_1)

/* ====================== MODULE INTERNAL FUNCTIONS ========================== */

/**
 * \brief Gets the run-time state of an instance.
 *
 * \param periphId [in]  : Instance identification.
 * \param instance [out] : Pointer receiving the pointer to the instance data.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid instance or pointer.
 */
ospi_RequestState_t OspiPriv_InstanceOfPeriph( ospi_PeriphId_t periphId, ospi_InstanceData_t ** const instance )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    if( ( OSPI_PERIPH_CNT >  periphId ) &&
        ( OSPI_NULL_PTR   != instance )    )
    {
        *instance = &ospi_Instance[periphId];
        retState  = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Computes the prescaler field of the memory clock that does not exceed the requested frequency.
 *
 * \param kernelClk   [in]  : Kernel clock of the instance (Hz).
 * \param targetClk   [in]  : Highest wanted memory clock (Hz).
 * \param prescaler   [out] : Pointer receiving the PRESCALER field value (the divisor minus one).
 * \param achievedClk [out] : Pointer receiving the memory clock the prescaler gives (Hz).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or a target clock that is
 *         lower than the kernel clock divided by the highest divisor.
 */
ospi_RequestState_t OspiPriv_PrescalerOfFreq( ospi_Frequency_Hz_t kernelClk,
                                              ospi_Frequency_Hz_t targetClk,
                                              uint32_t * const prescaler,
                                              ospi_Frequency_Hz_t * const achievedClk )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            divisor  = 0u;

    if( ( 0u            != kernelClk   ) &&
        ( 0u            != targetClk   ) &&
        ( OSPI_NULL_PTR != prescaler   ) &&
        ( OSPI_NULL_PTR != achievedClk )    )
    {
        divisor = ( kernelClk / targetClk );

        if( 0u != ( kernelClk % targetClk ) )
        {
            /* The divisor is rounded up, the memory clock never exceeds the target */
            divisor++;
        }
        else
        {
            /* The kernel clock is an exact multiple of the target clock */
        }

        if( ( 0u                   <  divisor ) &&
            ( OSPI_CLK_DIVISOR_MAX >= divisor )    )
        {
            *prescaler   = ( divisor - 1u );
            *achievedClk = ( kernelClk / divisor );
            retState     = OSPI_REQUEST_OK;
        }
        else
        {
            /* The target clock is too low for the prescaler */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Computes the DEVSIZE field value of the memory size.
 *
 * \param sizeBytes [in]  : Size of the memory in bytes (a power of two).
 * \param devSize   [out] : Pointer receiving the DEVSIZE field value (the number of the address bits minus one).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for a size that is not a power of two in the range.
 */
ospi_RequestState_t OspiPriv_DevSizeOfBytes( ospi_MemorySize_t sizeBytes, uint32_t * const devSize )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    const ospi_FlagState_t powerFlag = OspiPriv_IsPowerOfTwo( sizeBytes );

    if( ( OSPI_NULL_PTR        != devSize   ) &&
        ( OSPI_MEMORY_SIZE_MIN <= sizeBytes ) &&
        ( OSPI_MEMORY_SIZE_MAX >= sizeBytes ) &&
        ( OSPI_FLAG_ACTIVE     == powerFlag )    )
    {
        *devSize = ( OspiPriv_ExponentOfPowerOfTwo( sizeBytes ) - 1u );
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* The size of the memory is not valid */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks a command before the first register write: the lists and limits of the fields, the lines
 *        of the phases against the pins of the instance, the data phase and the address against the use of
 *        the command and the size of the memory.
 *
 * \param instance   [in] : Instance data (the pins, the memory configuration).
 * \param command    [in] : Command to check.
 * \param commandUse [in] : Use of the command.
 *
 * \return OSPI_REQUEST_OK when the command is valid, otherwise OSPI_REQUEST_ERROR.
 */
ospi_RequestState_t OspiPriv_CheckCommand( const ospi_InstanceData_t * const instance,
                                           const ospi_Command_t * const command,
                                           ospi_CommandUse_t commandUse )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    if( ( OSPI_NULL_PTR        != instance   ) &&
        ( OSPI_NULL_PTR        != command    ) &&
        ( OSPI_COMMAND_USE_CNT >  commandUse )    )
    {
        retState = OspiPriv_CheckCommandFields( command );
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommandPhases( instance, command );
    }
    else
    {
        /* A field of the command is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommandData( instance, command, commandUse );
    }
    else
    {
        /* The phases of the command are not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommandAddress( instance, command, commandUse );
    }
    else
    {
        /* The data phase of the command is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommandProtocol( instance, command, commandUse );
    }
    else
    {
        /* The address of the command is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommandErrata( instance, command, commandUse );
    }
    else
    {
        /* The protocol rules of the command are not respected */
    }

    return ( retState );
}

/* ========================= HARDWARE CONTROL ================================ */

/**
 * \brief Clears every flag of the status register the module uses.
 *
 * \note  Device errata bug AB#2095: TCF is set a second time when the burst of an aborted memory-mapped write ends;
 *        the flags are cleared after every abort and before the start of every request, so a stale TCF is never taken
 *        for the end of the next transfer.
 *
 * \param periphId [in] : Instance identification.
 */
static void OspiPriv_ClearFlags( ospi_PeriphId_t periphId )
{
    Ospi_Set_RegVal( periphId, OSPI_REG_FCR, OSPI_REG_MASK_ALL, OSPI_FCR_CLEAR_ALL );
}


/**
 * \brief Gets an instance that can start a request: it is initialized, no request runs (idle or after an error)
 *        and the interface is not busy.
 *
 * \param periphId [in]  : Instance identification.
 * \param instance [out] : Pointer receiving the pointer to the instance data.
 *
 * \return OSPI_REQUEST_OK when the instance can start a request, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_GetIdleInstance( ospi_PeriphId_t periphId, ospi_InstanceData_t ** const instance )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            busyFlag = 0u;

    retState = OspiPriv_InstanceOfPeriph( periphId, instance );

    if( OSPI_REQUEST_OK == retState )
    {
        busyFlag = Ospi_Get_RegBit( periphId, OSPI_REG_SR, OCTOSPI_SR_BUSY );

        if( ( OSPI_FUNCTION_ACTIVE == (*instance)->Initialized ) &&
            ( ( OSPI_STATE_IDLE    == (*instance)->State  ) ||
              ( OSPI_STATE_ERROR   == (*instance)->State  )    ) &&
            ( 0u                   == busyFlag                 )    )
        {
            retState = OSPI_REQUEST_OK;
        }
        else
        {
            /* The instance is not initialized or not idle */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid instance */
    }

    return ( retState );
}


/**
 * \brief Stops the interface of an instance: the interrupts and the DMA are disabled, the running command
 *        is aborted and the flags are cleared.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 *
 * \return OSPI_REQUEST_OK when the interface is not busy afterwards, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_StopHardware( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OSPI_CR_IRQ_MASK );

#if defined(OSPI_LINE_XSPI)
    if( OSPI_XFER_MODE_DMA == instance->Config.XferMode )
    {
        /* The DMA channel is disabled before the abort of the interface */
        (void)Gpdma_Set_ChannelInactive( (gpdma_PeriphId_t)instance->Config.DmaPeriphId,
                                         (gpdma_ChannelId_t)instance->Config.DmaChannelId );
    }
    else
    {
        /* No DMA channel in the POLL and ISR modes */
    }
#endif /* OSPI_LINE_XSPI */

    if( OSPI_STATE_MEMORY_MAPPED == instance->State )
    {
        /* Device errata bug AB#2101: ABORT gives no AHB error to an ongoing undefined-length incremental burst, the
         * workaround is to set ABORT after the end of the transfer; the barrier finishes the accesses of the CPU
         * (the accesses of other bus masters have to be finished by the application) */
        __DSB();
    }
    else
    {
        /* No memory-mapped access can be ongoing */
    }

    retState = Ospi_Reg_Set_Abort( periphId );

    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_DMAEN );
    OspiPriv_ClearFlags( periphId );
    instance->DmaDone = OSPI_FUNCTION_INACTIVE;

    return ( retState );
}


/**
 * \brief Ends the request in progress with an error: the interface is stopped, the error is stored and
 *        reported by the error callback.
 *
 * \param periphId  [in]     : Instance identification.
 * \param instance  [in/out] : Instance data.
 * \param errorMask [in]     : Error bit mask (OSPI_XFER_ERROR_*) added to the error of the request.
 */
static void OspiPriv_Fail( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance, ospi_XferError_t errorMask )
{
    (void)OspiPriv_StopHardware( periphId, instance );

    instance->XferError = ( instance->XferError | errorMask );
    instance->State     = OSPI_STATE_ERROR;
    instance->Remaining = 0u;

    if( OSPI_NULL_PTR != instance->Config.ErrorCallback )
    {
        instance->Config.ErrorCallback( periphId, instance->XferError );
    }
    else
    {
        /* No error callback configured */
    }
}


/**
 * \brief Ends the request in progress without an error: the interrupts and the DMA request are disabled, the
 *        flag is cleared and the complete callback is called.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_Finish( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, ( OSPI_CR_IRQ_MASK | OCTOSPI_CR_DMAEN ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_FCR, OSPI_REG_MASK_ALL, OCTOSPI_FCR_CTCF );

    instance->State     = OSPI_STATE_IDLE;
    instance->Remaining = 0u;
    instance->DmaDone   = OSPI_FUNCTION_INACTIVE;

    if( OSPI_NULL_PTR != instance->Config.XferCompleteCallback )
    {
        instance->Config.XferCompleteCallback( periphId );
    }
    else
    {
        /* No complete callback configured */
    }
}


/**
 * \brief Configures and enables the DMA channel (HPDMA1) of the instance for the chunk in progress (the data
 *        register of the interface on one side, the buffer on the other).
 *
 * \param periphId [in] : Instance identification.
 * \param instance [in] : Instance data.
 *
 * \return OSPI_REQUEST_OK when the channel is enabled, otherwise OSPI_REQUEST_ERROR (always on the OCTOSPI of
 *         STM32H72x / H73x / H7A3 / H7B0 / H7B3: no DMA mode, the Gpdma module has no channel there).
 */
static ospi_RequestState_t OspiPriv_DmaArm( ospi_PeriphId_t periphId, const ospi_InstanceData_t * const instance )
{
#if defined(OSPI_LINE_XSPI)
    ospi_RequestState_t    retState   = OSPI_REQUEST_ERROR;
    gpdma_RequestState_t   dmaState   = GPDMA_REQUEST_ERROR;
    gpdma_ConfigStruct_t   dmaConfig  = { 0u };
    gpdma_TransferConfig_t xferConfig = { 0u };
    gpdma_DataSize_t       dataSize   = GPDMA_DATA_SIZE_8BITS;
    const gpdma_SrcAddr_t  regAddress = Ospi_Get_RegAddress( periphId, OSPI_REG_DR );
    const gpdma_SrcAddr_t  bufAddress = (gpdma_SrcAddr_t)(uintptr_t)instance->Buffer;

    if( OSPI_FUNCTION_ACTIVE == instance->DmaWord )
    {
        dataSize = GPDMA_DATA_SIZE_32BITS;
    }
    else
    {
        /* The buffer or the length are not word aligned, the bytes are moved */
        dataSize = GPDMA_DATA_SIZE_8BITS;
    }

    xferConfig.EventMode              = GPDMA_TRANSFER_EVENT_BLOCK;
    xferConfig.TriggerType            = GPDMA_TRG_NOT_USED;
    xferConfig.TriggerMode            = GPDMA_TRIGGER_BLOCK;
    xferConfig.RequestSource          = ospi_DmaRequest[periphId];
    xferConfig.RequestMode            = GPDMA_PERIPH_REQ_SINGLE;
    xferConfig.BlockRepetitionCount   = 0u;
    xferConfig.BlockSize              = (gpdma_BlockSize_t)instance->ChunkBytes;
    xferConfig.SourceDataSize         = dataSize;
    xferConfig.SourceBurstLength      = OSPI_DMA_BURST_LEN;
    xferConfig.SourcePortId           = GPDMA_PORT_DEFAULT;
    xferConfig.SourceDataOp           = GPDMA_SRC_DATA_PRESERVE;
    xferConfig.DestinationDataSize    = dataSize;
    xferConfig.DestinationBurstLength = OSPI_DMA_BURST_LEN;
    xferConfig.DestinationPortId      = GPDMA_PORT_DEFAULT;
    xferConfig.DestinationDataOp      = GPDMA_DEST_DATA_PRESERVE;

    if( OSPI_XFER_DIR_READ == instance->XferDir )
    {
        xferConfig.Direction           = GPDMA_DIR_PERIPH_TO_MEMORY;
        xferConfig.SourceAddr          = regAddress;
        xferConfig.SourceAddrMode      = GPDMA_ADDR_STATIC;
        xferConfig.DestinationAddr     = bufAddress;
        xferConfig.DestinationAddrMode = GPDMA_ADDR_INCREMENT;
    }
    else
    {
        xferConfig.Direction           = GPDMA_DIR_MEMORY_TO_PERIPH;
        xferConfig.SourceAddr          = bufAddress;
        xferConfig.SourceAddrMode      = GPDMA_ADDR_INCREMENT;
        xferConfig.DestinationAddr     = regAddress;
        xferConfig.DestinationAddrMode = GPDMA_ADDR_STATIC;
    }

    dmaState = Gpdma_Get_DefaultConfig( &dmaConfig );

    dmaConfig.PeriphId            = (gpdma_PeriphId_t)instance->Config.DmaPeriphId;
    dmaConfig.ChannelId           = (gpdma_ChannelId_t)instance->Config.DmaChannelId;
    dmaConfig.ChannelPrio         = (gpdma_Priority_t)instance->Config.DmaPriority;
    dmaConfig.TransferExecMode    = GPDMA_XFER_EXEC_CONTINUOUS;
    dmaConfig.TransferConfig      = &xferConfig;
    dmaConfig.TransfersCount      = OSPI_DMA_TRANSFERS_CNT;
    dmaConfig.XferListAccessMode  = GPDMA_TRANSFER_LIST_ACCESS_SINGLE;
    dmaConfig.XferList            = &ospi_DmaXferList[periphId];
    dmaConfig.TransferLockState   = GPDMA_TRANSFER_LIST_LOCKED;
    dmaConfig.TransferCompleteIsr = ospi_DmaDoneIsr[periphId];
    dmaConfig.HalfTransferIsr     = OSPI_NULL_PTR;
    dmaConfig.ErrorIsr            = ospi_DmaErrorIsr[periphId];
    dmaConfig.ErrorMask           = OSPI_DMA_ERROR_MASK;

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Init( &dmaConfig );
    }
    else
    {
        /* The default configuration of the DMA is not available */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        /* The GPDMA module does not enable the channel interrupt in the NVIC by itself */
        dmaState = Gpdma_Set_InterruptActive( dmaConfig.PeriphId, dmaConfig.ChannelId );
    }
    else
    {
        /* The DMA channel initialization failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_ChannelActive( dmaConfig.PeriphId, dmaConfig.ChannelId );
    }
    else
    {
        /* The DMA channel interrupt could not be enabled */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
#else
    (void)periphId;
    (void)instance;

    return ( OSPI_REQUEST_ERROR );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief Moves the data of the request between the FIFO and the buffer as far as the FIFO allows (the POLL
 *        and the ISR mode): the bytes in the FIFO are read, the free bytes of the FIFO are written.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data (the buffer position and the remaining length are updated).
 */
static void OspiPriv_MoveData( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    const uint32_t fifoLevel = ( Ospi_Get_RegVal( periphId, OSPI_REG_SR, OCTOSPI_SR_FLEVEL ) >> OCTOSPI_SR_FLEVEL_Pos );
    uint32_t       byteCount = 0u;

    if( OSPI_XFER_DIR_READ == instance->XferDir )
    {
        byteCount = fifoLevel;
    }
    else if( OSPI_FIFO_SIZE_BYTES > fifoLevel )
    {
        byteCount = ( OSPI_FIFO_SIZE_BYTES - fifoLevel );
    }
    else
    {
        /* The FIFO is full, nothing can be written now */
        byteCount = 0u;
    }

    if( byteCount > instance->Remaining )
    {
        byteCount = instance->Remaining;
    }
    else
    {
        /* The FIFO does not hold more than the request needs */
    }

    for( uint32_t idx = 0u;
         ( byteCount > idx );
         idx++ )
    {
        if( OSPI_XFER_DIR_READ == instance->XferDir )
        {
            *instance->Buffer = Ospi_Get_DataByte( periphId );
        }
        else
        {
            Ospi_Set_DataByte( periphId, *instance->Buffer );
        }

        instance->Buffer++;
    }

    instance->Remaining = ( instance->Remaining - byteCount );
}


/**
 * \brief Starts the next chunk of the request: the data length, the instruction, the address (the write of
 *        the address or of the instruction starts a read or a command without data), the DMA channel and
 *        the interrupts.
 *
 * The data phase of the DMA mode is split into chunks that fit one DMA block, the next chunk continues with the
 * next address. The POLL and the ISR mode run the data phase as one chunk.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data (the remaining length, the address and the chunk are updated).
 *
 * \return OSPI_REQUEST_OK when the chunk is started, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_StartChunk( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_OK;
    ospi_DataLength_t   dataBytes = 0u;

    if( OSPI_LINES_NONE != instance->Command.DataMode )
    {
        dataBytes = instance->Remaining;

        if( ( OSPI_XFER_MODE_DMA       == instance->Config.XferMode ) &&
            ( OSPI_DMA_BLOCK_BYTES_MAX <  dataBytes                 )    )
        {
            /* The data phase is longer than one DMA block, it is split */
            dataBytes = OSPI_DMA_BLOCK_BYTES_MAX;
        }
        else
        {
            /* The chunk is the rest of the data phase */
        }

        instance->ChunkBytes = dataBytes;
        Ospi_Set_RegVal( periphId, OSPI_REG_DLR, OSPI_REG_MASK_ALL, ( dataBytes - 1u ) );
    }
    else
    {
        /* A command without data, the data length register is not used */
        instance->ChunkBytes = 0u;
    }

    Ospi_Set_RegVal( periphId, OSPI_REG_IR, OSPI_REG_MASK_ALL, instance->Command.Instruction );

    if( OSPI_LINES_NONE != instance->Command.AddressMode )
    {
        /* The write of the address starts a read and a command without data */
        Ospi_Set_RegVal( periphId, OSPI_REG_AR, OSPI_REG_MASK_ALL, instance->NextAddress );
        instance->NextAddress = ( instance->NextAddress + dataBytes );
    }
    else
    {
        /* The write of the instruction starts the command, a write of data starts with the data */
    }

    if( OSPI_XFER_MODE_DMA == instance->Config.XferMode )
    {
        if( OSPI_LINES_NONE != instance->Command.DataMode )
        {
            instance->DmaDone   = OSPI_FUNCTION_INACTIVE;
            instance->Remaining = ( instance->Remaining - dataBytes );
            retState            = OspiPriv_DmaArm( periphId, instance );
        }
        else
        {
            /* No data, no DMA transfer */
        }

        if( OSPI_REQUEST_OK == retState )
        {
            Ospi_Set_RegBit( periphId, OSPI_REG_CR, OSPI_CR_IRQ_DMA_XFER );
        }
        else
        {
            /* The DMA channel could not be armed */
        }
    }
    else if( OSPI_XFER_MODE_ISR == instance->Config.XferMode )
    {
        Ospi_Set_RegBit( periphId, OSPI_REG_CR, OSPI_CR_IRQ_ISR_XFER );
    }
    else
    {
        /* The POLL mode is served by Ospi_Task, no interrupt */
    }

    return ( retState );
}


/**
 * \brief Handles the end of a chunk of the DMA mode: the next chunk is started or the request ends.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_ChunkDone( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t startState = OSPI_REQUEST_OK;

    Ospi_Set_RegVal( periphId, OSPI_REG_FCR, OSPI_REG_MASK_ALL, OCTOSPI_FCR_CTCF );
    instance->Buffer    = &instance->Buffer[instance->ChunkBytes];
    instance->DmaDone   = OSPI_FUNCTION_INACTIVE;

    if( 0u < instance->Remaining )
    {
        startState = OspiPriv_StartChunk( periphId, instance );

        if( OSPI_REQUEST_OK != startState )
        {
            OspiPriv_Fail( periphId, instance, OSPI_XFER_ERROR_DMA );
        }
        else
        {
            /* The next chunk runs */
        }
    }
    else
    {
        OspiPriv_Finish( periphId, instance );
    }
}


/**
 * \brief Serves a request of the indirect mode in progress: the transfer error, the data movement of the POLL
 *        and the ISR mode, the end of the transfer.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 * \param status   [in]     : Value of the status register.
 */
static void OspiPriv_ServiceIndirect( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance, uint32_t status )
{
    if( 0u != ( status & OCTOSPI_SR_TEF ) )
    {
        OspiPriv_Fail( periphId, instance, OSPI_XFER_ERROR_TRANSFER );
    }
    else if( OSPI_XFER_MODE_DMA == instance->Config.XferMode )
    {
        if( ( 0u                   != ( status & OCTOSPI_SR_TCF ) ) &&
            ( OSPI_FUNCTION_ACTIVE == instance->DmaDone           )    )
        {
            OspiPriv_ChunkDone( periphId, instance );
        }
        else
        {
            /* The transfer of the chunk is not finished yet */
        }
    }
    else
    {
        OspiPriv_MoveData( periphId, instance );

        if( 0u != ( status & OCTOSPI_SR_TCF ) )
        {
            /* The tail of a read is still in the FIFO when the transfer completes */
            OspiPriv_MoveData( periphId, instance );

            if( 0u == instance->Remaining )
            {
                OspiPriv_Finish( periphId, instance );
            }
            else
            {
                /* The transfer completed before the data were moved, the data are lost */
                OspiPriv_Fail( periphId, instance, OSPI_XFER_ERROR_FIFO );
            }
        }
        else if( ( OSPI_XFER_MODE_ISR == instance->Config.XferMode ) &&
                 ( 0u                 == instance->Remaining       )    )
        {
            /* All data are written, the FIFO threshold interrupt would fire without an end */
            Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_FTIE );
        }
        else
        {
            /* The data movement continues with the next service */
        }
    }
}


/**
 * \brief Serves the automatic status polling in progress: the transfer error and the status match.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 * \param status   [in]     : Value of the status register.
 */
static void OspiPriv_ServicePolling( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance, uint32_t status )
{
    if( 0u != ( status & OCTOSPI_SR_TEF ) )
    {
        OspiPriv_Fail( periphId, instance, OSPI_XFER_ERROR_TRANSFER );
    }
    else if( 0u != ( status & OCTOSPI_SR_SMF ) )
    {
        Ospi_Set_RegVal( periphId, OSPI_REG_FCR, OSPI_REG_MASK_ALL, OCTOSPI_FCR_CSMF );

        if( OSPI_POLL_STOP_ON_MATCH == instance->PollStop )
        {
            /* The hardware stops the polling at the first match */
            Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OSPI_CR_IRQ_MASK );
            Ospi_Set_RegVal( periphId, OSPI_REG_FCR, OSPI_REG_MASK_ALL, OCTOSPI_FCR_CTCF );
            instance->State         = OSPI_STATE_IDLE;
            instance->PollTimeoutOn = OSPI_FUNCTION_INACTIVE;
        }
        else
        {
            /* The polling continues until Ospi_Set_Abort, every match is reported */
        }

        if( OSPI_NULL_PTR != instance->Config.PollCallback )
        {
            instance->Config.PollCallback( periphId, OSPI_POLL_MATCH );
        }
        else
        {
            /* No poll callback configured */
        }
    }
    else
    {
        /* No match yet */
    }
}


/**
 * \brief Counts one call of Ospi_Task of the polling in progress and ends it with the timeout when the
 *        timeout of the request elapsed.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_PollTimeoutTick( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    if( ( OSPI_STATE_POLLING   == instance->State         ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->PollTimeoutOn )    )
    {
        if( 1u < instance->PollTimeout )
        {
            instance->PollTimeout--;
        }
        else
        {
            /* The timeout elapsed, the polling is aborted and reported by the poll callback */
            (void)OspiPriv_StopHardware( periphId, instance );
            instance->XferError     = ( instance->XferError | OSPI_XFER_ERROR_TIMEOUT );
            instance->State         = OSPI_STATE_ERROR;
            instance->PollTimeoutOn = OSPI_FUNCTION_INACTIVE;

            if( OSPI_NULL_PTR != instance->Config.PollCallback )
            {
                instance->Config.PollCallback( periphId, OSPI_POLL_TIMEOUT );
            }
            else
            {
                /* No poll callback configured */
            }
        }
    }
    else
    {
        /* No polling with a timeout is running */
    }
}


/**
 * \brief Serves one instance: the interrupt handler and Ospi_Task of the POLL mode call it.
 *
 * \param periphId [in] : Instance identification.
 */
static void OspiPriv_Service( ospi_PeriphId_t periphId )
{
    ospi_InstanceData_t * instance = &ospi_Instance[periphId];
    uint32_t              status   = 0u;

    if( OSPI_FUNCTION_ACTIVE == instance->Initialized )
    {
        status = Ospi_Get_RegVal( periphId, OSPI_REG_SR, OSPI_REG_MASK_ALL );

        if( OSPI_STATE_BUSY == instance->State )
        {
            OspiPriv_ServiceIndirect( periphId, instance, status );
        }
        else if( OSPI_STATE_POLLING == instance->State )
        {
            OspiPriv_ServicePolling( periphId, instance, status );
        }
        else
        {
            /* No request that the service has to handle */
        }
    }
    else
    {
        /* The instance is not initialized */
    }
}


/**
 * \brief Interrupt handler of OCTOSPI1 / XSPI1. The data synchronization barrier at the end makes the flag clear
 *        complete before the return (Cortex-M7 write buffer), so that the interrupt is not entered again for it.
 */
static void OspiPriv_IsrOfPeriph1( void )
{
    OspiPriv_Service( OSPI_PERIPH_1 );
    __DSB();
}

#if defined(OSPI_LINE_HAS_PERIPH_2)
/** \brief Interrupt handler of OCTOSPI2 / XSPI2 (the barrier as in the handler of the first instance) */
static void OspiPriv_IsrOfPeriph2( void )
{
    OspiPriv_Service( OSPI_PERIPH_2 );
    __DSB();
}
#endif /* OSPI_LINE_HAS_PERIPH_2 */

#if defined(OSPI_LINE_XSPI)
/** \brief DMA transfer complete handler of the channel of XSPI1 */
static void OspiPriv_DmaDoneIsrOfPeriph1( void )
{
    ospi_Instance[OSPI_PERIPH_1].DmaDone = OSPI_FUNCTION_ACTIVE;
    OspiPriv_Service( OSPI_PERIPH_1 );
}


/** \brief DMA error handler of the channel of XSPI1 */
static void OspiPriv_DmaErrorIsrOfPeriph1( gpdma_ErrorMaskId_t errorMask )
{
    (void)errorMask;

    if( OSPI_STATE_BUSY == ospi_Instance[OSPI_PERIPH_1].State )
    {
        OspiPriv_Fail( OSPI_PERIPH_1, &ospi_Instance[OSPI_PERIPH_1], OSPI_XFER_ERROR_DMA );
    }
    else
    {
        /* No request is running, the error is of an earlier request */
    }
}


/** \brief DMA transfer complete handler of the channel of XSPI2 */
static void OspiPriv_DmaDoneIsrOfPeriph2( void )
{
    ospi_Instance[OSPI_PERIPH_2].DmaDone = OSPI_FUNCTION_ACTIVE;
    OspiPriv_Service( OSPI_PERIPH_2 );
}


/** \brief DMA error handler of the channel of XSPI2 */
static void OspiPriv_DmaErrorIsrOfPeriph2( gpdma_ErrorMaskId_t errorMask )
{
    (void)errorMask;

    if( OSPI_STATE_BUSY == ospi_Instance[OSPI_PERIPH_2].State )
    {
        OspiPriv_Fail( OSPI_PERIPH_2, &ospi_Instance[OSPI_PERIPH_2], OSPI_XFER_ERROR_DMA );
    }
    else
    {
        /* No request is running, the error is of an earlier request */
    }
}
#endif /* OSPI_LINE_XSPI */

/**
 * \brief Writes the latency mode of a HyperBus command (the HyperBus latency register; the HyperBus memory types only).
 *
 * \param periphId [in] : Instance identification.
 * \param instance [in] : Instance data (the memory type).
 * \param command  [in] : Command (the latency mode).
 */
static void OspiPriv_SetHyperLatency( ospi_PeriphId_t periphId,
                                      const ospi_InstanceData_t * const instance,
                                      const ospi_Command_t * const command )
{
    uint32_t lmValue = 0u;

    if( ( OSPI_MEMORY_HYPERBUS_MEMORY == instance->Config.Memory.Type ) ||
        ( OSPI_MEMORY_HYPERBUS_RAM    == instance->Config.Memory.Type )    )
    {
        if( OSPI_HYPERBUS_LATENCY_FIXED == command->HyperbusLatency )
        {
            lmValue = OCTOSPI_HLCR_LM;
        }
        else
        {
            /* The variable latency clears the bit */
            lmValue = 0u;
        }

        Ospi_Set_RegVal( periphId, OSPI_REG_HLCR, OCTOSPI_HLCR_LM, lmValue );
    }
    else
    {
        /* The latency mode is a HyperBus item */
    }
}


/**
 * \brief Writes the frame registers of an indirect request: the functional mode and the FIFO threshold, the
 *        DMA request, the timing, the communication configuration and the alternate bytes.
 *
 * \param periphId [in] : Instance identification.
 * \param instance [in] : Instance data (the command and the direction of the request are stored).
 */
static void OspiPriv_ProgramFrame( ospi_PeriphId_t periphId, const ospi_InstanceData_t * const instance )
{
    const uint32_t crMask  = ( OCTOSPI_CR_FMODE | OCTOSPI_CR_FTHRES | OCTOSPI_CR_DMAEN | OSPI_CR_IRQ_MASK );
    uint32_t       crValue = 0u;

    if( OSPI_XFER_DIR_READ == instance->XferDir )
    {
        crValue = ( OSPI_FMODE_INDIRECT_READ << OCTOSPI_CR_FMODE_Pos );
    }
    else
    {
        crValue = ( OSPI_FMODE_INDIRECT_WRITE << OCTOSPI_CR_FMODE_Pos );
    }

    if( OSPI_XFER_MODE_DMA == instance->Config.XferMode )
    {
        crValue |= OCTOSPI_CR_DMAEN;

        if( OSPI_FUNCTION_ACTIVE == instance->DmaWord )
        {
            crValue |= ( OSPI_FTHRES_WORD << OCTOSPI_CR_FTHRES_Pos );
        }
        else
        {
            crValue |= ( OSPI_FTHRES_BYTE << OCTOSPI_CR_FTHRES_Pos );
        }
    }
    else
    {
        crValue |= ( OSPI_FTHRES_BYTE << OCTOSPI_CR_FTHRES_Pos );
    }

    Ospi_Set_RegVal( periphId, OSPI_REG_CR, crMask, crValue );
    Ospi_Set_RegVal( periphId,
                     OSPI_REG_TCR,
                     OSPI_REG_MASK_ALL,
                     OspiPriv_TcrOfCommand( &instance->Command, &instance->Config.Memory ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_CCR, OSPI_REG_MASK_ALL, OspiPriv_CcrOfCommand( &instance->Command ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_ABR, OSPI_REG_MASK_ALL, instance->Command.AlternateBytes );
    OspiPriv_SetHyperLatency( periphId, instance, &instance->Command );
}


/**
 * \brief Starts an indirect request: the state of the instance and the command are checked, the request is
 *        stored, the frame is written and the first chunk is started.
 *
 * \param periphId   [in]     : Instance identification.
 * \param command    [in]     : Command (validated here).
 * \param commandUse [in]     : Use of the command (write, a command without data, or read).
 * \param buffer     [in/out] : Data buffer (the source of a write, the destination of a read), not used by
 *                              a command without data.
 *
 * \return OSPI_REQUEST_OK when the request is started, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_StartCommand( ospi_PeriphId_t periphId,
                                                  const ospi_Command_t * const command,
                                                  ospi_CommandUse_t commandUse,
                                                  ospi_Data_t * const buffer )
{
    ospi_RequestState_t   retState = OSPI_REQUEST_ERROR;
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;
    ospi_FlagState_t      dataBuf  = OSPI_FLAG_ACTIVE;

    retState = OspiPriv_GetIdleInstance( periphId, &instance );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckCommand( instance, command, commandUse );
    }
    else
    {
        /* The instance is invalid, not initialized or not idle */
    }

    if( ( OSPI_REQUEST_OK == retState          ) &&
        ( OSPI_LINES_NONE != command->DataMode ) &&
        ( OSPI_NULL_PTR   == buffer            )    )
    {
        /* A data phase needs a buffer */
        dataBuf  = OSPI_FLAG_INACTIVE;
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The buffer is not needed or is present */
    }

    if( ( OSPI_REQUEST_OK  == retState ) &&
        ( OSPI_FLAG_ACTIVE == dataBuf  )    )
    {
        instance->Command     = *command;
        instance->Buffer      = buffer;
        instance->XferError   = 0u;
        instance->NextAddress = command->Address;
        instance->DmaDone     = OSPI_FUNCTION_INACTIVE;
        instance->DmaWord     = OSPI_FUNCTION_INACTIVE;

        if( OSPI_COMMAND_USE_READ == commandUse )
        {
            instance->XferDir = OSPI_XFER_DIR_READ;
        }
        else
        {
            instance->XferDir = OSPI_XFER_DIR_WRITE;
        }

        if( OSPI_LINES_NONE != command->DataMode )
        {
            instance->Remaining = command->DataLength;
        }
        else
        {
            instance->Remaining = 0u;
        }

        if( ( OSPI_XFER_MODE_DMA == instance->Config.XferMode                 ) &&
            ( 0u                 == ( (uintptr_t)buffer % OSPI_WORD_BYTES )   ) &&
            ( 0u                 == ( command->DataLength % OSPI_WORD_BYTES ) )    )
        {
            /* The buffer and the length allow the word access of the DMA */
            instance->DmaWord = OSPI_FUNCTION_ACTIVE;
        }
        else
        {
            /* The DMA moves bytes, or the request is not served by the DMA */
        }

        OspiPriv_ProgramFrame( periphId, instance );
        OspiPriv_ClearFlags( periphId );
        instance->State = OSPI_STATE_BUSY;
        retState        = OspiPriv_StartChunk( periphId, instance );

        if( OSPI_REQUEST_OK != retState )
        {
            /* The request could not be started, the interface is stopped and idle */
            (void)OspiPriv_StopHardware( periphId, instance );
            instance->State = OSPI_STATE_IDLE;
        }
        else
        {
            /* The request is running */
        }
    }
    else
    {
        /* The request is refused before a register is written */
    }

    return ( retState );
}

/**
 * \brief Checks the request of the automatic status polling: the command (a read with one to four data bytes), the
 *        memory type (the regular-command protocol only), the match mode, the stop mode, the interval and the
 *        mask and match values against the number of the status bytes.
 *
 * \param instance   [in] : Instance data.
 * \param command    [in] : Command that reads the status.
 * \param pollConfig [in] : Polling request.
 *
 * \return OSPI_REQUEST_OK when the request is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckPollConfig( const ospi_InstanceData_t * const instance,
                                                     const ospi_Command_t * const command,
                                                     const ospi_PollConfig_t * const pollConfig )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    ospi_PollValue_t    fieldMask = OSPI_REG_MASK_ALL;

    retState = OspiPriv_CheckCommand( instance, command, OSPI_COMMAND_USE_POLL );

    if( ( OSPI_REQUEST_OK               == retState                          ) &&
        ( ( OSPI_MEMORY_HYPERBUS_MEMORY == instance->Config.Memory.Type ) ||
          ( OSPI_MEMORY_HYPERBUS_RAM    == instance->Config.Memory.Type )    )    )
    {
        /* The automatic polling is not available in the HyperBus protocol */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The memory type has the regular-command protocol */
    }

    if( ( OSPI_REQUEST_OK        == retState              ) &&
        ( OSPI_MATCH_CNT         >  pollConfig->MatchMode ) &&
        ( OSPI_POLL_STOP_CNT     >  pollConfig->AutoStop  ) &&
        ( 0u                     <  pollConfig->Interval  ) &&
        ( OSPI_POLL_INTERVAL_MAX >= pollConfig->Interval  )    )
    {
        if( OSPI_POLL_BYTES_MAX > command->DataLength )
        {
            /* The mask and the match value hold the bits of the status bytes that are read only */
            fieldMask = ( ( 1u << ( command->DataLength * OSPI_BITS_PER_BYTE ) ) - 1u );
        }
        else
        {
            /* Four status bytes use every bit */
            fieldMask = OSPI_REG_MASK_ALL;
        }

        if( ( 0u != ( pollConfig->Mask  & ~fieldMask ) ) ||
            ( 0u != ( pollConfig->Match & ~fieldMask ) )    )
        {
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The mask and the match value fit the status bytes */
        }

#if !defined(OSPI_LINE_XSPI)
        if( ( OSPI_MATCH_AND == pollConfig->MatchMode ) &&
            ( 0u             == pollConfig->Mask      )    )
        {
            /* Device errata ES0491 section 2.8 / ES0478 section 2.6 "Spurious interrupt in AND-match polling mode
             * with full data masking" (workaround: a mask other than 0) */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* At least one status bit is compared, or the OR match */
        }
#endif /* OSPI_LINE_XSPI */
    }
    else
    {
        /* A field of the request is not valid */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts the automatic status polling: the polling registers and the frame are written, the interrupts of
 *        the ISR and the DMA mode are enabled and the write of the instruction (or of the address) starts it.
 *
 * \param periphId   [in]     : Instance identification.
 * \param instance   [in/out] : Instance data.
 * \param command    [in]     : Command that reads the status (validated).
 * \param pollConfig [in]     : Polling request (validated).
 */
static void OspiPriv_StartPolling( ospi_PeriphId_t periphId,
                                   ospi_InstanceData_t * const instance,
                                   const ospi_Command_t * const command,
                                   const ospi_PollConfig_t * const pollConfig )
{
    const uint32_t crMask  = ( OCTOSPI_CR_FMODE | OCTOSPI_CR_PMM | OCTOSPI_CR_APMS | OCTOSPI_CR_FTHRES |
                               OCTOSPI_CR_DMAEN | OSPI_CR_IRQ_MASK );
    uint32_t       crValue = ( OSPI_FMODE_POLL << OCTOSPI_CR_FMODE_Pos );
    uint32_t       dlrValue = 0u;
    ospi_FlagState_t muxMode = OSPI_FLAG_INACTIVE;

    instance->Command       = *command;
    instance->Buffer        = OSPI_NULL_PTR;
    instance->Remaining     = 0u;
    instance->XferError     = 0u;
    instance->XferDir       = OSPI_XFER_DIR_READ;
    instance->NextAddress   = command->Address;
    instance->DmaDone       = OSPI_FUNCTION_INACTIVE;
    instance->DmaWord       = OSPI_FUNCTION_INACTIVE;
    instance->PollStop      = pollConfig->AutoStop;
    instance->PollTimeout   = pollConfig->TimeoutCycles;

    if( 0u != pollConfig->TimeoutCycles )
    {
        instance->PollTimeoutOn = OSPI_FUNCTION_ACTIVE;
    }
    else
    {
        /* The polling has no timeout */
        instance->PollTimeoutOn = OSPI_FUNCTION_INACTIVE;
    }

    if( OSPI_MATCH_OR == pollConfig->MatchMode )
    {
        crValue |= OCTOSPI_CR_PMM;
    }
    else
    {
        /* The AND match needs no bit */
    }

    if( OSPI_POLL_STOP_ON_MATCH == pollConfig->AutoStop )
    {
        crValue |= OCTOSPI_CR_APMS;
    }
    else
    {
        /* The polling continues after a match */
    }

    crValue |= ( OSPI_FTHRES_BYTE << OCTOSPI_CR_FTHRES_Pos );

    Ospi_Set_RegVal( periphId, OSPI_REG_CR, crMask, crValue );
    Ospi_Set_RegVal( periphId, OSPI_REG_PSMKR, OSPI_REG_MASK_ALL, pollConfig->Mask );
    Ospi_Set_RegVal( periphId, OSPI_REG_PSMAR, OSPI_REG_MASK_ALL, pollConfig->Match );
    Ospi_Set_RegVal( periphId, OSPI_REG_PIR, OSPI_REG_MASK_ALL, pollConfig->Interval );
    dlrValue = ( command->DataLength - 1u );
    muxMode  = OspiPriv_IsMultiplexed();

    if( ( 1u               == command->DataLength ) &&
        ( OSPI_FLAG_ACTIVE == muxMode             )    )
    {
        /* Device errata bug AB#2104: the polling with the I/O manager in the multiplexed mode may not get the port
         * when DLR is cleared; two bytes are read, the mask (PSMKR) keeps the second byte out of the comparison
         * because the mask is limited to the status bytes of the request */
        dlrValue = OSPI_POLL_DLR_TWO_BYTES;
    }
    else
    {
        /* The status length is not one byte or the instances are not multiplexed */
    }

    Ospi_Set_RegVal( periphId, OSPI_REG_DLR, OSPI_REG_MASK_ALL, dlrValue );
    Ospi_Set_RegVal( periphId,
                     OSPI_REG_TCR,
                     OSPI_REG_MASK_ALL,
                     OspiPriv_TcrOfCommand( &instance->Command, &instance->Config.Memory ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_CCR, OSPI_REG_MASK_ALL, OspiPriv_CcrOfCommand( &instance->Command ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_ABR, OSPI_REG_MASK_ALL, command->AlternateBytes );
    OspiPriv_ClearFlags( periphId );

    instance->State = OSPI_STATE_POLLING;

    if( OSPI_XFER_MODE_POLL != instance->Config.XferMode )
    {
        Ospi_Set_RegBit( periphId, OSPI_REG_CR, ( OCTOSPI_CR_SMIE | OCTOSPI_CR_TEIE ) );
    }
    else
    {
        /* The POLL mode is served by Ospi_Task, no interrupt */
    }

    Ospi_Set_RegVal( periphId, OSPI_REG_IR, OSPI_REG_MASK_ALL, command->Instruction );

    if( OSPI_LINES_NONE != command->AddressMode )
    {
        /* The write of the address starts the polling */
        Ospi_Set_RegVal( periphId, OSPI_REG_AR, OSPI_REG_MASK_ALL, command->Address );
    }
    else
    {
        /* The write of the instruction starts the polling */
    }
}


/**
 * \brief Checks the request of the memory-mapped mode: the read command, the write command (when the write
 *        access is active) and the timeout.
 *
 * \param instance     [in] : Instance data.
 * \param mappedConfig [in] : Request of the memory-mapped mode.
 *
 * \return OSPI_REQUEST_OK when the request is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckMappedConfig( const ospi_InstanceData_t * const instance,
                                                       const ospi_MappedConfig_t * const mappedConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

    if( ( OSPI_FUNCTION_ACTIVE    >= mappedConfig->WriteAccess   ) &&
        ( OSPI_MAPPED_TIMEOUT_MAX >= mappedConfig->TimeoutCycles )    )
    {
        retState = OspiPriv_CheckCommand( instance, &mappedConfig->ReadCommand, OSPI_COMMAND_USE_MAPPED_READ );
    }
    else
    {
        /* The write access state or the timeout is not valid */
        retState = OSPI_REQUEST_ERROR;
    }

    if( ( OSPI_REQUEST_OK      == retState                  ) &&
        ( OSPI_FUNCTION_ACTIVE == mappedConfig->WriteAccess )    )
    {
        retState = OspiPriv_CheckCommand( instance, &mappedConfig->WriteCommand, OSPI_COMMAND_USE_MAPPED_WRITE );
    }
    else
    {
        /* The write command is not used or the read command is not valid */
    }

    if( ( OSPI_REQUEST_OK                           == retState                                   ) &&
        ( OSPI_FUNCTION_ACTIVE                      == mappedConfig->WriteAccess                  ) &&
        ( mappedConfig->ReadCommand.HyperbusLatency != mappedConfig->WriteCommand.HyperbusLatency )    )
    {
        /* The HyperBus latency mode is one register for the read and the write access */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* The latency mode of the read and the write command is the same */
    }

    if( ( OSPI_REQUEST_OK           == retState                          ) &&
        ( OSPI_CLOCK_MODE_IDLE_HIGH == instance->Config.Memory.ClockMode )    )
    {
        /* Device errata bug AB#2096: in clock mode 3 a memory-mapped request one memory clock cycle after an access
         * to the 64 upper memory bytes may deadlock the interface; the accesses of the bus masters are not under
         * the control of the module, so the memory-mapped mode needs clock mode 0 */
        retState = OSPI_REQUEST_ERROR;
    }
    else
    {
        /* Clock mode 0 or the request is already refused */
    }

    return ( retState );
}


/**
 * \brief Starts the memory-mapped mode: the mode is selected first (the writes of the frame registers do not start
 *        a command then), the read and the write frame are written, and the mode is verified by the read-back.
 *
 * \note  Device errata bugs AB#2097 and AB#2102: the memory wrap instruction is not generated when DQS is disabled,
 *        and a linear read after a wrap transaction with the same start address bits is corrupted; the module does
 *        not use the wrapped read, the wrap registers (OCTOSPI_WPCCR, WPTCR, WPIR, WPABR) are never written (they
 *        have no identification in Ospi_Reg.h).
 *
 * \param periphId     [in]     : Instance identification.
 * \param instance     [in/out] : Instance data.
 * \param mappedConfig [in]     : Request of the memory-mapped mode (validated).
 *
 * \return OSPI_REQUEST_OK when the mode is active, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_StartMapped( ospi_PeriphId_t periphId,
                                                 ospi_InstanceData_t * const instance,
                                                 const ospi_MappedConfig_t * const mappedConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            crValue  = ( OSPI_FMODE_MAPPED << OCTOSPI_CR_FMODE_Pos );
    uint32_t            writeCcr = 0u;
    uint32_t            writeTcr = 0u;
    uint32_t            writeIr  = 0u;
    uint32_t            writeAbr = 0u;
    uint32_t            modeBack = 0u;
    const uint32_t      crMask   = ( OCTOSPI_CR_FMODE | OCTOSPI_CR_TCEN | OCTOSPI_CR_DMAEN | OSPI_CR_IRQ_MASK );

    if( 0u != mappedConfig->TimeoutCycles )
    {
        crValue |= OCTOSPI_CR_TCEN;
    }
    else
    {
        /* The chip select stays active between the accesses */
    }

    if( OSPI_FUNCTION_ACTIVE == mappedConfig->WriteAccess )
    {
        /* Device errata bug AB#2094: DQSE cleared in the write frame gives an error response to every
         * memory-mapped write, it is set also for the memories without a data strobe pin */
        writeCcr = ( OspiPriv_CcrOfCommand( &mappedConfig->WriteCommand ) | OCTOSPI_WCCR_DQSE );
        writeTcr = ( (uint32_t)mappedConfig->WriteCommand.DummyCycles << OCTOSPI_WTCR_DCYC_Pos );
        writeIr  = mappedConfig->WriteCommand.Instruction;
        writeAbr = mappedConfig->WriteCommand.AlternateBytes;
    }
    else
    {
        /* No write command: the write frame has no data phase, a write access ends with a bus error */
        writeCcr = 0u;
    }

    instance->Command = mappedConfig->ReadCommand;

    Ospi_Set_RegVal( periphId, OSPI_REG_CR, crMask, crValue );
    Ospi_Set_RegVal( periphId, OSPI_REG_LPTR, OCTOSPI_LPTR_TIMEOUT, mappedConfig->TimeoutCycles );
    Ospi_Set_RegVal( periphId,
                     OSPI_REG_TCR,
                     OSPI_REG_MASK_ALL,
                     OspiPriv_TcrOfCommand( &instance->Command, &instance->Config.Memory ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_CCR, OSPI_REG_MASK_ALL, OspiPriv_CcrOfCommand( &instance->Command ) );
    Ospi_Set_RegVal( periphId, OSPI_REG_ABR, OSPI_REG_MASK_ALL, instance->Command.AlternateBytes );
    Ospi_Set_RegVal( periphId, OSPI_REG_IR, OSPI_REG_MASK_ALL, instance->Command.Instruction );
    Ospi_Set_RegVal( periphId, OSPI_REG_WTCR, OSPI_REG_MASK_ALL, writeTcr );
    Ospi_Set_RegVal( periphId, OSPI_REG_WCCR, OSPI_REG_MASK_ALL, writeCcr );
    Ospi_Set_RegVal( periphId, OSPI_REG_WABR, OSPI_REG_MASK_ALL, writeAbr );
    Ospi_Set_RegVal( periphId, OSPI_REG_WIR, OSPI_REG_MASK_ALL, writeIr );
    OspiPriv_SetHyperLatency( periphId, instance, &instance->Command );
    OspiPriv_ClearFlags( periphId );

    /* Synchronization barrier between the end of the configuration and the first memory-mapped access */
    __DSB();
    __ISB();

    modeBack = Ospi_Get_RegVal( periphId, OSPI_REG_CR, OCTOSPI_CR_FMODE );

    if( ( OSPI_FMODE_MAPPED << OCTOSPI_CR_FMODE_Pos ) == modeBack )
    {
        instance->XferError = 0u;
        instance->State     = OSPI_STATE_MEMORY_MAPPED;
        retState            = OSPI_REQUEST_OK;
    }
    else
    {
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}

#if defined(OSPI_LINE_XSPI)
/**
 * \brief Ends the tuning of an instance (STM32H7R / STM32H7S: no delay block, the automatic calibration of the
 *        high-speed interface stays in place).
 *
 * \param periphId [in]     : Instance identification (not used).
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_DropTuning( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    (void)periphId;
    instance->TuningActive = OSPI_FUNCTION_INACTIVE;
}


/**
 * \brief Runs the calibration of the high-speed interface of the XSPI (RM0477 24.4.19): the prescaler is written
 *        again with its own value while the interface is idle, which enables a new automatic calibration of the DLL
 *        for the current memory clock at the next transfer (the delay of a quarter cycle on the DQS / data), then
 *        the test of the application reads the memory once and has to pass. The phase range of the tuning
 *        configuration is not used: the hardware selects the delay. Memories without DQS are sampled with the
 *        delay of the DLL master (XSPI_CALMR), which the module does not tune.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data (the interface is idle, the test of the application is configured).
 *
 * \return OSPI_REQUEST_OK when the test of the application passes after the calibration, otherwise
 *         OSPI_REQUEST_ERROR (the memory clock has to be lowered).
 */
static ospi_RequestState_t OspiPriv_RunTuning( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t retState   = OSPI_REQUEST_ERROR;
    ospi_TestResult_t   testResult = OSPI_TEST_FAIL;
    const uint32_t      prescaler  = Ospi_Get_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER );

    Ospi_Set_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER, prescaler );
    instance->TuningActive = OSPI_FUNCTION_ACTIVE;

    testResult = instance->Config.Tuning.TestCallback( instance->Config.PeriphId );

    if( OSPI_TEST_PASS == testResult )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* The memory is not read correctly at this clock */
        OspiPriv_DropTuning( periphId, instance );
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}
#else
/**
 * \brief Ends the tuning of an instance: the delay block of the instance is released and bypassed in the sampling path.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_DropTuning( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    (void)Dlyb_Deinit( ospi_DlybPeriph[periphId] );
    Ospi_Set_RegBit( periphId, OSPI_REG_DCR1, OSPI_DCR1_DELAY_BYPASS );
    instance->TuningActive = OSPI_FUNCTION_INACTIVE;
}


/**
 * \brief Test function the delay block calls at every tried phase: it calls the test of the application.
 *
 * \param context [in] : Instance data of the instance that is tuned.
 *
 * \return DLYB_TEST_PASS when the test of the application passes, otherwise DLYB_TEST_FAIL.
 */
static dlyb_TestResult_t OspiPriv_TuningTest( void * context )
{
    const ospi_InstanceData_t * const instance   = (const ospi_InstanceData_t *)context;
    dlyb_TestResult_t                 dlybResult = DLYB_TEST_FAIL;
    ospi_TestResult_t                 testResult = OSPI_TEST_FAIL;

    if( ( OSPI_NULL_PTR != instance                             ) &&
        ( OSPI_NULL_PTR != instance->Config.Tuning.TestCallback )    )
    {
        testResult = instance->Config.Tuning.TestCallback( instance->Config.PeriphId );
    }
    else
    {
        /* No test of the application, the phase does not pass */
        testResult = OSPI_TEST_FAIL;
    }

    if( OSPI_TEST_PASS == testResult )
    {
        dlybResult = DLYB_TEST_PASS;
    }
    else
    {
        dlybResult = DLYB_TEST_FAIL;
    }

    return ( dlybResult );
}


/**
 * \brief Runs the tuning of the sampling with the delay block: the former tuning is released, the delay block is
 *        enabled and calibrated for the kernel clock, put into the sampling path and the phases of the range
 *        of the configuration are tried with the test of the application; the middle of the longest window that
 *        passes is selected. A failure leaves the delay block released and bypassed.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data (the interface is idle).
 *
 * \return OSPI_REQUEST_OK when a window of at least the minimum width passed and its middle phase is applied,
 *         otherwise OSPI_REQUEST_ERROR (an empty window asks for a lower memory clock).
 */
static ospi_RequestState_t OspiPriv_RunTuning( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    ospi_RequestState_t  retState     = OSPI_REQUEST_ERROR;
    dlyb_RequestState_t  dlybState    = DLYB_REQUEST_ERROR;
    dlyb_PeriphId_t      dlybId       = ospi_DlybPeriph[periphId];
    dlyb_Config_t        dlybConfig;
    dlyb_TuningConfig_t  tuningConfig;
    dlyb_TuningResult_t  tuningResult;
    dlyb_UnitCnt_t       unitCount    = 0u;

    if( OSPI_FUNCTION_ACTIVE == instance->TuningActive )
    {
        /* A former tuning is released first */
        OspiPriv_DropTuning( periphId, instance );
    }
    else
    {
        /* The delay block is not in use */
        Ospi_Set_RegBit( periphId, OSPI_REG_DCR1, OSPI_DCR1_DELAY_BYPASS );
    }

    dlybState = Dlyb_Get_DefaultConfig( &dlybConfig );

    if( DLYB_REQUEST_OK == dlybState )
    {
        dlybConfig.PeriphId      = dlybId;
        dlybConfig.InputClockHz  = instance->KernelClk;
        dlybConfig.StartPhase    = instance->Config.Tuning.FirstPhase;
        dlybState                = Dlyb_Init( &dlybConfig );
    }
    else
    {
        /* The default configuration of the delay block is not available */
    }

    if( DLYB_REQUEST_OK == dlybState )
    {
        dlybState = Dlyb_Set_LengthDetect( dlybId, &unitCount );
    }
    else
    {
        /* The delay block could not be enabled */
    }

    if( DLYB_REQUEST_OK == dlybState )
    {
        /* The delay block is calibrated, it is put into the sampling path for the tuning */
        Ospi_Reset_RegBit( periphId, OSPI_REG_DCR1, OSPI_DCR1_DELAY_BYPASS );
        instance->TuningActive = OSPI_FUNCTION_ACTIVE;

        tuningConfig.TestCallback   = OspiPriv_TuningTest;
        tuningConfig.Context        = instance;
        tuningConfig.FirstPhase     = instance->Config.Tuning.FirstPhase;
        tuningConfig.LastPhase      = instance->Config.Tuning.LastPhase;
        tuningConfig.MinWindowWidth = instance->Config.Tuning.MinWindowWidth;
        dlybState                   = Dlyb_Set_Tuning( dlybId, &tuningConfig, &tuningResult );
    }
    else
    {
        /* The length detection failed (the clock is outside of the range of the delay block) */
    }

    if( DLYB_REQUEST_OK == dlybState )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* No phase passes or the calibration failed: the delay block is released and bypassed */
        OspiPriv_DropTuning( periphId, instance );
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}
#endif /* OSPI_LINE_XSPI */

#endif /* OSPI_LINE_HAS_PERIPH_1 */

#if defined(OSPI_LINE_HAS_PERIPH_1)

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Configures one pin of the interface as an alternate function pin (very high speed, push-pull).
 *
 * \param pinCode [in] : Encoded pin value (a pin item of Ospi_Pins.h).
 * \param pinPull [in] : Pull resistor of the pin.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR when the Gpio module rejects the configuration.
 */
static ospi_RequestState_t OspiPriv_InitAltFuncGpio( uint32_t pinCode, gpio_PinPullCfg_t pinPull )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    gpio_RequestState_t gpioState = GPIO_REQUEST_ERROR;
    gpio_Config_t       gpioConfig;

    gpioConfig.PortId         = (gpio_PortId_t)OSPI_BIT_MASK_DECODE_PORT( pinCode );
    gpioConfig.PinId          = (gpio_PinId_t)OSPI_BIT_MASK_DECODE_PIN( pinCode );
    gpioConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    gpioConfig.PinPull        = pinPull;
    gpioConfig.PinSpeed       = GPIO_PIN_SPEED_VERY_HIGH;
    gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    gpioConfig.PinAltFunction = (gpio_AltFunction_t)OSPI_BIT_MASK_DECODE_AF( pinCode );
    gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;
    gpioState                 = Gpio_Init( &gpioConfig );

    if( GPIO_REQUEST_OK == gpioState )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* Gpio rejected the configuration */
        retState = OSPI_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures the pins of the configuration (the clock, the chip select, the data pins and the optional
 *        inverted clock and data strobe).
 *
 * \param ospiConfig [in] : Configuration (validated).
 *
 * \return OSPI_REQUEST_OK when every used pin is configured, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_InitPins( const ospi_Config_t * const ospiConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_OK;

    retState = Ospi_InitClkGpio( ospiConfig->ClkPin );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = Ospi_InitNcsGpio( ospiConfig->NcsPin );
    }
    else
    {
        /* The clock pin could not be configured */
    }

    if( ( OSPI_REQUEST_OK      == retState            ) &&
        ( OSPI_NCLK_PIN_UNUSED != ospiConfig->NclkPin )    )
    {
        retState = Ospi_InitNclkGpio( ospiConfig->NclkPin );
    }
    else
    {
        /* The inverted clock is not used */
    }

    if( ( OSPI_REQUEST_OK     == retState           ) &&
        ( OSPI_DQS_PIN_UNUSED != ospiConfig->DqsPin )    )
    {
        retState = Ospi_InitDqsGpio( ospiConfig->DqsPin );
    }
    else
    {
        /* The data strobe is not used */
    }

    for( uint32_t idx = 0u;
         ( OSPI_DATA_LINE_CNT > idx       ) &&
         ( OSPI_REQUEST_OK    == retState );
         idx++ )
    {
        if( OSPI_DATA_PIN_UNUSED != ospiConfig->DataPin[idx] )
        {
            retState = Ospi_InitDataGpio( ospiConfig->DataPin[idx] );
        }
        else
        {
            /* The data pin is not used */
        }
    }

    return ( retState );
}


/**
 * \brief Checks a configuration: the instance, the kernel clock source, the transfer mode, the DMA, the chip
 *        select, the memory description and the pins.
 *
 * \param ospiConfig [in]  : Configuration to check.
 * \param maxLines   [out] : Pointer receiving the highest number of lines the data pins allow.
 *
 * \return OSPI_REQUEST_OK when the configuration is valid, otherwise OSPI_REQUEST_ERROR.
 */
static ospi_RequestState_t OspiPriv_CheckConfig( const ospi_Config_t * const ospiConfig,
                                                 ospi_Lines_t * const maxLines )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    uint32_t            srcPeriph = OSPI_PERIPH_CNT;
    uint32_t            srcId     = OSPI_CLK_SRC_ID_CNT;
    ospi_FlagState_t    dmaValid  = OSPI_FLAG_ACTIVE;
    ospi_FlagState_t    csValid   = OSPI_FLAG_ACTIVE;
    ospi_FlagState_t    hyperType = OSPI_FLAG_INACTIVE;

    if( ( OSPI_NULL_PTR       != ospiConfig           ) &&
        ( OSPI_PERIPH_CNT     >  ospiConfig->PeriphId ) &&
        ( OSPI_XFER_MODE_CNT  >  ospiConfig->XferMode ) &&
        ( OSPI_CLK_SRC_UNUSED != ospiConfig->ClkSrc   )    )
    {
        srcPeriph = OSPI_CLK_SRC_DECODE_PERIPH( (uint32_t)ospiConfig->ClkSrc );
        srcId     = OSPI_CLK_SRC_DECODE_SOURCE( (uint32_t)ospiConfig->ClkSrc );

        if( ( (uint32_t)ospiConfig->PeriphId == srcPeriph ) &&
            ( OSPI_CLK_SRC_ID_CNT            >  srcId     )    )
        {
            retState = OSPI_REQUEST_OK;
        }
        else
        {
            /* The kernel clock source belongs to another instance */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid parameter */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        if( OSPI_XFER_MODE_DMA == ospiConfig->XferMode )
        {
#if defined(OSPI_LINE_XSPI)
            /* The XSPI1 / XSPI2 requests exist on HPDMA1 only (RM0477 HPDMA1 request table) */
            if( ( OSPI_DMA_PERIPH_2     == ospiConfig->DmaPeriphId  ) &&
                ( OSPI_DMA_CHANNEL_CNT  >  ospiConfig->DmaChannelId ) &&
                ( OSPI_DMA_PRIORITY_CNT >  ospiConfig->DmaPriority  )    )
            {
                dmaValid = OSPI_FLAG_ACTIVE;
            }
            else
            {
                /* Not HPDMA1, or the DMA channel or priority is not in the list */
                dmaValid = OSPI_FLAG_INACTIVE;
            }
#else
            /* The OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3 has MDMA requests only (no DMA / BDMA request) */
            dmaValid = OSPI_FLAG_INACTIVE;
#endif /* OSPI_LINE_XSPI */
        }
        else
        {
            /* The DMA is not used */
            dmaValid = OSPI_FLAG_ACTIVE;
        }

#if defined(OCTOSPI_CR_CSSEL)
        if( OSPI_CHIP_SELECT_CNT > ospiConfig->ChipSelect )
        {
            csValid = OSPI_FLAG_ACTIVE;
        }
        else
        {
            csValid = OSPI_FLAG_INACTIVE;
        }
#else
        if( OSPI_CHIP_SELECT_1 == ospiConfig->ChipSelect )
        {
            /* The device line has the chip select output NCS1 only */
            csValid = OSPI_FLAG_ACTIVE;
        }
        else
        {
            csValid = OSPI_FLAG_INACTIVE;
        }
#endif /* OCTOSPI_CR_CSSEL */

        if( ( OSPI_FLAG_ACTIVE == dmaValid ) &&
            ( OSPI_FLAG_ACTIVE == csValid  )    )
        {
            retState = OspiPriv_CheckMemoryConfig( &ospiConfig->Memory );
        }
        else
        {
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* The kernel clock source or a parameter is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckPins( ospiConfig, maxLines );
    }
    else
    {
        /* The memory description or a parameter is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        hyperType = OspiPriv_IsHyperBus( &ospiConfig->Memory );

        if( ( OSPI_FLAG_ACTIVE      == hyperType               ) &&
            ( ( OSPI_DQS_PIN_UNUSED == ospiConfig->DqsPin ) ||
              ( OSPI_LINES_8        != *maxLines          )    )    )
        {
            /* A HyperBus memory needs the data strobe pin and the eight data pins */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The pins suit the memory type */
        }

        if( ( OSPI_FUNCTION_ACTIVE == ospiConfig->Memory.DualQuad ) &&
            ( OSPI_LINES_8         != *maxLines                   )    )
        {
            /* The dual-quad configuration uses IO0 .. IO7 */
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The pins suit the dual-quad configuration or it is not used */
        }
    }
    else
    {
        /* The configuration is not valid */
    }

    return ( retState );
}


/**
 * \brief Releases an instance: the interrupts are disabled, the interface is disabled, the interrupt line and
 *        the clock of the instance are switched off.
 *
 * \param periphId [in]     : Instance identification.
 * \param instance [in/out] : Instance data.
 */
static void OspiPriv_Release( ospi_PeriphId_t periphId, ospi_InstanceData_t * const instance )
{
    const uint32_t srcId = OSPI_CLK_SRC_DECODE_SOURCE( (uint32_t)instance->Config.ClkSrc );

    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OSPI_CR_IRQ_MASK );

#if defined(OSPI_LINE_XSPI)
    if( OSPI_XFER_MODE_DMA == instance->Config.XferMode )
    {
        (void)Gpdma_Set_ChannelInactive( (gpdma_PeriphId_t)instance->Config.DmaPeriphId,
                                         (gpdma_ChannelId_t)instance->Config.DmaChannelId );
    }
    else
    {
        /* No DMA channel in the POLL and ISR modes */
    }
#endif /* OSPI_LINE_XSPI */

    (void)Ospi_Reg_Set_Disable( periphId );
    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_DMAEN );

    if( OSPI_FUNCTION_ACTIVE == instance->TuningActive )
    {
        OspiPriv_DropTuning( periphId, instance );
    }
    else
    {
        /* The delay block is not in use */
    }

    if( OSPI_XFER_MODE_POLL != instance->Config.XferMode )
    {
        (void)Nvic_Set_PeriphIrq_Inactive( ospi_IrqLine[periphId] );
    }
    else
    {
        /* The interrupt line is not used in the POLL mode */
    }

    (void)Rcc_Set_PeriphInactive( ospi_KernelClkPeriph[periphId][srcId] );

    instance->Initialized = OSPI_FUNCTION_INACTIVE;
    instance->State       = OSPI_STATE_IDLE;
    instance->Remaining   = 0u;
}


/**
 * \brief Starts an instance: the clock, the pins, the device configuration, the interrupt and the enable
 *        bit; the result is verified by the read-back.
 *
 * \param ospiConfig [in]     : Configuration (validated).
 * \param instance   [in/out] : Instance data.
 * \param maxLines   [in]     : Highest number of lines the data pins allow.
 *
 * \return OSPI_REQUEST_OK when the instance is running, otherwise OSPI_REQUEST_ERROR (the instance is released).
 */
static ospi_RequestState_t OspiPriv_StartInstance( const ospi_Config_t * const ospiConfig,
                                                   ospi_InstanceData_t * const instance,
                                                   ospi_Lines_t maxLines )
{
    ospi_RequestState_t retState  = OSPI_REQUEST_ERROR;
    nvic_RequestState_t nvicState = NVIC_REQUEST_ERROR;
    rcc_RequestState_t  rccState  = RCC_REQUEST_ERROR;
    const ospi_PeriphId_t periphId = ospiConfig->PeriphId;
    const uint32_t      srcId     = OSPI_CLK_SRC_DECODE_SOURCE( (uint32_t)ospiConfig->ClkSrc );
    uint32_t            enableBit = 0u;

    instance->Config       = *ospiConfig;
    instance->MaxLines     = maxLines;
    instance->State        = OSPI_STATE_IDLE;
    instance->XferError    = 0u;
    instance->Remaining    = 0u;
    instance->PollTimeout  = 0u;
    instance->DmaDone      = OSPI_FUNCTION_INACTIVE;
    instance->DmaWord      = OSPI_FUNCTION_INACTIVE;
    instance->TuningActive = OSPI_FUNCTION_INACTIVE;
    instance->Initialized  = OSPI_FUNCTION_ACTIVE;

    rccState = Rcc_Set_PeriphActive( ospi_KernelClkPeriph[periphId][srcId] );

    if( RCC_REQUEST_OK == rccState )
    {
        retState = OspiPriv_ReadKernelClock( instance );
    }
    else
    {
        /* The clock of the instance could not be enabled */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_InitPins( ospiConfig );
    }
    else
    {
        /* The kernel clock is not available */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        /* The interface is disabled and set to the idle state while the device configuration is written */
        retState = Ospi_Reg_Set_Disable( periphId );
    }
    else
    {
        /* A pin could not be configured */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        Ospi_Set_RegVal( periphId,
                         OSPI_REG_CR,
                         OSPI_REG_MASK_ALL,
                         ( OSPI_FMODE_INDIRECT_WRITE << OCTOSPI_CR_FMODE_Pos ) );
        retState = OspiPriv_ApplyMemoryConfig( periphId, instance, &ospiConfig->Memory );
    }
    else
    {
        /* The interface did not become idle */
    }

#if defined(OCTOSPI_CR_CSSEL)
    if( OSPI_REQUEST_OK == retState )
    {
        Ospi_Set_RegVal( periphId,
                         OSPI_REG_CR,
                         OCTOSPI_CR_CSSEL,
                         ( (uint32_t)ospiConfig->ChipSelect << OCTOSPI_CR_CSSEL_Pos ) );
    }
    else
    {
        /* The device configuration could not be written */
    }
#endif /* OCTOSPI_CR_CSSEL */

    if( OSPI_REQUEST_OK == retState )
    {
        Ospi_Set_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_EN );
        enableBit = Ospi_Get_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_EN );

        if( OCTOSPI_CR_EN != enableBit )
        {
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The interface is enabled */
        }
    }
    else
    {
        /* The device configuration is not valid */
    }

    if( ( OSPI_REQUEST_OK     == retState             ) &&
        ( OSPI_XFER_MODE_POLL != ospiConfig->XferMode )    )
    {
        nvicState = Nvic_Set_PeriphIrq_Handler( ospi_IrqLine[periphId], ospi_IsrHandler[periphId] );

        if( NVIC_REQUEST_OK == nvicState )
        {
            nvicState = Nvic_Set_PeriphIrq_Prio( ospi_IrqLine[periphId], ospiConfig->IrqPriority );
        }
        else
        {
            /* The handler could not be set */
        }

        if( NVIC_REQUEST_OK == nvicState )
        {
            nvicState = Nvic_Set_PeriphIrq_Active( ospi_IrqLine[periphId] );
        }
        else
        {
            /* The priority could not be set */
        }

        if( NVIC_REQUEST_OK != nvicState )
        {
            retState = OSPI_REQUEST_ERROR;
        }
        else
        {
            /* The interrupt line is active */
        }
    }
    else
    {
        /* The POLL mode uses no interrupt line, or the start failed before */
    }

    if( OSPI_REQUEST_OK != retState )
    {
        /* The instance is released again */
        OspiPriv_Release( periphId, instance );
    }
    else
    {
        /* The instance is running */
    }

    return ( retState );
}

#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Returns the module version.
 *
 * \return Module version.
 */
ospi_ModuleVersion_t Ospi_Get_ModuleVersion( void )
{
    ospi_ModuleVersion_t version =
    {
        .Major = OSPI_VERSION_MAJOR,
        .Minor = OSPI_VERSION_MINOR,
        .Patch = OSPI_VERSION_PATCH,
    };

    return ( version );
}


/**
 * \brief Fills a configuration structure with safe default values (the first instance, the HCLK kernel
 *        clock, a 25 MHz standard memory of 1 MiB, the POLL mode, no pins, no callbacks).
 *
 * \param ospiConfig [out] : Pointer to the configuration structure.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter.
 */
ospi_RequestState_t Ospi_Get_DefaultConfig( ospi_Config_t * const ospiConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_NULL_PTR != ospiConfig )
    {
        ospiConfig->PeriphId                         = OSPI_PERIPH_1;
        ospiConfig->ClkSrc                           = OSPI_CLK_SRC_OSPI1_HCLK;
        ospiConfig->XferMode                         = OSPI_XFER_MODE_POLL;
        ospiConfig->ChipSelect                       = OSPI_CHIP_SELECT_1;
        ospiConfig->Memory.Type                      = OSPI_MEMORY_STANDARD;
        ospiConfig->Memory.SizeBytes                 = OSPI_DEFAULT_MEMORY_SIZE_BYTES;
        ospiConfig->Memory.ClkFreq                   = OSPI_DEFAULT_CLK_FREQ_HZ;
        ospiConfig->Memory.ClockMode                 = OSPI_CLOCK_MODE_IDLE_LOW;
        ospiConfig->Memory.FreeRunningClk            = OSPI_FUNCTION_INACTIVE;
        ospiConfig->Memory.SamplingShift             = OSPI_FUNCTION_INACTIVE;
        ospiConfig->Memory.HoldDelay                 = OSPI_FUNCTION_INACTIVE;
        ospiConfig->Memory.CsHighTime                = OSPI_CS_HIGH_TIME_MIN;
        ospiConfig->Memory.MaxTransferBytes          = 0u;
        ospiConfig->Memory.RefreshCycles             = 0u;
        ospiConfig->Memory.DualQuad                  = OSPI_FUNCTION_INACTIVE;
        ospiConfig->Memory.HyperAccessCycles         = 0u;
        ospiConfig->Memory.HyperRecoveryCycles       = 0u;
        ospiConfig->Memory.HyperWriteZeroLatency     = OSPI_FUNCTION_INACTIVE;
#if defined(OSPI_LINE_XSPI)
        ospiConfig->DmaPeriphId                      = OSPI_DMA_PERIPH_2;
#else
        ospiConfig->DmaPeriphId                      = OSPI_DMA_PERIPH_1;
#endif /* OSPI_LINE_XSPI */
        ospiConfig->DmaChannelId                     = OSPI_DMA_CHANNEL_0;
        ospiConfig->DmaPriority                      = OSPI_DMA_PRIORITY_MEDIUM;
        ospiConfig->IrqPriority                      = 0u;
        ospiConfig->ClkPin                           = OSPI_CLK_PIN_UNUSED;
        ospiConfig->NclkPin                          = OSPI_NCLK_PIN_UNUSED;
        ospiConfig->NcsPin                           = OSPI_NCS_PIN_UNUSED;
        ospiConfig->DqsPin                           = OSPI_DQS_PIN_UNUSED;

        for( uint32_t idx = 0u;
             ( OSPI_DATA_LINE_CNT > idx );
             idx++ )
        {
            ospiConfig->DataPin[idx] = OSPI_DATA_PIN_UNUSED;
        }

        ospiConfig->Tuning.TestCallback              = OSPI_NULL_PTR;
        ospiConfig->Tuning.FirstPhase                = 0u;
        ospiConfig->Tuning.LastPhase                 = 0u;
        ospiConfig->Tuning.MinWindowWidth            = 0u;
        ospiConfig->XferCompleteCallback             = OSPI_NULL_PTR;
        ospiConfig->PollCallback                     = OSPI_NULL_PTR;
        ospiConfig->ErrorCallback                    = OSPI_NULL_PTR;
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)ospiConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Initializes one OCTOSPI instance: the kernel clock and the clock of the instance, the pins, the memory
 *        description and the clock of the memory, the interrupt line (ISR and DMA mode) and the enable bit. The
 *        interface is left idle, the registers are verified by the read-back.
 *
 * \param ospiConfig [in] : Pointer to the configuration structure.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (an invalid configuration is rejected before
 *         a register is written, a failure of the hardware deinitializes the instance).
 */
ospi_RequestState_t Ospi_Init( const ospi_Config_t * const ospiConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;
    ospi_Lines_t          maxLines = OSPI_LINES_NONE;

    retState = OspiPriv_CheckConfig( ospiConfig, &maxLines );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_InstanceOfPeriph( ospiConfig->PeriphId, &instance );
    }
    else
    {
        /* The configuration is not valid */
    }

    if( ( OSPI_REQUEST_OK        == retState              ) &&
        ( OSPI_FUNCTION_INACTIVE == instance->Initialized )    )
    {
        retState = OspiPriv_StartInstance( ospiConfig, instance, maxLines );
    }
    else
    {
        /* The instance is invalid or already initialized */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)ospiConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Deinitializes one OCTOSPI instance: the running request is aborted, the interface is disabled and the
 *        interrupt line and the clock of the instance are switched off.
 *
 * \param periphId [in] : Instance identification.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid or uninitialized instance.
 */
ospi_RequestState_t Ospi_Deinit( ospi_PeriphId_t periphId )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        OspiPriv_Release( periphId, instance );
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Serves the requests of the POLL mode (the data movement, the end of the requests, the matches of the
 *        polling) and counts the timeout of the automatic polling of every mode. The instances of the ISR and the
 *        DMA mode are otherwise served by the interrupts. Call it cyclically.
 */
void Ospi_Task( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    for( uint32_t idx = 0u;
         ( OSPI_PERIPH_CNT > idx );
         idx++ )
    {
        if( OSPI_FUNCTION_ACTIVE == ospi_Instance[idx].Initialized )
        {
            if( OSPI_XFER_MODE_POLL == ospi_Instance[idx].Config.XferMode )
            {
                OspiPriv_Service( (ospi_PeriphId_t)idx );
            }
            else
            {
                /* The instance is served by the interrupts */
            }

            OspiPriv_PollTimeoutTick( (ospi_PeriphId_t)idx, &ospi_Instance[idx] );
        }
        else
        {
            /* The instance is not initialized */
        }
    }
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return;
}


/**
 * \brief Sets the memory clock: the prescaler is calculated from the kernel clock for the highest frequency that
 *        does not exceed the required one, the achieved frequency is read back with Ospi_Get_ClkFreq.
 *
 * \param periphId [in] : Instance identification.
 * \param clkFreq  [in] : Required memory clock in Hz.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter, a frequency the prescaler
 *         cannot reach, an uninitialized instance or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_ClkFreq( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t clkFreq )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance  = OSPI_NULL_PTR;
    ospi_Frequency_Hz_t   achieved  = 0u;
    uint32_t              prescaler = 0u;
    uint32_t              readBack  = 0u;

    retState = OspiPriv_GetIdleInstance( periphId, &instance );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_ReadKernelClock( instance );
    }
    else
    {
        /* The instance is invalid, not initialized or not idle */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_PrescalerOfFreq( instance->KernelClk, clkFreq, &prescaler, &achieved );
    }
    else
    {
        /* The kernel clock is not available */
    }

    if( ( OSPI_REQUEST_OK      == retState               ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->TuningActive ) &&
        ( achieved             != instance->ClkFreq      )    )
    {
        /* The calibration of the delay block is valid for the clock it was made at */
        OspiPriv_DropTuning( periphId, instance );
    }
    else
    {
        /* No tuning is active or the memory clock does not change */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        Ospi_Set_RegVal( periphId,
                         OSPI_REG_DCR2,
                         OCTOSPI_DCR2_PRESCALER,
                         ( prescaler << OCTOSPI_DCR2_PRESCALER_Pos ) );
        readBack = Ospi_Get_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER );

        if( ( prescaler << OCTOSPI_DCR2_PRESCALER_Pos ) == readBack )
        {
            instance->ClkFreq            = achieved;
            instance->Config.Memory.ClkFreq = clkFreq;
        }
        else
        {
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* The frequency cannot be reached */
    }
#else
    (void)periphId;
    (void)clkFreq;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Reads the memory clock the prescaler of the interface gives (the register is read back).
 *
 * \param periphId [in]  : Instance identification.
 * \param clkFreq  [out] : Pointer receiving the memory clock in Hz.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_ClkFreq( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t * const clkFreq )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance  = OSPI_NULL_PTR;
    uint32_t              prescaler = 0u;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != clkFreq               ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        prescaler = Ospi_Get_RegVal( periphId, OSPI_REG_DCR2, OCTOSPI_DCR2_PRESCALER );
        prescaler = ( prescaler >> OCTOSPI_DCR2_PRESCALER_Pos );
        *clkFreq  = ( instance->KernelClk / ( prescaler + 1u ) );
        retState  = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)clkFreq;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Sets the description of the memory and of the bus (the interface is idle): the memory type, the size,
 *        the clock, the chip select timing and the dual-quad configuration. An invalid description is
 *        rejected before a register is written.
 *
 * \param periphId     [in] : Instance identification.
 * \param memoryConfig [in] : Memory description.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid description, an uninitialized instance
 *         or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_MemoryConfig( ospi_PeriphId_t periphId, const ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_CheckMemoryConfig( memoryConfig );

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_GetIdleInstance( periphId, &instance );
    }
    else
    {
        /* The memory description is not valid */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_ReadKernelClock( instance );
    }
    else
    {
        /* The instance is invalid, not initialized or not idle */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_ApplyMemoryConfig( periphId, instance, memoryConfig );
    }
    else
    {
        /* The kernel clock is not available */
    }
#else
    (void)periphId;
    (void)memoryConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Reads the description of the memory and of the bus the instance is configured with.
 *
 * \param periphId     [in]  : Instance identification.
 * \param memoryConfig [out] : Pointer receiving the memory description.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_MemoryConfig( ospi_PeriphId_t periphId, ospi_MemoryConfig_t * const memoryConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != memoryConfig          ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        *memoryConfig = instance->Config.Memory;
        retState      = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)memoryConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Tunes the sampling of the data with the delay block (the Dlyb module) for the memory clock of the
 *        instance: the delay block is calibrated, the phases of the tuning configuration are tried with the test
 *        of the application (the test reads the memory in the fast mode and compares it with a known pattern) and
 *        the middle of the longest passing window is selected. The tuning is dropped when the memory clock
 *        changes: it is run again after Ospi_Set_ClkFreq.
 *
 * \param periphId [in] : Instance identification.
 *
 * \return OSPI_REQUEST_OK when a window of at least the minimum width passed and its middle phase is applied,
 *         OSPI_REQUEST_ERROR when no test is configured, for an uninitialized instance or an interface that is
 *         not idle, when the length detection fails or when no window passes (the memory clock has to be lowered,
 *         the delay block is bypassed then).
 */
ospi_RequestState_t Ospi_Set_Tuning( ospi_PeriphId_t periphId )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_GetIdleInstance( periphId, &instance );

    if( ( OSPI_REQUEST_OK                    == retState                             ) &&
        ( OSPI_NULL_PTR                      != instance->Config.Tuning.TestCallback ) &&
        ( instance->Config.Tuning.FirstPhase <= instance->Config.Tuning.LastPhase    )    )
    {
        retState = OspiPriv_RunTuning( periphId, instance );
    }
    else
    {
        /* The instance is not idle or the tuning is not configured */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Starts a command without a data phase (the instruction, the address and the alternate bytes only) in the
 *        indirect mode and returns at once; the complete callback reports the end.
 *
 * \param periphId [in] : Instance identification.
 * \param command  [in] : Command, it is checked before the first register write.
 *
 * \return OSPI_REQUEST_OK when the command is started, OSPI_REQUEST_ERROR for an invalid command (also a command
 *         with a data phase), an uninitialized instance or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_Command( ospi_PeriphId_t periphId, const ospi_Command_t * const command )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( ( OSPI_NULL_PTR   != command           ) &&
        ( OSPI_LINES_NONE == command->DataMode )    )
    {
        retState = OspiPriv_StartCommand( periphId, command, OSPI_COMMAND_USE_WRITE, OSPI_NULL_PTR );
    }
    else
    {
        /* Invalid parameter or a data phase that needs Ospi_Set_Read / Ospi_Set_Write */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)command;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Starts a read command in the indirect mode and returns at once; the data move in the DMA or the ISR mode
 *        (or are served by Ospi_Task in the POLL mode) and the complete callback reports the end.
 *
 * \param periphId [in]  : Instance identification.
 * \param command  [in]  : Command with a data phase, it is checked before the first register write.
 * \param buffer   [out] : Buffer for the data (command->DataLength bytes), it must stay valid until the end.
 *
 * \return OSPI_REQUEST_OK when the read is started, OSPI_REQUEST_ERROR for an invalid command or buffer, an
 *         uninitialized instance or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_Read( ospi_PeriphId_t periphId,
                                   const ospi_Command_t * const command,
                                   ospi_Data_t * const buffer )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_NULL_PTR != command )
    {
        retState = OspiPriv_StartCommand( periphId, command, OSPI_COMMAND_USE_READ, buffer );
    }
    else
    {
        /* Invalid parameter */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)command;
    (void)buffer;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Starts a write command in the indirect mode and returns at once; the data move in the DMA or the ISR mode
 *        (or are served by Ospi_Task in the POLL mode) and the complete callback reports the end.
 *
 * \param periphId [in] : Instance identification.
 * \param command  [in] : Command with a data phase, it is checked before the first register write.
 * \param buffer   [in] : Buffer with the data (command->DataLength bytes), it must stay valid until the end.
 *
 * \return OSPI_REQUEST_OK when the write is started, OSPI_REQUEST_ERROR for an invalid command or buffer, an
 *         uninitialized instance or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_Write( ospi_PeriphId_t periphId,
                                    const ospi_Command_t * const command,
                                    const ospi_Data_t * const buffer )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( ( OSPI_NULL_PTR   != command           ) &&
        ( OSPI_LINES_NONE != command->DataMode )    )
    {
        retState = OspiPriv_StartCommand( periphId, command, OSPI_COMMAND_USE_WRITE, (ospi_Data_t *)buffer );
    }
    else
    {
        /* Invalid parameter or a command without a data phase (Ospi_Set_Command) */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)command;
    (void)buffer;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Starts the automatic status polling and returns at once: the interface repeats the read command, compares
 *        the status bytes with the mask and the match value and the poll callback reports the match or the timeout.
 *        The polling is only for the memories with the regular-command protocol and is stopped by
 *        Ospi_Set_Abort; the timeout counts the calls of Ospi_Task.
 *
 * \param periphId   [in] : Instance identification.
 * \param command    [in] : Command that reads one to four status bytes, it is checked before the first register write.
 * \param pollConfig [in] : Polling request (mask, match value, match mode, interval, stop mode, timeout).
 *
 * \return OSPI_REQUEST_OK when the polling is started, OSPI_REQUEST_ERROR for an invalid request, an uninitialized
 *         instance or an interface that is not idle.
 */
ospi_RequestState_t Ospi_Set_AutoPolling( ospi_PeriphId_t periphId,
                                          const ospi_Command_t * const command,
                                          const ospi_PollConfig_t * const pollConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    if( ( OSPI_NULL_PTR != command    ) &&
        ( OSPI_NULL_PTR != pollConfig )    )
    {
        retState = OspiPriv_GetIdleInstance( periphId, &instance );
    }
    else
    {
        /* Invalid parameter */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckPollConfig( instance, command, pollConfig );
    }
    else
    {
        /* The instance is invalid, not initialized or not idle */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        OspiPriv_StartPolling( periphId, instance, command, pollConfig );
    }
    else
    {
        /* The request is refused before a register is written */
    }
#else
    (void)periphId;
    (void)command;
    (void)pollConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Starts the memory-mapped mode: the external memory appears in the address window of the instance (see
 *        Ospi_Get_MappedBaseAddress) and is read by the accesses of the CPU and the DMA with the read command, and
 *        written with the write command when the write access is requested. The mode runs until
 *        Ospi_Set_MemoryMappedStop.
 *
 * \note  Device errata bug AB#2096: the memory-mapped mode is refused when the memory is configured in clock mode 3
 *        (OSPI_CLOCK_MODE_IDLE_HIGH), clock mode 0 is required.
 *
 * \param periphId     [in] : Instance identification.
 * \param mappedConfig [in] : Request (read command, write command, write access, inactivity timeout).
 *
 * \return OSPI_REQUEST_OK when the mode is active, OSPI_REQUEST_ERROR for an invalid request, an uninitialized
 *         instance, an interface that is not idle or a memory in clock mode 3.
 */
ospi_RequestState_t Ospi_Set_MemoryMapped( ospi_PeriphId_t periphId, const ospi_MappedConfig_t * const mappedConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    if( OSPI_NULL_PTR != mappedConfig )
    {
        retState = OspiPriv_GetIdleInstance( periphId, &instance );
    }
    else
    {
        /* Invalid parameter */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_CheckMappedConfig( instance, mappedConfig );
    }
    else
    {
        /* The instance is invalid, not initialized or not idle */
    }

    if( OSPI_REQUEST_OK == retState )
    {
        retState = OspiPriv_StartMapped( periphId, instance, mappedConfig );
    }
    else
    {
        /* The request is refused before a register is written */
    }
#else
    (void)periphId;
    (void)mappedConfig;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Stops the memory-mapped mode: the accesses to the window must be finished (after a write the application
 *        reads the memory back), the interface is aborted and becomes idle.
 *
 * \param periphId [in] : Instance identification.
 *
 * \return OSPI_REQUEST_OK when the interface is idle afterwards, OSPI_REQUEST_ERROR when the memory-mapped mode is
 *         not active, for an uninitialized instance or when the interface does not become idle.
 */
ospi_RequestState_t Ospi_Set_MemoryMappedStop( ospi_PeriphId_t periphId )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK          == retState              ) &&
        ( OSPI_FUNCTION_ACTIVE     == instance->Initialized ) &&
        ( OSPI_STATE_MEMORY_MAPPED == instance->State       )    )
    {
        /* The synchronization barrier before the abort is in OspiPriv_StopHardware */
        retState = OspiPriv_StopHardware( periphId, instance );
        Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_TCEN );
        Ospi_Set_RegVal( periphId,
                         OSPI_REG_CR,
                         OCTOSPI_CR_FMODE,
                         ( OSPI_FMODE_INDIRECT_WRITE << OCTOSPI_CR_FMODE_Pos ) );
        instance->State = OSPI_STATE_IDLE;
    }
    else
    {
        /* The memory-mapped mode is not active, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Gets the base address of the memory-mapped window of the instance (the first byte of the memory).
 *
 * \param periphId    [in]  : Instance identification.
 * \param baseAddress [out] : Pointer receiving the base address.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_MappedBaseAddress( ospi_PeriphId_t periphId, ospi_Address_t * const baseAddress )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != baseAddress           ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        *baseAddress = ospi_MappedBase[periphId];
        retState     = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)baseAddress;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Aborts the command of any mode (the indirect command, the polling, the memory-mapped mode): the data
 *        movement is stopped, the interface becomes idle and no callback is called.
 *
 * \note  Device errata bug AB#2101: in the memory-mapped state the accesses of the CPU are finished by a barrier
 *        before the abort; the accesses of other bus masters (DMA) to the window have to be finished by the
 *        application first, otherwise an undefined-length incremental burst gets no AHB error.
 *
 * \param periphId [in] : Instance identification.
 *
 * \return OSPI_REQUEST_OK when the interface is idle afterwards, OSPI_REQUEST_ERROR for an uninitialized instance
 *         or when the interface does not become idle.
 */
ospi_RequestState_t Ospi_Set_Abort( ospi_PeriphId_t periphId )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        retState            = OspiPriv_StopHardware( periphId, instance );
        instance->Remaining = 0u;
        instance->State     = OSPI_STATE_IDLE;
    }
    else
    {
        /* Invalid or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Reads the state of the interface.
 *
 * \param periphId  [in]  : Instance identification.
 * \param ospiState [out] : Pointer receiving the state.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_State( ospi_PeriphId_t periphId, ospi_State_t * const ospiState )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != ospiState             ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        *ospiState = instance->State;
        retState   = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)ospiState;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Reads the error bit mask of the last failed request.
 *
 * \param periphId  [in]  : Instance identification.
 * \param xferError [out] : Pointer receiving the error bit mask (OSPI_XFER_ERROR_*).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_XferError( ospi_PeriphId_t periphId, ospi_XferError_t * const xferError )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance = OSPI_NULL_PTR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != xferError             ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        *xferError = instance->XferError;
        retState   = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)xferError;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Sets the NVIC priority of the instance interrupt.
 *
 * \param periphId    [in] : Instance identification.
 * \param irqPriority [in] : NVIC priority.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Set_IrqPriority( ospi_PeriphId_t periphId, ospi_IrqPrio_t irqPriority )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance  = OSPI_NULL_PTR;
    nvic_RequestState_t   nvicState = NVIC_REQUEST_ERROR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        nvicState = Nvic_Set_PeriphIrq_Prio( ospi_IrqLine[periphId], irqPriority );
    }
    else
    {
        /* Invalid or uninitialized instance, nvicState stays NVIC_REQUEST_ERROR */
    }

    if( NVIC_REQUEST_OK == nvicState )
    {
        instance->Config.IrqPriority = irqPriority;
        retState                     = OSPI_REQUEST_OK;
    }
    else
    {
        /* The priority was not set */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)irqPriority;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Reads the NVIC priority of the instance interrupt.
 *
 * \param periphId    [in]  : Instance identification.
 * \param irqPriority [out] : Pointer receiving the priority.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid parameter or an uninitialized instance.
 */
ospi_RequestState_t Ospi_Get_IrqPriority( ospi_PeriphId_t periphId, ospi_IrqPrio_t * const irqPriority )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    ospi_InstanceData_t * instance  = OSPI_NULL_PTR;
    nvic_RequestState_t   nvicState = NVIC_REQUEST_ERROR;

    retState = OspiPriv_InstanceOfPeriph( periphId, &instance );

    if( ( OSPI_REQUEST_OK      == retState              ) &&
        ( OSPI_NULL_PTR        != irqPriority           ) &&
        ( OSPI_FUNCTION_ACTIVE == instance->Initialized )    )
    {
        nvicState = Nvic_Get_PeriphIrq_Prio( ospi_IrqLine[periphId], irqPriority );
    }
    else
    {
        /* Invalid parameter or uninitialized instance, nvicState stays NVIC_REQUEST_ERROR */
    }

    if( NVIC_REQUEST_OK == nvicState )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* The priority was not read */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)periphId;
    (void)irqPriority;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures the clock pin decoded from an encoded pin value (alternate function).
 *
 * \param clkPin [in] : Encoded pin value (ospi_ClkPin_t item).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (also for OSPI_CLK_PIN_UNUSED).
 */
ospi_RequestState_t Ospi_InitClkGpio( ospi_ClkPin_t clkPin )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_CLK_PIN_UNUSED != clkPin )
    {
        retState = OspiPriv_InitAltFuncGpio( (uint32_t)clkPin, GPIO_PIN_PULL_NONE );
    }
    else
    {
        /* Unused pin, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)clkPin;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures the inverted clock pin (1.8 V HyperBus) decoded from an encoded pin value (alternate function).
 *
 * \param nclkPin [in] : Encoded pin value (ospi_NclkPin_t item).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (also for OSPI_NCLK_PIN_UNUSED).
 */
ospi_RequestState_t Ospi_InitNclkGpio( ospi_NclkPin_t nclkPin )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_NCLK_PIN_UNUSED != nclkPin )
    {
        retState = OspiPriv_InitAltFuncGpio( (uint32_t)nclkPin, GPIO_PIN_PULL_NONE );
    }
    else
    {
        /* Unused pin, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)nclkPin;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures the chip select pin decoded from an encoded pin value (alternate function, pull-up).
 *
 * \param ncsPin [in] : Encoded pin value (ospi_NcsPin_t item).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (also for OSPI_NCS_PIN_UNUSED).
 */
ospi_RequestState_t Ospi_InitNcsGpio( ospi_NcsPin_t ncsPin )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_NCS_PIN_UNUSED != ncsPin )
    {
        retState = OspiPriv_InitAltFuncGpio( (uint32_t)ncsPin, GPIO_PIN_PULL_UP );
    }
    else
    {
        /* Unused pin, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)ncsPin;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures the data strobe pin decoded from an encoded pin value (alternate function).
 *
 * \param dqsPin [in] : Encoded pin value (ospi_DqsPin_t item).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (also for OSPI_DQS_PIN_UNUSED).
 */
ospi_RequestState_t Ospi_InitDqsGpio( ospi_DqsPin_t dqsPin )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_DQS_PIN_UNUSED != dqsPin )
    {
        retState = OspiPriv_InitAltFuncGpio( (uint32_t)dqsPin, GPIO_PIN_PULL_DOWN );
    }
    else
    {
        /* Unused pin, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)dqsPin;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures one data pin (IO0 .. IO7) decoded from an encoded pin value (alternate function).
 *
 * \param dataPin [in] : Encoded pin value (ospi_DataPin_t item).
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR otherwise (also for OSPI_DATA_PIN_UNUSED).
 */
ospi_RequestState_t Ospi_InitDataGpio( ospi_DataPin_t dataPin )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_PERIPH_1)
    if( OSPI_DATA_PIN_UNUSED != dataPin )
    {
        retState = OspiPriv_InitAltFuncGpio( (uint32_t)dataPin, GPIO_PIN_PULL_NONE );
    }
    else
    {
        /* Unused pin, no action required */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)dataPin;
#endif /* OSPI_LINE_HAS_PERIPH_1 */

    return ( retState );
}


/**
 * \brief Configures the I/O manager (OCTOSPIM of STM32H72x / H73x / H7A3 / H7B0 / H7B3, XSPIM of STM32H7R / STM32H7S):
 *        the routing of the two instances to the two ports and the arbitration time of the multiplexed modes. The
 *        routing decides which port the pins of an instance must belong to, so the I/O manager is configured before
 *        the instances are initialized (the I/O manager can be changed only while every instance is disabled). The
 *        registers are verified by the read-back.
 *
 *        XSPIM: the routing is the MODE bit (swapped) of XSPIM_CR as on STM32H5. OCTOSPIM: the routing is written to
 *        the port configuration registers OCTOSPIM_PCR1 / PCR2 (OspiPriv_SetIoManagerPorts); in the multiplexed modes
 *        the clock, DQS and data signals of the shared port are sourced from OCTOSPI1 and the chip select of the
 *        instance n stays on the port n (RM0468 / RM0455 "Pin mapping in Multiplexed mode").
 *
 * \note  The clock of the I/O manager (RCC_PERIPH_IOMNGR / RCC_PERIPH_XSPIM) is enabled by this function through the
 *        Rcc module before the register is written, it stays enabled.
 *
 * \param ioManagerConfig [in] : Pointer to the I/O manager configuration.
 *
 * \return OSPI_REQUEST_OK on success, OSPI_REQUEST_ERROR for an invalid configuration, an instance that is
 *         initialized, a device line without the I/O manager, a clock that the Rcc does not enable or a register
 *         that does not hold the value.
 */
ospi_RequestState_t Ospi_InitIoManager( const ospi_IoManagerConfig_t * const ioManagerConfig )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;

#if defined(OSPI_LINE_HAS_IO_MANAGER)
    const uint32_t     regMask   = OSPI_IOM_CR_MASK;
    uint32_t           regValue  = 0u;
    uint32_t           readBack  = 0u;
    uint32_t           req2Ack   = 0u;
    ospi_FlagState_t   freeState = OSPI_FLAG_ACTIVE;
    ospi_FlagState_t   muxMode   = OSPI_FLAG_INACTIVE;
    rcc_RequestState_t rccState  = RCC_REQUEST_ERROR;

    if( ( OSPI_NULL_PTR       != ioManagerConfig       ) &&
        ( OSPI_IO_MANAGER_CNT >  ioManagerConfig->Mode )    )
    {
        retState = OSPI_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter */
        retState = OSPI_REQUEST_ERROR;
    }

    if( OSPI_REQUEST_OK == retState )
    {
        if( ( OSPI_IO_MANAGER_MULTIPLEXED_PORT1 == ioManagerConfig->Mode ) ||
            ( OSPI_IO_MANAGER_MULTIPLEXED_PORT2 == ioManagerConfig->Mode )    )
        {
            muxMode = OSPI_FLAG_ACTIVE;
        }
        else
        {
            /* The instances are not multiplexed, the arbitration time is not used */
            muxMode = OSPI_FLAG_INACTIVE;
        }

        for( uint32_t idx = 0u;
             ( OSPI_PERIPH_CNT > idx );
             idx++ )
        {
            if( OSPI_FUNCTION_ACTIVE == ospi_Instance[idx].Initialized )
            {
                /* The I/O manager can be changed only while the instances are disabled */
                freeState = OSPI_FLAG_INACTIVE;
            }
            else
            {
                /* The instance is not initialized */
            }
        }

        if( ( OSPI_FLAG_ACTIVE          == muxMode                             ) &&
            ( ( OSPI_REQ2ACK_CYCLES_MIN >  ioManagerConfig->Req2AckCycles ) ||
              ( OSPI_REQ2ACK_CYCLES_MAX <  ioManagerConfig->Req2AckCycles )    )    )
        {
            freeState = OSPI_FLAG_INACTIVE;
        }
        else
        {
            /* The arbitration time is in the range or is not used */
        }
    }
    else
    {
        /* No further check */
    }

    if( ( OSPI_REQUEST_OK  == retState  ) &&
        ( OSPI_FLAG_ACTIVE == freeState )    )
    {
#if defined(OSPI_LINE_XSPI)
        if( ( OSPI_IO_MANAGER_SWAPPED           == ioManagerConfig->Mode ) ||
            ( OSPI_IO_MANAGER_MULTIPLEXED_PORT2 == ioManagerConfig->Mode )    )
        {
            regValue |= OCTOSPIM_CR_MODE;
        }
        else
        {
            /* The mode bit stays cleared (direct mode or the multiplexed mode to port 1) */
        }
#endif /* OSPI_LINE_XSPI */

        if( OSPI_FLAG_ACTIVE == muxMode )
        {
            regValue |= OCTOSPIM_CR_MUXEN;
            req2Ack   = ( ioManagerConfig->Req2AckCycles - OSPI_REQ2ACK_CYCLES_MIN );
            regValue |= ( req2Ack << OCTOSPIM_CR_REQ2ACK_TIME_Pos );
        }
        else
        {
            /* The multiplexing is disabled */
        }

        rccState = Rcc_Set_PeriphActive( OSPI_RCC_IO_MANAGER );

        if( RCC_REQUEST_OK == rccState )
        {
            Ospi_Set_IoManagerRegVal( regMask, regValue );
            readBack = Ospi_Get_IoManagerRegVal( regMask );
            retState = OspiPriv_SetIoManagerPorts( ioManagerConfig->Mode );

            if( ( OSPI_REQUEST_OK == retState ) &&
                ( regValue        == readBack )    )
            {
                ospi_IoManagerMode = ioManagerConfig->Mode;
                retState           = OSPI_REQUEST_OK;
            }
            else
            {
                /* The I/O manager does not hold the value */
                retState = OSPI_REQUEST_ERROR;
            }
        }
        else
        {
            /* The clock of the I/O manager is not enabled, the register is not written */
            retState = OSPI_REQUEST_ERROR;
        }
    }
    else
    {
        /* The configuration is not valid or an instance is initialized */
        retState = OSPI_REQUEST_ERROR;
    }
#else
    (void)ioManagerConfig;
#endif /* OSPI_LINE_HAS_IO_MANAGER */

    return ( retState );
}
