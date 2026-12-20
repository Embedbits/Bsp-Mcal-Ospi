/**
 * \author Mr.Nobody
 * \file ItTest_Ospi.c
 * \ingroup Ospi
 * \brief Integration tests of the Ospi module on target.
 *
 * The Ospi module runs on the MCU together with the real OCTOSPI1 (XSPI1) / GPIO / RCC / NVIC / DMA hardware. The tests
 * that need only the MCU (initialization and deinitialization in the transfer modes, the memory clock, the memory
 * description, the abort, the memory-mapped mode start and stop without an access, the tuning refused without a
 * test) run unconditionally. The tests that need an external serial NOR flash on the pins of the first instance (the
 * identification read in the POLL and in the DMA mode, a command without data, the automatic polling of the status
 * register, the memory-mapped read compared with the indirect read) check the fixture feature OSPI_MEMORY with
 * ItOspi_RequireMemory(): they run when the board has the fixture or when no fixture description exists, and are
 * ignored on a board without it. No test writes or erases the memory.
 *
 * Used resources:
 * - OCTOSPI1 / XSPI1 (kernel clock HCLK), on STM32H7R / STM32H7S HPDMA1 channel 0 (DMA mode; the OCTOSPI of the
 *   other lines refuses the DMA mode)
 * - the pins of port 1 of the I/O manager (clock, chip select, IO0 .. IO3) as listed in the pin selection below
 *
 * \note On STM32H742 .. H757 (no OCTOSPI peripheral) every test is ignored (`TEST_IGNORE_MESSAGE`).
 */

/* ============================= INCLUDES =================================== */
#include <string.h>                         /* memset, memcpy                 */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Ospi_Port.h"                      /* Module under test              */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Message of the tests that need the OCTOSPI peripheral */
#define IT_OSPI_NO_PERIPH_MSG               "No OCTOSPI peripheral on this device line."

/** Memory clock of the tests (Hz), a conservative value of the single transfer rate */
#define IT_OSPI_CLK_HZ                      ( 10000000u )

/** Another memory clock (Hz) and the factor within which the achieved clock must stay below the required one */
#define IT_OSPI_CLK_LOW_HZ                  ( 5000000u )
#define IT_OSPI_CLK_FACTOR                  ( 2u )

/** Size of the memory in the description (16 MiB, a 128 Mbit flash) and of another description (8 MiB) */
#define IT_OSPI_MEM_SIZE_BYTES              ( 0x1000000u )
#define IT_OSPI_MEM_SIZE_SMALL_BYTES        ( 0x800000u )

/** Chip select high time of the description */
#define IT_OSPI_CS_HIGH_TIME                ( 2u )

/** Interrupt priority of the instance */
#define IT_OSPI_IRQ_PRIO                    ( 5u )

/** Window of the memory-mapped mode of the first instance */
#define IT_OSPI_WINDOW_1                    ( 0x90000000u )

/** Commands of the serial flash */
#define IT_OSPI_INSTR_READ_ID               ( 0x9Fu )
#define IT_OSPI_INSTR_READ                  ( 0x03u )
#define IT_OSPI_INSTR_READ_STATUS           ( 0x05u )
#define IT_OSPI_INSTR_WRITE_DISABLE         ( 0x04u )

/** Length of the identification and of the compared data */
#define IT_OSPI_ID_LENGTH                   ( 3u )
#define IT_OSPI_COMPARE_LENGTH              ( 16u )

/** Status register: the write in progress bit, polled until it is cleared */
#define IT_OSPI_STATUS_WIP                  ( 0x01u )
#define IT_OSPI_POLL_INTERVAL               ( 16u )
#define IT_OSPI_POLL_TIMEOUT_CALLS          ( 100000u )

/** Highest number of loops of the waits for the end of a request */
#define IT_OSPI_WAIT_LOOPS                  ( 2000000u )

/** Values of the identification that mean that no memory answers */
#define IT_OSPI_ID_NO_ANSWER_LOW            ( 0x00u )
#define IT_OSPI_ID_NO_ANSWER_HIGH           ( 0xFFu )

/** Indices of the data pins */
#define IT_OSPI_IDX_2                       ( 2u )
#define IT_OSPI_IDX_3                       ( 3u )

/** Alignment of the data buffer (the DMA mode moves words) */
#define IT_OSPI_WORD_ALIGN                  ( 4u )

/** Number of the transfer modes tested by the initialization test */
#define IT_OSPI_MODE_CNT                    ( 3u )

/* ============================ PIN SELECTION =================================== */

#if defined(OSPI_LINE_XSPI)
/** XSPIM port 1 of STM32H7R / STM32H7S (the dedicated XSPI pins of ports O and P) */
#define IT_OSPI_CLK_PIN                     OSPI_CLK_PIN_PORT1_PO4
#define IT_OSPI_NCS_PIN                     OSPI_NCS_PIN_PORT1_PO0
#define IT_OSPI_IO0_PIN                     OSPI_IO0_PIN_PORT1_PP0
#define IT_OSPI_IO1_PIN                     OSPI_IO1_PIN_PORT1_PP1
#define IT_OSPI_IO2_PIN                     OSPI_IO2_PIN_PORT1_PP2
#define IT_OSPI_IO3_PIN                     OSPI_IO3_PIN_PORT1_PP3

/** Result of the initialization in the DMA mode (HPDMA1) */
#define IT_OSPI_DMA_INIT_RESULT             ( OSPI_REQUEST_OK )
#elif defined(OSPI_LINE_HAS_IO_MANAGER)
/** OCTOSPIM port 1 of STM32H72x / H73x / H7A3 / H7B0 / H7B3 (pins of the CubeMX database on every one of the lines) */
#define IT_OSPI_CLK_PIN                     OSPI_CLK_PIN_PORT1_PB2
#define IT_OSPI_NCS_PIN                     OSPI_NCS_PIN_PORT1_PE11
#define IT_OSPI_IO0_PIN                     OSPI_IO0_PIN_PORT1_PD11
#define IT_OSPI_IO1_PIN                     OSPI_IO1_PIN_PORT1_PD12
#define IT_OSPI_IO2_PIN                     OSPI_IO2_PIN_PORT1_PE2
#define IT_OSPI_IO3_PIN                     OSPI_IO3_PIN_PORT1_PD13

/** Result of the initialization in the DMA mode (the OCTOSPI has MDMA requests only, the mode is refused) */
#define IT_OSPI_DMA_INIT_RESULT             ( OSPI_REQUEST_ERROR )
#else
/* No OCTOSPI on the line */
#endif /* OSPI_LINE_XSPI */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(OSPI_LINE_HAS_PERIPH_1)
static void           ItOspi_RequireMemory( void );
static ospi_RequestState_t ItOspi_InitResult( ospi_XferMode_t xferMode );
static ospi_Config_t  ItOspi_Config( ospi_XferMode_t xferMode );
static ospi_Command_t ItOspi_ReadIdCommand( void );
static ospi_Command_t ItOspi_ReadCommand( void );
static void           ItOspi_WaitDone( uint32_t previousCnt );
static void           ItOspi_CompleteCallback( ospi_PeriphId_t periphId );
static void           ItOspi_PollCallback( ospi_PeriphId_t periphId, ospi_PollResult_t pollResult );
static void           ItOspi_ErrorCallback( ospi_PeriphId_t periphId, ospi_XferError_t xferError );
#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* ========================== LOCAL VARIABLES =============================== */

#if defined(OSPI_LINE_HAS_PERIPH_1)
/** Counters of the callbacks and the last poll result */
static volatile uint32_t         itOspi_CompleteCnt;
static volatile uint32_t         itOspi_ErrorCnt;
static volatile uint32_t         itOspi_PollCnt;
static volatile ospi_PollResult_t itOspi_PollResult;

/** Data buffers (word aligned for the DMA mode) */
static ospi_Data_t itOspi_Buffer[IT_OSPI_COMPARE_LENGTH] __attribute__(( aligned( IT_OSPI_WORD_ALIGN ) ));
#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    itOspi_CompleteCnt = 0u;
    itOspi_ErrorCnt    = 0u;
    itOspi_PollCnt     = 0u;
    itOspi_PollResult  = OSPI_POLL_TIMEOUT;
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ========================== LOCAL FUNCTIONS ================================ */

#if defined(OSPI_LINE_HAS_PERIPH_1)

/**
 * \brief Ignores the test when the board does not have the fixture OSPI_MEMORY (a serial NOR flash on the OCTOSPI1
 *        pins: clock, chip select, IO0 .. IO3). The test runs when the board has the fixture or when no fixture
 *        description exists.
 */
static void ItOspi_RequireMemory( void )
{
#if defined(IT_FEATURE_OSPI_MEMORY) || \
    !defined(IT_FIXTURE)
    /* The memory is wired, or the board is not described and the test runs on a prepared board */
#else
    TEST_IGNORE_MESSAGE( "Board without the fixture OSPI_MEMORY (serial NOR flash on the first instance)." );
#endif
}


/**
 * \brief Gets the result Ospi_Init gives for a transfer mode on the line (the DMA mode is refused by the OCTOSPI of
 *        STM32H72x / H73x / H7A3 / H7B0 / H7B3).
 *
 * \param xferMode [in] : Transfer mode of the instance.
 *
 * \return Expected result of the initialization.
 */
static ospi_RequestState_t ItOspi_InitResult( ospi_XferMode_t xferMode )
{
    ospi_RequestState_t expected = OSPI_REQUEST_OK;

    if( OSPI_XFER_MODE_DMA == xferMode )
    {
        expected = IT_OSPI_DMA_INIT_RESULT;
    }
    else
    {
        /* The POLL and the ISR mode are available on every line with the interface */
        expected = OSPI_REQUEST_OK;
    }

    return ( expected );
}


/**
 * \brief Fills a configuration of the first instance: the kernel clock HCLK, a 16 MiB standard memory with the single
 *        transfer rate at 10 MHz, the quad pin set and the callbacks of the tests.
 *
 * \param xferMode [in] : Transfer mode of the instance.
 *
 * \return Configuration.
 */
static ospi_Config_t ItOspi_Config( ospi_XferMode_t xferMode )
{
    ospi_Config_t config;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_DefaultConfig( &config ) );

    config.PeriphId             = OSPI_PERIPH_1;
    config.ClkSrc               = OSPI_CLK_SRC_OSPI1_HCLK;
    config.XferMode             = xferMode;
    config.IrqPriority          = IT_OSPI_IRQ_PRIO;
    config.Memory.Type          = OSPI_MEMORY_STANDARD;
    config.Memory.SizeBytes     = IT_OSPI_MEM_SIZE_BYTES;
    config.Memory.ClkFreq       = IT_OSPI_CLK_HZ;
    config.Memory.CsHighTime    = IT_OSPI_CS_HIGH_TIME;
    config.ClkPin               = IT_OSPI_CLK_PIN;
    config.NcsPin               = IT_OSPI_NCS_PIN;
    config.DataPin[0]           = IT_OSPI_IO0_PIN;
    config.DataPin[1]           = IT_OSPI_IO1_PIN;
    config.DataPin[IT_OSPI_IDX_2]   = IT_OSPI_IO2_PIN;
    config.DataPin[IT_OSPI_IDX_3]   = IT_OSPI_IO3_PIN;
    config.XferCompleteCallback = ItOspi_CompleteCallback;
    config.PollCallback         = ItOspi_PollCallback;
    config.ErrorCallback        = ItOspi_ErrorCallback;

    return ( config );
}


/**
 * \brief Read identification command: 0x9F, three bytes on one line.
 *
 * \return Command.
 */
static ospi_Command_t ItOspi_ReadIdCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = IT_OSPI_INSTR_READ_ID;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.DataMode        = OSPI_LINES_1;
    command.DataLength      = IT_OSPI_ID_LENGTH;

    return ( command );
}


/**
 * \brief Slow read command: 0x03, 24-bit address on one line, data on one line, from the address zero.
 *
 * \return Command.
 */
static ospi_Command_t ItOspi_ReadCommand( void )
{
    ospi_Command_t command;

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = IT_OSPI_INSTR_READ;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.AddressMode     = OSPI_LINES_1;
    command.AddressSize     = OSPI_SIZE_24_BIT;
    command.DataMode        = OSPI_LINES_1;
    command.DataLength      = IT_OSPI_COMPARE_LENGTH;

    return ( command );
}


/**
 * \brief Waits (bounded) until a complete callback or an error callback came after the given count.
 *
 * \param previousCnt [in] : Value of the complete counter before the request was started.
 */
static void ItOspi_WaitDone( uint32_t previousCnt )
{
    for( uint32_t idx = 0u;
         ( IT_OSPI_WAIT_LOOPS > idx             ) &&
         ( previousCnt        == itOspi_CompleteCnt ) &&
         ( 0u                 == itOspi_ErrorCnt    );
         idx++ )
    {
        Ospi_Task();
    }
}


/** Counts the complete callbacks */
static void ItOspi_CompleteCallback( ospi_PeriphId_t periphId )
{
    ( void )periphId;
    itOspi_CompleteCnt++;
}


/** Stores the poll callbacks */
static void ItOspi_PollCallback( ospi_PeriphId_t periphId, ospi_PollResult_t pollResult )
{
    ( void )periphId;
    itOspi_PollCnt++;
    itOspi_PollResult = pollResult;
}


/** Counts the error callbacks */
static void ItOspi_ErrorCallback( ospi_PeriphId_t periphId, ospi_XferError_t xferError )
{
    ( void )periphId;
    ( void )xferError;
    itOspi_ErrorCnt++;
}

#endif /* OSPI_LINE_HAS_PERIPH_1 */

/* =============================== TESTS ==================================== */

/**
 * \brief The module version is reported without a fault.
 * \par Expected results
 * \ref Ospi_Get_ModuleVersion returns major version 1.
 */
void It_Ospi_Get_ModuleVersion_ReturnsVersion( void )
{
    ospi_ModuleVersion_t version = Ospi_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
}


/**
 * \brief The instance initializes and deinitializes in the POLL, ISR and DMA mode without a fault.
 * \par Expected results
 * \ref Ospi_Init returns \ref OSPI_REQUEST_OK, the state is idle, \ref Ospi_Deinit returns \ref OSPI_REQUEST_OK,
 * for every transfer mode; the OCTOSPI of STM32H72x / H73x / H7A3 / H7B0 / H7B3 refuses the DMA mode (MDMA requests
 * only) without a fault.
 */
void It_Ospi_Init_AllTransferModes_ReturnsOk( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_XferMode_t modes[IT_OSPI_MODE_CNT] = { OSPI_XFER_MODE_POLL, OSPI_XFER_MODE_ISR, OSPI_XFER_MODE_DMA };
    ospi_State_t          state = OSPI_STATE_ERROR;

    for( uint32_t idx = 0u;
         ( IT_OSPI_MODE_CNT > idx );
         idx++ )
    {
        const ospi_Config_t       config   = ItOspi_Config( modes[idx] );
        const ospi_RequestState_t expected = ItOspi_InitResult( modes[idx] );

        TEST_ASSERT_EQUAL( expected, Ospi_Init( &config ) );

        if( OSPI_REQUEST_OK == expected )
        {
            TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
            TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
            TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );
        }
        else
        {
            /* The mode is refused, the instance is not initialized */
        }
    }
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The memory clock the interface reaches is read back and does not exceed the required one.
 * \par Expected results
 * The achieved clock is above half of the required one and not above it, for 10 MHz and 5 MHz.
 */
void It_Ospi_Set_ClkFreq_ReadBack_NotAboveRequest( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config  = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_Frequency_Hz_t clkFreq = 0u;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_ClkFreq( OSPI_PERIPH_1, &clkFreq ) );
    TEST_ASSERT_TRUE( IT_OSPI_CLK_HZ >= clkFreq );
    TEST_ASSERT_TRUE( ( IT_OSPI_CLK_HZ / IT_OSPI_CLK_FACTOR ) < clkFreq );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_ClkFreq( OSPI_PERIPH_1, IT_OSPI_CLK_LOW_HZ ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_ClkFreq( OSPI_PERIPH_1, &clkFreq ) );
    TEST_ASSERT_TRUE( IT_OSPI_CLK_LOW_HZ >= clkFreq );
    TEST_ASSERT_TRUE( ( IT_OSPI_CLK_LOW_HZ / IT_OSPI_CLK_FACTOR ) < clkFreq );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief A new memory description is written to the interface and read back.
 * \par Expected results
 * The memory type and the size of the new description are returned by \ref Ospi_Get_MemoryConfig.
 */
void It_Ospi_Set_MemoryConfig_ReadBack_ReturnsDescription( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_MemoryConfig_t memory;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &memory ) );

    memory.Type      = OSPI_MEMORY_MACRONIX;
    memory.SizeBytes = IT_OSPI_MEM_SIZE_SMALL_BYTES;
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MemoryConfig( OSPI_PERIPH_1, &memory ) );
    TEST_ASSERT_EQUAL( OSPI_MEMORY_MACRONIX, memory.Type );
    TEST_ASSERT_EQUAL_UINT32( IT_OSPI_MEM_SIZE_SMALL_BYTES, memory.SizeBytes );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The abort of an idle interface succeeds and the tuning without a test of the application is refused.
 * \par Expected results
 * \ref Ospi_Set_Abort returns \ref OSPI_REQUEST_OK, \ref Ospi_Set_Tuning returns \ref OSPI_REQUEST_ERROR, the state
 * stays idle.
 */
void It_Ospi_Set_Abort_Idle_ReturnsOkTuningRefused( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_State_t        state  = OSPI_STATE_ERROR;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Abort( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_ERROR, Ospi_Set_Tuning( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The memory-mapped mode starts and stops without an access to the window.
 * \par Expected results
 * The state is memory-mapped after \ref Ospi_Set_MemoryMapped, the window starts at 0x90000000, the state is idle
 * after \ref Ospi_Set_MemoryMappedStop.
 */
void It_Ospi_Set_MemoryMapped_StartStop_StateFollows( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_MappedConfig_t mapped;
    ospi_Address_t      baseAddress = 0u;
    ospi_State_t        state       = OSPI_STATE_ERROR;

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = ItOspi_ReadCommand();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_MEMORY_MAPPED, state );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress ) );
    TEST_ASSERT_EQUAL_HEX32( IT_OSPI_WINDOW_1, baseAddress );

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_State( OSPI_PERIPH_1, &state ) );
    TEST_ASSERT_EQUAL( OSPI_STATE_IDLE, state );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The identification of the flash is read in the POLL mode.
 * \par Expected results
 * The request completes, the three bytes are not all 0x00 and not all 0xFF. Fixture feature: OSPI_MEMORY.
 */
void It_Ospi_Set_Read_PollModeReadId_ReturnsIdentification( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t  config  = ItOspi_Config( OSPI_XFER_MODE_POLL );
    const ospi_Command_t command = ItOspi_ReadIdCommand();
    uint32_t             idSum   = 0u;

    ItOspi_RequireMemory();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, itOspi_Buffer ) );
    ItOspi_WaitDone( 0u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itOspi_ErrorCnt );

    for( uint32_t idx = 0u;
         ( IT_OSPI_ID_LENGTH > idx );
         idx++ )
    {
        idSum += itOspi_Buffer[idx];
    }

    TEST_ASSERT_NOT_EQUAL( IT_OSPI_ID_NO_ANSWER_LOW, idSum );
    TEST_ASSERT_NOT_EQUAL( ( IT_OSPI_ID_LENGTH * IT_OSPI_ID_NO_ANSWER_HIGH ), idSum );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The identification of the flash read in the DMA mode equals the one read in the POLL mode.
 * \par Expected results
 * Both requests complete and the three bytes are equal. Fixture feature: OSPI_MEMORY; STM32H7R / STM32H7S only.
 */
void It_Ospi_Set_Read_DmaModeReadId_EqualsPollRead( void )
{
#if defined(OSPI_LINE_XSPI)
    ospi_Config_t        config   = ItOspi_Config( OSPI_XFER_MODE_POLL );
    const ospi_Command_t command  = ItOspi_ReadIdCommand();
    ospi_Data_t          pollId[IT_OSPI_ID_LENGTH];

    ItOspi_RequireMemory();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, itOspi_Buffer ) );
    ItOspi_WaitDone( 0u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itOspi_CompleteCnt );
    ( void )memcpy( pollId, itOspi_Buffer, IT_OSPI_ID_LENGTH );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Deinit( OSPI_PERIPH_1 ) );

    config.XferMode = OSPI_XFER_MODE_DMA;
    ( void )memset( itOspi_Buffer, 0, sizeof( itOspi_Buffer ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, itOspi_Buffer ) );
    ItOspi_WaitDone( 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u + 1u, itOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itOspi_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT8_ARRAY( pollId, itOspi_Buffer, IT_OSPI_ID_LENGTH );
#else
    TEST_IGNORE_MESSAGE( "No DMA mode of the OCTOSPI on this device line (MDMA requests only)." );
#endif /* OSPI_LINE_XSPI */
}


/**
 * \brief A command without a data phase completes (the write disable command, harmless for the flash).
 * \par Expected results
 * The request completes with the complete callback, no error. Fixture feature: OSPI_MEMORY.
 */
void It_Ospi_Set_Command_WriteDisable_Completes( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_Command_t      command;

    ItOspi_RequireMemory();

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = IT_OSPI_INSTR_WRITE_DISABLE;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Command( OSPI_PERIPH_1, &command ) );
    ItOspi_WaitDone( 0u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itOspi_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itOspi_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The automatic polling of the status register matches when the flash is not busy.
 * \par Expected results
 * The poll callback reports \ref OSPI_POLL_MATCH before the timeout. Fixture feature: OSPI_MEMORY.
 */
void It_Ospi_Set_AutoPolling_WriteInProgressCleared_ReportsMatch( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t config = ItOspi_Config( OSPI_XFER_MODE_POLL );
    ospi_Command_t      command;
    ospi_PollConfig_t   poll;

    ItOspi_RequireMemory();

    ( void )memset( &command, 0, sizeof( command ) );
    command.Instruction     = IT_OSPI_INSTR_READ_STATUS;
    command.InstructionMode = OSPI_LINES_1;
    command.InstructionSize = OSPI_SIZE_8_BIT;
    command.DataMode        = OSPI_LINES_1;
    command.DataLength      = 1u;

    ( void )memset( &poll, 0, sizeof( poll ) );
    poll.Match         = 0u;
    poll.Mask          = IT_OSPI_STATUS_WIP;
    poll.Interval      = IT_OSPI_POLL_INTERVAL;
    poll.TimeoutCycles = IT_OSPI_POLL_TIMEOUT_CALLS;

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_AutoPolling( OSPI_PERIPH_1, &command, &poll ) );

    for( uint32_t idx = 0u;
         ( IT_OSPI_WAIT_LOOPS > idx      ) &&
         ( 0u                 == itOspi_PollCnt );
         idx++ )
    {
        Ospi_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, itOspi_PollCnt );
    TEST_ASSERT_EQUAL( OSPI_POLL_MATCH, itOspi_PollResult );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}


/**
 * \brief The memory-mapped read returns the bytes the indirect read returns.
 * \par Expected results
 * The first bytes of the window equal the bytes read from the address zero by the indirect read. Fixture feature:
 * OSPI_MEMORY.
 */
void It_Ospi_Set_MemoryMapped_Read_EqualsIndirectRead( void )
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    const ospi_Config_t  config  = ItOspi_Config( OSPI_XFER_MODE_POLL );
    const ospi_Command_t command = ItOspi_ReadCommand();
    ospi_MappedConfig_t  mapped;
    ospi_Address_t       baseAddress = 0u;
    ospi_Data_t          indirect[IT_OSPI_COMPARE_LENGTH];
    const volatile ospi_Data_t * window = OSPI_NULL_PTR;

    ItOspi_RequireMemory();

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Init( &config ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_Read( OSPI_PERIPH_1, &command, itOspi_Buffer ) );
    ItOspi_WaitDone( 0u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itOspi_CompleteCnt );
    ( void )memcpy( indirect, itOspi_Buffer, IT_OSPI_COMPARE_LENGTH );

    ( void )memset( &mapped, 0, sizeof( mapped ) );
    mapped.ReadCommand = ItOspi_ReadCommand();
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMapped( OSPI_PERIPH_1, &mapped ) );
    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Get_MappedBaseAddress( OSPI_PERIPH_1, &baseAddress ) );
    window = (const volatile ospi_Data_t *)(uintptr_t)baseAddress;

    for( uint32_t idx = 0u;
         ( IT_OSPI_COMPARE_LENGTH > idx );
         idx++ )
    {
        TEST_ASSERT_EQUAL_UINT8( indirect[idx], window[idx] );
    }

    TEST_ASSERT_EQUAL( OSPI_REQUEST_OK, Ospi_Set_MemoryMappedStop( OSPI_PERIPH_1 ) );
#else
    TEST_IGNORE_MESSAGE( IT_OSPI_NO_PERIPH_MSG );
#endif /* OSPI_LINE_HAS_PERIPH_1 */
}
