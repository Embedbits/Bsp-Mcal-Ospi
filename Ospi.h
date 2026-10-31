/**
 * \author Mr.Nobody
 * \file Ospi.h
 * \ingroup Ospi
 * \brief Ospi module private declarations
 *
 * Internal state and helpers of the module, not part of the public interface
 * (Ospi_Port.h). Shared between Ospi.c and Ospi_Reg.c.
 *
 */

#ifndef OSPI_OSPI_H
#define OSPI_OSPI_H
/* ============================== INCLUDES ================================== */
#include "Ospi_Port.h"                      /* Own port file include          */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Number of loop iterations of a bounded wait on a register flag before a timeout is declared */
#define OSPI_REG_WAIT_LOOP_CNT                  ( 100000u )

/** Highest block of one GPDMA transfer in bytes (a multiple of four, below the 16-bit block counter) */
#define OSPI_DMA_BLOCK_BYTES_MAX                ( 65532u )

/** Size of the FIFO of the interface in bytes */
#define OSPI_FIFO_SIZE_BYTES                    ( 32u )

/* ============================== TYPEDEFS ================================== */

/** Direction of the data phase of a request */
typedef enum
{
    OSPI_XFER_DIR_WRITE = 0u, /**< Host to memory                       */
    OSPI_XFER_DIR_READ,       /**< Memory to host                       */
    OSPI_XFER_DIR_CNT         /**< Number of transfer direction items   */
}   ospi_XferDir_t;

/** Use of a command, the check of the command depends on it */
typedef enum
{
    OSPI_COMMAND_USE_WRITE = 0u,   /**< Indirect write (or a command without data) */
    OSPI_COMMAND_USE_READ,         /**< Indirect read                              */
    OSPI_COMMAND_USE_POLL,         /**< Automatic status polling                   */
    OSPI_COMMAND_USE_MAPPED_READ,  /**< Read command of the memory-mapped mode     */
    OSPI_COMMAND_USE_MAPPED_WRITE, /**< Write command of the memory-mapped mode    */
    OSPI_COMMAND_USE_CNT           /**< Number of command use items                */
}   ospi_CommandUse_t;

/** Run-time state of one OCTOSPI instance */
typedef struct
{
    ospi_FunctionState_t Initialized;   /**< Instance configured by Ospi_Init                          */
    ospi_Config_t        Config;        /**< Copy of the configuration passed to Ospi_Init             */
    ospi_Lines_t         MaxLines;      /**< Highest number of lines of a phase the data pins allow    */
    ospi_State_t         State;         /**< State of the interface                                    */
    ospi_XferError_t     XferError;     /**< Error bit mask of the last failed request                 */
    ospi_XferDir_t       XferDir;       /**< Direction of the data phase of the request in progress    */
    ospi_Command_t       Command;       /**< Command of the request in progress (the split data phase) */
    ospi_Data_t *        Buffer;        /**< Next byte of the buffer of the request in progress        */
    ospi_DataLength_t    Remaining;     /**< Bytes not yet moved (CPU) or not yet started (DMA)        */
    ospi_DataLength_t    ChunkBytes;    /**< Bytes of the chunk of the DMA mode in progress            */
    ospi_Address_t       NextAddress;   /**< Address of the next chunk of a split data phase           */
    ospi_PollStop_t      PollStop;      /**< Behaviour of the polling after a match                    */
    ospi_FunctionState_t PollTimeoutOn; /**< The polling has a timeout                                 */
    ospi_Cycles_t        PollTimeout;   /**< Remaining calls of Ospi_Task of the polling               */
    ospi_FunctionState_t DmaDone;       /**< The DMA block of the chunk in progress is finished        */
    ospi_FunctionState_t DmaWord;       /**< The DMA of the request moves words (aligned buffer, length) */
    ospi_Frequency_Hz_t  KernelClk;     /**< Kernel clock of the instance (read back)                  */
    ospi_Frequency_Hz_t  ClkFreq;       /**< Memory clock achieved by the prescaler                    */
    ospi_FunctionState_t TuningActive;  /**< The delay block is in use (it is not bypassed)            */
}   ospi_InstanceData_t;

/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

ospi_RequestState_t     OspiPriv_InstanceOfPeriph   ( ospi_PeriphId_t periphId,
                                                      ospi_InstanceData_t ** const instance );
ospi_RequestState_t     OspiPriv_PrescalerOfFreq    ( ospi_Frequency_Hz_t kernelClk,
                                                      ospi_Frequency_Hz_t targetClk,
                                                      uint32_t * const prescaler,
                                                      ospi_Frequency_Hz_t * const achievedClk );
ospi_RequestState_t     OspiPriv_DevSizeOfBytes     ( ospi_MemorySize_t sizeBytes,
                                                      uint32_t * const devSize );
ospi_RequestState_t     OspiPriv_CheckCommand       ( const ospi_InstanceData_t * const instance,
                                                      const ospi_Command_t * const command,
                                                      ospi_CommandUse_t commandUse );

#endif /* OSPI_OSPI_H */
