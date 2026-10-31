/**
 * \author Mr.Nobody
 * \file Ospi_Port.h
 * \ingroup Ospi
 * \brief Ospi module public interface header file
 *
 * This file contains the public interface of the module, identical for all
 * supported families. Include this file to use the module from an application
 * or from another module. Every function is documented at its definition in
 * Ospi.c (on STM32H503, which has no OCTOSPI peripheral, every function returns an error).
 *
 */

#ifndef OSPI_OSPI_PORT_H
#define OSPI_OSPI_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Ospi_Types.h"                     /* Module types definition        */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */
/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

/* --------------------------- Module management ----------------------------- */

ospi_ModuleVersion_t    Ospi_Get_ModuleVersion      ( void );

ospi_RequestState_t     Ospi_Init                   ( const ospi_Config_t * const ospiConfig );
ospi_RequestState_t     Ospi_Deinit                 ( ospi_PeriphId_t periphId );
void                    Ospi_Task                   ( void );

ospi_RequestState_t     Ospi_Get_DefaultConfig      ( ospi_Config_t * const ospiConfig );

/* ------------------------------ Memory and clock ---------------------------- */

ospi_RequestState_t     Ospi_Set_ClkFreq            ( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t clkFreq );
ospi_RequestState_t     Ospi_Get_ClkFreq            ( ospi_PeriphId_t periphId, ospi_Frequency_Hz_t * const clkFreq );

ospi_RequestState_t     Ospi_Set_MemoryConfig       ( ospi_PeriphId_t periphId,
                                                      const ospi_MemoryConfig_t * const memoryConfig );
ospi_RequestState_t     Ospi_Get_MemoryConfig       ( ospi_PeriphId_t periphId,
                                                      ospi_MemoryConfig_t * const memoryConfig );

ospi_RequestState_t     Ospi_Set_Tuning             ( ospi_PeriphId_t periphId );

/* ------------------------------- Indirect mode ------------------------------ */

ospi_RequestState_t     Ospi_Set_Command            ( ospi_PeriphId_t periphId,
                                                      const ospi_Command_t * const command );
ospi_RequestState_t     Ospi_Set_Read               ( ospi_PeriphId_t periphId,
                                                      const ospi_Command_t * const command,
                                                      ospi_Data_t * const buffer );
ospi_RequestState_t     Ospi_Set_Write              ( ospi_PeriphId_t periphId,
                                                      const ospi_Command_t * const command,
                                                      const ospi_Data_t * const buffer );

/* ---------------------------- Automatic polling ----------------------------- */

ospi_RequestState_t     Ospi_Set_AutoPolling        ( ospi_PeriphId_t periphId,
                                                      const ospi_Command_t * const command,
                                                      const ospi_PollConfig_t * const pollConfig );

/* --------------------------- Memory-mapped mode ----------------------------- */

ospi_RequestState_t     Ospi_Set_MemoryMapped       ( ospi_PeriphId_t periphId,
                                                      const ospi_MappedConfig_t * const mappedConfig );
ospi_RequestState_t     Ospi_Set_MemoryMappedStop   ( ospi_PeriphId_t periphId );
ospi_RequestState_t     Ospi_Get_MappedBaseAddress  ( ospi_PeriphId_t periphId,
                                                      ospi_Address_t * const baseAddress );

/* --------------------------- Control and state ------------------------------ */

ospi_RequestState_t     Ospi_Set_Abort              ( ospi_PeriphId_t periphId );
ospi_RequestState_t     Ospi_Get_State              ( ospi_PeriphId_t periphId, ospi_State_t * const ospiState );
ospi_RequestState_t     Ospi_Get_XferError          ( ospi_PeriphId_t periphId, ospi_XferError_t * const xferError );

/* -------------------------------- Interrupts -------------------------------- */

ospi_RequestState_t     Ospi_Set_IrqPriority        ( ospi_PeriphId_t periphId, ospi_IrqPrio_t irqPriority );
ospi_RequestState_t     Ospi_Get_IrqPriority        ( ospi_PeriphId_t periphId, ospi_IrqPrio_t * const irqPriority );

/* ------------------------------------ Pins ----------------------------------- */

ospi_RequestState_t     Ospi_InitClkGpio            ( ospi_ClkPin_t clkPin );
ospi_RequestState_t     Ospi_InitNclkGpio           ( ospi_NclkPin_t nclkPin );
ospi_RequestState_t     Ospi_InitNcsGpio            ( ospi_NcsPin_t ncsPin );
ospi_RequestState_t     Ospi_InitDqsGpio            ( ospi_DqsPin_t dqsPin );
ospi_RequestState_t     Ospi_InitDataGpio           ( ospi_DataPin_t dataPin );
ospi_RequestState_t     Ospi_InitIoManager          ( const ospi_IoManagerConfig_t * const ioManagerConfig );

#ifdef __cplusplus
}
#endif

#endif /* OSPI_OSPI_PORT_H */
