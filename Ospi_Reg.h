/**
 * \author Mr.Nobody
 * \file Ospi_Reg.h
 * \ingroup Ospi
 * \brief Ospi module Reg component header file
 *
 * This component contains the functionality for register operations. It is
 * private to the module (the register access is not shared with other
 * modules). The OCTOSPI instances are multi-instance (OCTOSPI1 and, on STM32H5E / H5F,
 * OCTOSPI2): every accessor takes the instance identification and addresses the
 * register of that one instance only. The I/O manager OCTOSPIM has one register of its own.
 *
 */

#ifndef OSPI_REG_OSPI_REG_H
#define OSPI_REG_OSPI_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Ospi_Types.h"                     /* Module types definition        */
/* ============================= TYPEDEFS =================================== */

/** \brief List of the OCTOSPI registers used by the module (one set per instance) */
typedef enum
{
    OSPI_REG_CR = 0u, /**< OCTOSPI control register                              */
    OSPI_REG_DCR1,    /**< OCTOSPI device configuration register 1               */
    OSPI_REG_DCR2,    /**< OCTOSPI device configuration register 2               */
    OSPI_REG_DCR3,    /**< OCTOSPI device configuration register 3               */
    OSPI_REG_DCR4,    /**< OCTOSPI device configuration register 4               */
    OSPI_REG_SR,      /**< OCTOSPI status register                               */
    OSPI_REG_FCR,     /**< OCTOSPI flag clear register                           */
    OSPI_REG_DLR,     /**< OCTOSPI data length register                          */
    OSPI_REG_AR,      /**< OCTOSPI address register                              */
    OSPI_REG_DR,      /**< OCTOSPI data register                                 */
    OSPI_REG_PSMKR,   /**< OCTOSPI polling status mask register                  */
    OSPI_REG_PSMAR,   /**< OCTOSPI polling status match register                 */
    OSPI_REG_PIR,     /**< OCTOSPI polling interval register                     */
    OSPI_REG_CCR,     /**< OCTOSPI communication configuration register          */
    OSPI_REG_TCR,     /**< OCTOSPI timing configuration register                 */
    OSPI_REG_IR,      /**< OCTOSPI instruction register                          */
    OSPI_REG_ABR,     /**< OCTOSPI alternate bytes register                      */
    OSPI_REG_LPTR,    /**< OCTOSPI low-power timeout register                    */
    OSPI_REG_WCCR,    /**< OCTOSPI write communication configuration register    */
    OSPI_REG_WTCR,    /**< OCTOSPI write timing configuration register           */
    OSPI_REG_WIR,     /**< OCTOSPI write instruction register                    */
    OSPI_REG_WABR,    /**< OCTOSPI write alternate bytes register                */
    OSPI_REG_HLCR,    /**< OCTOSPI HyperBus latency configuration register       */
    OSPI_REG_CNT      /**< Count of available registers                          */
}   ospi_RegId_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                    Ospi_Set_RegBit             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
void                    Ospi_Reset_RegBit           ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
uint32_t                Ospi_Get_RegBit             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );

void                    Ospi_Set_RegVal             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t regMask,
                                                      uint32_t regValue );
uint32_t                Ospi_Get_RegVal             ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t regMask );

ospi_Address_t          Ospi_Get_RegAddress         ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId );

/* ------------------------------ Data register ----------------------------- */

ospi_Data_t             Ospi_Get_DataByte           ( ospi_PeriphId_t periphId );
void                    Ospi_Set_DataByte           ( ospi_PeriphId_t periphId,
                                                      ospi_Data_t dataByte );

/* ----------------------------- Register protocol -------------------------- */

ospi_RequestState_t     Ospi_Reg_Wait_RegBitSet     ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
ospi_RequestState_t     Ospi_Reg_Wait_RegBitClr     ( ospi_PeriphId_t periphId,
                                                      ospi_RegId_t regId,
                                                      uint32_t bitMask );
ospi_RequestState_t     Ospi_Reg_Set_Abort          ( ospi_PeriphId_t periphId );
ospi_RequestState_t     Ospi_Reg_Set_Disable        ( ospi_PeriphId_t periphId );

/* ---------------------------- I/O manager register ------------------------ */

void                    Ospi_Set_IoManagerRegVal    ( uint32_t regMask,
                                                      uint32_t regValue );
uint32_t                Ospi_Get_IoManagerRegVal    ( uint32_t regMask );

#ifdef __cplusplus
}
#endif

#endif /* OSPI_REG_OSPI_REG_H */
