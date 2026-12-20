/**
 * \author Mr.Nobody
 * \file Ospi_Reg.c
 * \ingroup Ospi
 * \brief Ospi module Reg component source file
 *
 * This component contains the functionality for register operations of the
 * multi-instance OCTOSPI / XSPI peripheral: every accessor takes the instance
 * identification in addition to the register identification, the address is
 * built from the instance base address and the byte offset of the register
 * inside the CMSIS OCTOSPI_TypeDef structure (XSPI_TypeDef on STM32H7R / STM32H7S).
 * The registers of the I/O manager (OCTOSPIM / XSPIM) are accessed by their own
 * accessors: the control register on every line with the I/O manager, the port
 * configuration registers PCR1 / PCR2 on STM32H72x / H73x / H7A3 / H7B0 / H7B3 only.
 *
 */

/* ============================= INCLUDES =================================== */
#include "Ospi_Reg.h"                       /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */
#include "stddef.h"                         /* offsetof() definition          */

#if defined(OSPI_LINE_HAS_PERIPH_1)

/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief Count of read-back iterations of a wait on a register bit */
#define OSPI_REG_WAIT_TIMEOUT_RAW      ( 10000u )

/** \brief Register value without any bit set */
#define OSPI_REG_BITS_CLEAR            ( 0u )

/** \brief Data byte returned for an invalid instance */
#define OSPI_REG_DATA_BYTE_CLEAR       ( 0u )

#if defined(OSPI_LINE_XSPI)
/** \brief Instances and I/O manager of STM32H7R / STM32H7S */
#define OSPI_REG_INSTANCE_1            ( XSPI1 )
#define OSPI_REG_INSTANCE_2            ( XSPI2 )
#define OSPI_REG_IO_MANAGER            ( XSPIM )
#else
/** \brief Instances and I/O manager of STM32H72x / H73x / H7A3 / H7B0 / H7B3 */
#define OSPI_REG_INSTANCE_1            ( OCTOSPI1 )
#define OSPI_REG_INSTANCE_2            ( OCTOSPI2 )
#define OSPI_REG_IO_MANAGER            ( OCTOSPIM )
#endif /* OSPI_LINE_XSPI */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Base address of every available OCTOSPI / XSPI instance, indexed by ospi_PeriphId_t */
static ospi_PeriphReg_t * const ospi_InstanceBase[ OSPI_PERIPH_CNT ] =
{
#if defined(OSPI_LINE_HAS_PERIPH_1)
    OSPI_REG_INSTANCE_1, /**< OSPI_PERIPH_1 base address */
#endif
#if defined(OSPI_LINE_HAS_PERIPH_2)
    OSPI_REG_INSTANCE_2, /**< OSPI_PERIPH_2 base address */
#endif
};

_Static_assert( ( sizeof( ospi_InstanceBase ) / sizeof( ospi_PeriphReg_t * ) ) == OSPI_PERIPH_CNT,
                 "Ospi_Reg: ospi_InstanceBase has incorrect size." );


/** \brief Byte offset of every used OCTOSPI register inside OCTOSPI_TypeDef, indexed by ospi_RegId_t */
static const uint32_t ospi_RegOffset[ OSPI_REG_CNT ] =
{
    offsetof( ospi_PeriphReg_t, CR    ), /**< OSPI_REG_CR    */
    offsetof( ospi_PeriphReg_t, DCR1  ), /**< OSPI_REG_DCR1  */
    offsetof( ospi_PeriphReg_t, DCR2  ), /**< OSPI_REG_DCR2  */
    offsetof( ospi_PeriphReg_t, DCR3  ), /**< OSPI_REG_DCR3  */
    offsetof( ospi_PeriphReg_t, DCR4  ), /**< OSPI_REG_DCR4  */
    offsetof( ospi_PeriphReg_t, SR    ), /**< OSPI_REG_SR    */
    offsetof( ospi_PeriphReg_t, FCR   ), /**< OSPI_REG_FCR   */
    offsetof( ospi_PeriphReg_t, DLR   ), /**< OSPI_REG_DLR   */
    offsetof( ospi_PeriphReg_t, AR    ), /**< OSPI_REG_AR    */
    offsetof( ospi_PeriphReg_t, DR    ), /**< OSPI_REG_DR    */
    offsetof( ospi_PeriphReg_t, PSMKR ), /**< OSPI_REG_PSMKR */
    offsetof( ospi_PeriphReg_t, PSMAR ), /**< OSPI_REG_PSMAR */
    offsetof( ospi_PeriphReg_t, PIR   ), /**< OSPI_REG_PIR   */
    offsetof( ospi_PeriphReg_t, CCR   ), /**< OSPI_REG_CCR   */
    offsetof( ospi_PeriphReg_t, TCR   ), /**< OSPI_REG_TCR   */
    offsetof( ospi_PeriphReg_t, IR    ), /**< OSPI_REG_IR    */
    offsetof( ospi_PeriphReg_t, ABR   ), /**< OSPI_REG_ABR   */
    offsetof( ospi_PeriphReg_t, LPTR  ), /**< OSPI_REG_LPTR  */
    offsetof( ospi_PeriphReg_t, WCCR  ), /**< OSPI_REG_WCCR  */
    offsetof( ospi_PeriphReg_t, WTCR  ), /**< OSPI_REG_WTCR  */
    offsetof( ospi_PeriphReg_t, WIR   ), /**< OSPI_REG_WIR   */
    offsetof( ospi_PeriphReg_t, WABR  ), /**< OSPI_REG_WABR  */
    offsetof( ospi_PeriphReg_t, HLCR  ), /**< OSPI_REG_HLCR  */
};

_Static_assert( ( sizeof( ospi_RegOffset ) / sizeof( uint32_t ) ) == OSPI_REG_CNT,
                 "Ospi_Reg: ospi_RegOffset has incorrect size." );

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Builds the register address of an instance / register pair
 *
 * \param periphId [in] : Instance identification.
 * \param regId    [in] : Register identification.
 *
 * \return Address of the register, or OSPI_NULL_PTR for an invalid parameter.
 */
static volatile uint32_t * Ospi_Reg_GetAddr( ospi_PeriphId_t periphId, ospi_RegId_t regId )
{
    volatile uint32_t *regAddr = OSPI_NULL_PTR;

    if( ( OSPI_PERIPH_CNT > periphId ) &&
        ( OSPI_REG_CNT    > regId    )    )
    {
        regAddr = (volatile uint32_t *)( (uint8_t *)ospi_InstanceBase[periphId] + ospi_RegOffset[regId] );
    }
    else
    {
        /* Invalid instance or register ID, no address is built */
        regAddr = OSPI_NULL_PTR;
    }

    return ( regAddr );
}

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Sets the register bit(s) with the given mask.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param bitMask  [in] : Mask to apply to the register
 */
void Ospi_Set_RegBit( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t bitMask )
{
    volatile uint32_t *regAddr = Ospi_Reg_GetAddr( periphId, regId );

    if( OSPI_NULL_PTR != regAddr )
    {
        *regAddr |= bitMask;
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Resets the register bit(s) with the given mask.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param bitMask  [in] : Mask to apply to the register
 */
void Ospi_Reset_RegBit( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t bitMask )
{
    volatile uint32_t *regAddr = Ospi_Reg_GetAddr( periphId, regId );

    if( OSPI_NULL_PTR != regAddr )
    {
        *regAddr &= ~bitMask;
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Gets the register bit(s) value with the given mask.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param bitMask  [in] : Mask to apply to the register
 *
 * \return Register bit value with applied mask, OSPI_REG_BITS_CLEAR for an invalid parameter.
 */
uint32_t Ospi_Get_RegBit( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t bitMask )
{
    volatile uint32_t *regAddr  = Ospi_Reg_GetAddr( periphId, regId );
    uint32_t           retValue = OSPI_REG_BITS_CLEAR;

    if( OSPI_NULL_PTR != regAddr )
    {
        retValue = ( *regAddr & bitMask );
    }
    else
    {
        /* Invalid instance or register ID, no bit is set */
        retValue = OSPI_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with the given mask and value.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param regMask  [in] : Mask to apply to the register
 * \param regValue [in] : Value to set in the register
 */
void Ospi_Set_RegVal( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    volatile uint32_t *regAddr = Ospi_Reg_GetAddr( periphId, regId );

    if( OSPI_NULL_PTR != regAddr )
    {
        *regAddr = ( ( *regAddr & ~regMask ) | ( regValue & regMask ) );
    }
    else
    {
        /* Invalid instance or register ID, no action required */
    }
}


/**
 * \brief Gets the register value with the given mask.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param regMask  [in] : Mask to apply to the register
 *
 * \return Register value with applied mask, OSPI_REG_BITS_CLEAR for an invalid parameter.
 */
uint32_t Ospi_Get_RegVal( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t regMask )
{
    volatile uint32_t *regAddr  = Ospi_Reg_GetAddr( periphId, regId );
    uint32_t           retValue = OSPI_REG_BITS_CLEAR;

    if( OSPI_NULL_PTR != regAddr )
    {
        retValue = ( *regAddr & regMask );
    }
    else
    {
        /* Invalid instance or register ID, no bit is set */
        retValue = OSPI_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Gets the address of a register (the source or the destination address of a DMA transfer).
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 *
 * \return Address of the register, 0 for an invalid parameter.
 */
ospi_Address_t Ospi_Get_RegAddress( ospi_PeriphId_t periphId, ospi_RegId_t regId )
{
    volatile uint32_t *regAddr = Ospi_Reg_GetAddr( periphId, regId );
    ospi_Address_t     address = 0u;

    if( OSPI_NULL_PTR != regAddr )
    {
        address = (ospi_Address_t)(uintptr_t)regAddr;
    }
    else
    {
        /* Invalid instance or register ID, no address */
        address = 0u;
    }

    return ( address );
}


/**
 * \brief Reads one byte from the data register (the FIFO of the interface is accessed byte-wise).
 *
 * \param periphId [in] : OCTOSPI instance ID
 *
 * \return Byte read from the data register, 0 for an invalid instance.
 */
ospi_Data_t Ospi_Get_DataByte( ospi_PeriphId_t periphId )
{
    volatile uint32_t *regAddr  = Ospi_Reg_GetAddr( periphId, OSPI_REG_DR );
    ospi_Data_t        dataByte = OSPI_REG_DATA_BYTE_CLEAR;

    if( OSPI_NULL_PTR != regAddr )
    {
        dataByte = *(volatile ospi_Data_t *)regAddr;
    }
    else
    {
        /* Invalid instance, no data */
        dataByte = OSPI_REG_DATA_BYTE_CLEAR;
    }

    return ( dataByte );
}


/**
 * \brief Writes one byte to the data register (the FIFO of the interface is accessed byte-wise).
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param dataByte [in] : Byte to write
 */
void Ospi_Set_DataByte( ospi_PeriphId_t periphId, ospi_Data_t dataByte )
{
    volatile uint32_t *regAddr = Ospi_Reg_GetAddr( periphId, OSPI_REG_DR );

    if( OSPI_NULL_PTR != regAddr )
    {
        *(volatile ospi_Data_t *)regAddr = dataByte;
    }
    else
    {
        /* Invalid instance, no action required */
    }
}


/**
 * \brief Waits (bounded) until every bit of the mask is set in the register.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param bitMask  [in] : Mask of the bit(s) to wait for
 *
 * \return OSPI_REQUEST_OK once every bit of the mask is set, OSPI_REQUEST_ERROR on timeout.
 */
ospi_RequestState_t Ospi_Reg_Wait_RegBitSet( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t bitMask )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            bitValue = OSPI_REG_BITS_CLEAR;

    for( uint32_t idx = 0u;
         ( OSPI_REG_WAIT_TIMEOUT_RAW > idx ) &&
         ( bitMask                  != bitValue ) ;
         idx++ )
    {
        bitValue = Ospi_Get_RegBit( periphId, regId, bitMask );
    }

    if( bitMask == bitValue )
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
 * \brief Waits (bounded) until every bit of the mask is cleared in the register.
 *
 * \param periphId [in] : OCTOSPI instance ID
 * \param regId    [in] : OCTOSPI register ID
 * \param bitMask  [in] : Mask of the bit(s) to wait for
 *
 * \return OSPI_REQUEST_OK once every bit of the mask is cleared, OSPI_REQUEST_ERROR on timeout.
 */
ospi_RequestState_t Ospi_Reg_Wait_RegBitClr( ospi_PeriphId_t periphId, ospi_RegId_t regId, uint32_t bitMask )
{
    ospi_RequestState_t retState = OSPI_REQUEST_ERROR;
    uint32_t            bitValue = bitMask;

    for( uint32_t idx = 0u;
         ( OSPI_REG_WAIT_TIMEOUT_RAW > idx ) &&
         ( OSPI_REG_BITS_CLEAR      != bitValue ) ;
         idx++ )
    {
        bitValue = Ospi_Get_RegBit( periphId, regId, bitMask );
    }

    if( OSPI_REG_BITS_CLEAR == bitValue )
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
 * \brief Aborts the running command (the ABORT request) and waits (bounded) until the interface is not busy.
 *
 * \param periphId [in] : OCTOSPI instance ID
 *
 * \return OSPI_REQUEST_OK once the interface is not busy, OSPI_REQUEST_ERROR on timeout.
 */
ospi_RequestState_t Ospi_Reg_Set_Abort( ospi_PeriphId_t periphId )
{
    Ospi_Set_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_ABORT );

    return ( Ospi_Reg_Wait_RegBitClr( periphId, OSPI_REG_SR, OCTOSPI_SR_BUSY ) );
}


/**
 * \brief Disables the interface (the enable bit is cleared) and waits (bounded) until it is not busy.
 *
 * \param periphId [in] : OCTOSPI instance ID
 *
 * \return OSPI_REQUEST_OK once the interface is not busy, OSPI_REQUEST_ERROR on timeout.
 */
ospi_RequestState_t Ospi_Reg_Set_Disable( ospi_PeriphId_t periphId )
{
    Ospi_Reset_RegBit( periphId, OSPI_REG_CR, OCTOSPI_CR_EN );

    return ( Ospi_Reg_Wait_RegBitClr( periphId, OSPI_REG_SR, OCTOSPI_SR_BUSY ) );
}


/**
 * \brief Updates the value of the I/O manager control register with the given mask and value.
 *
 * \param regMask  [in] : Mask to apply to the register
 * \param regValue [in] : Value to set in the register
 */
void Ospi_Set_IoManagerRegVal( uint32_t regMask, uint32_t regValue )
{
#if defined(OSPI_LINE_HAS_IO_MANAGER)
    OSPI_REG_IO_MANAGER->CR = ( ( OSPI_REG_IO_MANAGER->CR & ~regMask ) | ( regValue & regMask ) );
#else
    /* No I/O manager on this device line */
    (void)regMask;
    (void)regValue;
#endif /* OSPI_LINE_HAS_IO_MANAGER */
}


/**
 * \brief Gets the value of the I/O manager control register with the given mask.
 *
 * \param regMask [in] : Mask to apply to the register
 *
 * \return Register value with applied mask, OSPI_REG_BITS_CLEAR if the device line has no I/O manager.
 */
uint32_t Ospi_Get_IoManagerRegVal( uint32_t regMask )
{
    uint32_t retValue = OSPI_REG_BITS_CLEAR;

#if defined(OSPI_LINE_HAS_IO_MANAGER)
    retValue = ( OSPI_REG_IO_MANAGER->CR & regMask );
#else
    /* No I/O manager on this device line */
    (void)regMask;
    retValue = OSPI_REG_BITS_CLEAR;
#endif /* OSPI_LINE_HAS_IO_MANAGER */

    return ( retValue );
}


/**
 * \brief Writes the configuration register of a port of the I/O manager (OCTOSPIM_PCR1 / PCR2 of STM32H72x / H73x /
 *        H7A3 / H7B0 / H7B3: the source instance and the enable of the clock, DQS, NCS and data signals of the port).
 *
 * \param portId   [in] : Port of the I/O manager
 * \param regValue [in] : Value of the register
 */
void Ospi_Set_IoManagerPortReg( ospi_IoPortId_t portId, uint32_t regValue )
{
#if defined(OCTOSPIM_PCR_CLKEN)
    if( OSPI_IO_PORT_CNT > portId )
    {
        OCTOSPIM->PCR[ portId ] = regValue;
    }
    else
    {
        /* Invalid port, no action required */
    }
#else
    /* No port configuration register on this device line */
    (void)portId;
    (void)regValue;
#endif /* OCTOSPIM_PCR_CLKEN */
}


/**
 * \brief Reads the configuration register of a port of the I/O manager (OCTOSPIM_PCR1 / PCR2).
 *
 * \param portId [in] : Port of the I/O manager
 *
 * \return Value of the register, OSPI_REG_BITS_CLEAR for an invalid port or a line without the register.
 */
uint32_t Ospi_Get_IoManagerPortReg( ospi_IoPortId_t portId )
{
    uint32_t retValue = OSPI_REG_BITS_CLEAR;

#if defined(OCTOSPIM_PCR_CLKEN)
    if( OSPI_IO_PORT_CNT > portId )
    {
        retValue = OCTOSPIM->PCR[ portId ];
    }
    else
    {
        /* Invalid port, no bit is set */
        retValue = OSPI_REG_BITS_CLEAR;
    }
#else
    /* No port configuration register on this device line */
    (void)portId;
    retValue = OSPI_REG_BITS_CLEAR;
#endif /* OCTOSPIM_PCR_CLKEN */

    return ( retValue );
}

#endif /* OSPI_LINE_HAS_PERIPH_1 */
