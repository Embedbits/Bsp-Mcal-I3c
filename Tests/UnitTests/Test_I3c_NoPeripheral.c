/**
 * \author Mr.Nobody
 * \file Test_I3c_NoPeripheral.c
 * \ingroup I3c
 * \brief Unit tests of the I3c module on the STM32H7 lines without I3C.
 *
 * Only STM32H7R3 / H7R7 / H7S3 / H7S7 have the I3C (Test_I3c.c). On the other STM32H7 lines every
 * function of the interface returns I3C_REQUEST_ERROR, I3c_Task() does nothing and the outputs of the
 * getters are not changed. The RCC / NVIC / GPIO / GPDMA modules are mocked by CMock: a call of one of
 * them would fail the test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "I3c_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Major version of the module */
#define UT_I3C_VERSION_MAJOR                ( 1u )

/** Value preset into the outputs of the getters (must stay unchanged) */
#define UT_I3C_PRESET                       ( 0x5Au )

/** Address and data used by the requests */
#define UT_I3C_ADDR                         ( 0x30u )
#define UT_I3C_DATA_CNT                     ( 2u )
#define UT_I3C_PRIO                         ( 3u )

/* ========================= EXPORTED MACROS ================================ */

/* ========================= LOCAL VARIABLES ================================ */

/* ============================= SETUP / TEARDOWN =========================== */

void setUp( void )
{
    /* No action required */
}


void tearDown( void )
{
    /* No action required */
}

/* ============================== TEST CASES ================================= */

/**
 * \brief Verifies the module management functions on a line without I3C.
 *
 * \par Expected results
 * The version is returned; I3c_Init(), I3c_Deinit(), I3c_Get_DefaultConfig() and I3c_Get_BusFreq() return
 * I3C_REQUEST_ERROR, the outputs are not changed, I3c_Task() calls no module; no clock source exists.
 */
void Ut_I3c_NoPeripheral_ManagementRequests_ReturnError( void )
{
    i3c_Config_t        config  = { 0 };
    i3c_FreqHz_t        ppFreq  = UT_I3C_PRESET;
    i3c_FreqHz_t        odFreq  = UT_I3C_PRESET;
    i3c_ModuleVersion_t version = I3c_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( UT_I3C_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT32( 0u, I3C_CLK_SRC_CNT );

    config.OwnAddress = UT_I3C_PRESET;
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Init( &config ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Init( I3C_NULL_PTR ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Deinit( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL_UINT8( UT_I3C_PRESET, config.OwnAddress );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_BusFreq( I3C_PERIPH_1, &ppFreq, &odFreq ) );
    TEST_ASSERT_EQUAL_UINT32( UT_I3C_PRESET, ppFreq );
    TEST_ASSERT_EQUAL_UINT32( UT_I3C_PRESET, odFreq );

    I3c_Task();
}


/**
 * \brief Verifies the controller functions on a line without I3C.
 *
 * \par Expected results
 * Bus bring-up, device table, transfers, CCCs, in-band interrupt and hot-join requests return
 * I3C_REQUEST_ERROR, the outputs are not changed.
 */
void Ut_I3c_NoPeripheral_ControllerRequests_ReturnError( void )
{
    i3c_Data_t      data[ UT_I3C_DATA_CNT ] = { UT_I3C_PRESET, UT_I3C_PRESET };
    i3c_Device_t    device                  = { 0 };
    i3c_DeviceCnt_t deviceCnt               = UT_I3C_PRESET;
    i3c_XferState_t xferState               = (i3c_XferState_t)UT_I3C_PRESET;
    i3c_XferError_t xferError               = UT_I3C_PRESET;

    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_BusInit( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_DynamicAddressAssign( I3C_PERIPH_1, &deviceCnt ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_DeviceTable( I3C_PERIPH_1, &device, &deviceCnt ) );
    TEST_ASSERT_EQUAL_UINT8( UT_I3C_PRESET, deviceCnt );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_DeviceTable( I3C_PERIPH_1, &device, 1u ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_Write( I3C_PERIPH_1, UT_I3C_ADDR, data, UT_I3C_DATA_CNT ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_Read( I3C_PERIPH_1, UT_I3C_ADDR, data, UT_I3C_DATA_CNT ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR,
                       I3c_Set_WriteRead( I3C_PERIPH_1,
                                          UT_I3C_ADDR,
                                          data,
                                          1u,
                                          data,
                                          1u ) );
    TEST_ASSERT_EQUAL_UINT8( UT_I3C_PRESET, data[ 0u ] );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_XferStop( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_XferState( I3C_PERIPH_1, &xferState ) );
    TEST_ASSERT_EQUAL( UT_I3C_PRESET, xferState );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_XferError( I3C_PERIPH_1, &xferError ) );
    TEST_ASSERT_EQUAL( UT_I3C_PRESET, xferError );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_BroadcastCcc( I3C_PERIPH_1, I3C_CCC_SETMWL, data, 1u ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR,
                       I3c_Set_DirectCcc( I3C_PERIPH_1,
                                          I3C_CCC_ENEC_DIRECT,
                                          UT_I3C_ADDR,
                                          data,
                                          1u,
                                          I3C_DIRECTION_WRITE ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_IbiConfig( I3C_PERIPH_1, UT_I3C_ADDR, I3C_FUNCTION_ACTIVE ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_HotJoinActive( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_HotJoinInactive( I3C_PERIPH_1 ) );
}


/**
 * \brief Verifies the target, interrupt and pin functions on a line without I3C.
 *
 * \par Expected results
 * The target requests, the own address, the interrupt priority and the pin functions return
 * I3C_REQUEST_ERROR, the outputs are not changed; the pin lists have the unused item only.
 */
void Ut_I3c_NoPeripheral_TargetIrqPinRequests_ReturnError( void )
{
    const i3c_TargetConfig_t targetConfig = { 0 };
    i3c_Data_t               data[ UT_I3C_DATA_CNT ] = { UT_I3C_PRESET, UT_I3C_PRESET };
    i3c_Address_t            address = UT_I3C_PRESET;
    i3c_IrqPrio_t            irqPrio = UT_I3C_PRESET;

    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_TargetConfig( I3C_PERIPH_1, &targetConfig ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_IbiRequest( I3C_PERIPH_1, data, 1u ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_HotJoinRequest( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_TargetReadBuffer( I3C_PERIPH_1, data, UT_I3C_DATA_CNT ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_TargetWriteBuffer( I3C_PERIPH_1, data, UT_I3C_DATA_CNT ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_OwnAddress( I3C_PERIPH_1, &address ) );
    TEST_ASSERT_EQUAL_UINT8( UT_I3C_PRESET, address );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_IrqPriority( I3C_PERIPH_1, UT_I3C_PRIO ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_IrqPriority( I3C_PERIPH_1, &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT8( UT_I3C_PRESET, irqPrio );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_InitSclGpio( I3C_SCL_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_InitSdaGpio( I3C_SDA_PIN_UNUSED ) );
}
