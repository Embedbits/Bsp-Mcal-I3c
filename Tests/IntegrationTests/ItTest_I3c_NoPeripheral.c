/**
 * \author Mr.Nobody
 * \file ItTest_I3c_NoPeripheral.c
 * \ingroup I3c
 * \brief Integration test of the I3c module on the STM32H7 boards without I3C.
 *
 * Only STM32H7R3 / H7R7 / H7S3 / H7S7 have the I3C (ItTest_I3c.c). On the other STM32H7 lines the module
 * rejects every request without touching the hardware: the test runs the requests on the target and
 * checks that they return I3C_REQUEST_ERROR without a fault.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "I3c_Port.h"                       /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Value preset into the outputs of the getters (must stay unchanged) */
#define IT_I3C_PRESET                       ( 0x5Au )

/* ========================== LOCAL VARIABLES =============================== */

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* No action required */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* ============================== TEST CASES ================================= */

/**
 * \brief On a line without I3C the module rejects the requests without a fault.
 *
 * \par Expected results
 * I3c_Get_DefaultConfig(), I3c_Init(), I3c_Set_BusInit(), I3c_Get_OwnAddress() and I3c_InitSclGpio() return
 * I3C_REQUEST_ERROR, the output of the getter is not changed, I3c_Task() returns.
 */
void It_I3c_NoPeripheral_Requests_ReturnError( void )
{
    i3c_Config_t  config  = { 0 };
    i3c_Address_t address = IT_I3C_PRESET;

    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Init( &config ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Set_BusInit( I3C_PERIPH_1 ) );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_Get_OwnAddress( I3C_PERIPH_1, &address ) );
    TEST_ASSERT_EQUAL_UINT8( IT_I3C_PRESET, address );
    TEST_ASSERT_EQUAL( I3C_REQUEST_ERROR, I3c_InitSclGpio( I3C_SCL_PIN_UNUSED ) );

    I3c_Task();
}
