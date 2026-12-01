#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include "axis.h"
#include "motion_control.h"
#include "can_driver.h"

extern axis_t axis_x;
extern axis_t axis_z;

extern motion_auth_state_t test_x_auth;
extern motion_auth_state_t test_z_auth;
extern bool test_x_permitted;
extern bool test_z_permitted;
extern bool test_x_enable_active;
extern bool test_z_enable_active;

extern bool Test_CAN_IsAllowed(
    const CAN_TxHeaderTypeDef *header,
    const uint8_t *data);

static int passed = 0;
static int failed = 0;

static void check(const char *name, bool actual, bool expected)
{
    if (actual == expected) {
        printf("PASS: %s\n", name);
        passed++;
    } else {
        printf("FAIL: %s (expected %d, got %d)\n",
               name, expected, actual);
        failed++;
    }
}

static bool test_rpdo1(axis_t *axis, uint16_t cw,
                       uint8_t mode, uint32_t submode)
{
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = axis->rpdo1_cob_id;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 7U;

    uint8_t data[8] = {
        (uint8_t)cw,
        (uint8_t)(cw >> 8),
        mode,
        (uint8_t)submode,
        (uint8_t)(submode >> 8),
        (uint8_t)(submode >> 16),
        (uint8_t)(submode >> 24),
        0U
    };

    return Test_CAN_IsAllowed(&header, data);
}


static bool test_nmt(uint8_t command, uint8_t node)
{
    CAN_TxHeaderTypeDef header = {0};
    header.StdId = 0x000U;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 2U;

    uint8_t data[8] = {command, node};
    return Test_CAN_IsAllowed(&header, data);
}

int main(void)
{
    axis_x.drive_submode_0x3202 = 9U;
    axis_z.drive_submode_0x3202 = 9U;

    test_x_auth = MOTION_AUTH_INITIALIZING;
    test_x_permitted = true;

    axis_x.cia402_state = CIA402_STATE_READY_TO_SWITCH_ON;

    check("Shutdown during initialization",
          test_rpdo1(&axis_x, 0x0006U, 1U, 9U), true);

    check("Switch On during initialization",
          test_rpdo1(&axis_x, 0x0007U, 1U, 9U), true);

    check("Enable Operation before SWITCHED ON",
          test_rpdo1(&axis_x, 0x000FU, 1U, 9U), false);

    axis_x.cia402_state = CIA402_STATE_SWITCHED_ON;

    check("Enable Operation without flag",
          test_rpdo1(&axis_x, 0x000FU, 1U, 9U), false);

    test_x_enable_active = true;

    check("Enable Operation with authorization",
          test_rpdo1(&axis_x, 0x000FU, 1U, 9U), true);

    check("Wrong submode rejected",
          test_rpdo1(&axis_x, 0x000FU, 1U, 8U), false);

    check("Wrong mode rejected",
          test_rpdo1(&axis_x, 0x000FU, 3U, 9U), false);

    check("New setpoint during initialization rejected",
          test_rpdo1(&axis_x, 0x001FU, 1U, 9U), false);

    CAN_TxHeaderTypeDef rpdo2 = {0};
    rpdo2.StdId = axis_x.rpdo2_cob_id;
    rpdo2.IDE = CAN_ID_STD;
    rpdo2.RTR = CAN_RTR_DATA;
    rpdo2.DLC = 8U;

    uint8_t target[8] = {0};

    check("RPDO2 during initialization rejected",
          Test_CAN_IsAllowed(&rpdo2, target), false);

    test_z_auth = MOTION_AUTH_INITIALIZING;
    test_z_permitted = false;
    test_z_enable_active = true;
    axis_z.cia402_state = CIA402_STATE_SWITCHED_ON;

    check("Z enabling without permission rejected",
          test_rpdo1(&axis_z, 0x000FU, 1U, 9U), false);

    /* Stop/shutdown requests are allowed without motion authorization.
     * Frame shape, submode and CiA402 mode must still match. */
    test_x_auth = MOTION_AUTH_DISABLED;
    test_x_permitted = false;
    test_x_enable_active = false;
    axis_x.safety_gate_ok = false;
    check("Shutdown while disarmed",
          test_rpdo1(&axis_x, 0x0006U, 1U, 9U), true);
    check("Halt while disarmed",
          test_rpdo1(&axis_x, 0x010FU, 1U, 9U), true);
    test_x_auth = MOTION_AUTH_FAULT;
    check("Shutdown after software fault",
          test_rpdo1(&axis_x, 0x0006U, 1U, 9U), true);
    check("Halt after software fault",
          test_rpdo1(&axis_x, 0x010FU, 1U, 9U), true);
    check("Stop with wrong submode rejected",
          test_rpdo1(&axis_x, 0x0006U, 1U, 8U), false);
    check("Stop with wrong mode rejected",
          test_rpdo1(&axis_x, 0x010FU, 3U, 9U), false);
    check("Z shutdown permitted while Z motion disabled",
          test_rpdo1(&axis_z, 0x0006U, 1U, 9U), true);
    check("Z new setpoint still blocked",
          test_rpdo1(&axis_z, 0x001FU, 1U, 9U), false);



    /* NMT authorization tests for the X-only build. */
    check("NMT Start X allowed",
          test_nmt(0x01U, 1U), true);
    check("NMT Start Z rejected",
          test_nmt(0x01U, 3U), false);
    check("NMT broadcast Start rejected",
          test_nmt(0x01U, 0U), false);
    check("NMT Stop X rejected",
          test_nmt(0x02U, 1U), false);
    check("NMT Pre-operational X rejected",
          test_nmt(0x80U, 1U), false);

    printf("\nResults: %d passed, %d failed\n", passed, failed);

    return failed == 0 ? 0 : 1;
}
