#include "axis.h"
#include "motion_control.h"

/* Simulated axes: no physical motors involved. */
axis_t axis_x = AXIS_INIT(1U);
axis_t axis_z = AXIS_INIT(3U);

/* Controlled by the test cases. */
motion_auth_state_t test_x_auth = MOTION_AUTH_DISABLED;
motion_auth_state_t test_z_auth = MOTION_AUTH_DISABLED;

bool test_x_permitted = false;
bool test_z_permitted = false;

bool test_x_enable_active = false;
bool test_z_enable_active = false;

motion_auth_state_t Motion_GetAuthState(const axis_t *axis)
{
    if (axis == &axis_x)
        return test_x_auth;

    if (axis == &axis_z)
        return test_z_auth;

    return MOTION_AUTH_DISABLED;
}

bool Motion_IsPermitted(const axis_t *axis)
{
    if (axis == &axis_x)
        return test_x_permitted;

    if (axis == &axis_z)
        return test_z_permitted;

    return false;
}

bool Motion_IsEnableSequenceActive(const axis_t *axis)
{
    if (axis == &axis_x)
        return test_x_enable_active;

    if (axis == &axis_z)
        return test_z_enable_active;

    return false;
}

bool test_system_armed = false;
bool Motion_IsSystemArmed(void) { return test_system_armed; }
