#include "app_leg_angle_target.hpp"
#include <stdint.h>

/* Auto-generated from static equilibrium with fore-aft CoM offset -23.000000 mm. */
const LegAngleTargetParam_t LegAngleTargetTable[LEG_ANGLE_TARGET_TABLE_COUNT] = {
    {0.150f, -0.148726965f},
    {0.155f, -0.143895361f},
    {0.160f, -0.139368805f},
    {0.165f, -0.135119203f},
    {0.170f, -0.131121822f},
    {0.175f, -0.127354792f},
    {0.180f, -0.123798710f},
    {0.185f, -0.120436297f},
    {0.190f, -0.117252116f},
    {0.195f, -0.114232330f},
    {0.200f, -0.111364503f},
    {0.205f, -0.108637422f},
    {0.210f, -0.106040958f},
    {0.215f, -0.103565928f},
    {0.220f, -0.101203993f},
    {0.225f, -0.098947562f},
    {0.230f, -0.096789710f},
    {0.235f, -0.094724105f},
    {0.240f, -0.092744948f},
    {0.245f, -0.090846914f},
    {0.250f, -0.089025111f},
    {0.255f, -0.087275030f},
    {0.260f, -0.085592513f},
    {0.265f, -0.083973716f},
    {0.270f, -0.082415083f},
    {0.275f, -0.080913318f},
    {0.280f, -0.079465360f},
    {0.285f, -0.078068366f},
    {0.290f, -0.076719690f},
    {0.295f, -0.075416863f},
    {0.300f, -0.074157587f},
    {0.305f, -0.072939718f},
    {0.310f, -0.071761223f},
    {0.315f, -0.070620243f},
    {0.320f, -0.069515007f},
    {0.325f, -0.068443859f},
    {0.330f, -0.067405245f},
    {0.335f, -0.066397704f},
    {0.340f, -0.065419862f},
    {0.345f, -0.064470422f},
    {0.350f, -0.063548165f}
};

LegAngleTargetParam_t LegAngleTarget_GetParam(float leg_length_m) {
    if (leg_length_m <= LegAngleTargetTable[0].leg_length_m) return LegAngleTargetTable[0];
    if (leg_length_m >= LegAngleTargetTable[LEG_ANGLE_TARGET_TABLE_COUNT - 1U].leg_length_m) return LegAngleTargetTable[LEG_ANGLE_TARGET_TABLE_COUNT - 1U];
    uint32_t lower = (uint32_t)((leg_length_m - LEG_ANGLE_TARGET_MIN_LENGTH_M) / LEG_ANGLE_TARGET_LENGTH_STEP_M);
    if (lower >= LEG_ANGLE_TARGET_TABLE_COUNT - 1U) lower = LEG_ANGLE_TARGET_TABLE_COUNT - 2U;
    const LegAngleTargetParam_t &lo = LegAngleTargetTable[lower];
    const LegAngleTargetParam_t &hi = LegAngleTargetTable[lower + 1U];
    const float ratio = (leg_length_m - lo.leg_length_m) / (hi.leg_length_m - lo.leg_length_m);
    return {leg_length_m, lo.theta_target_rad + (hi.theta_target_rad - lo.theta_target_rad) * ratio};
}

float LegAngleTarget_GetTheta(float leg_length_m) { return LegAngleTarget_GetParam(leg_length_m).theta_target_rad; }
