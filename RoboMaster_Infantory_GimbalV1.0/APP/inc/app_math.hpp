#ifndef APP_MATH_HPP
#define APP_MATH_HPP

#include "arm_math.h"

#include <stdint.h>
#include <string.h>

/**
 * Thin scalar helpers built on top of CMSIS-DSP / IEEE-754 checks.
 * ARM_Math provides trig/sqrt/vector primitives, but no scalar equivalents
 * for isfinite/remainder/round-to-int, so those stay local and header-only.
 */
namespace AppMath
{
inline bool IsFinite(float Value)
{
    uint32_t Bits = 0U;
    memcpy(&Bits, &Value, sizeof(Bits));
    return (Bits & 0x7F800000UL) != 0x7F800000UL;
}

inline float Abs(float Value)
{
    return Value < 0.0f ? -Value : Value;
}

inline float Min(float A, float B)
{
    return A < B ? A : B;
}

inline float Max(float A, float B)
{
    return A > B ? A : B;
}

inline float Clamp(float Value, float Minimum, float Maximum)
{
    return Value < Minimum ? Minimum : (Value > Maximum ? Maximum : Value);
}

/** Nearest-integer remainder Value - N * Divisor, matching angle wrapping needs. */
inline float Remainder(float Value, float Divisor)
{
    if (!IsFinite(Value) || !IsFinite(Divisor) || Divisor == 0.0f)
    {
        return Value;
    }
    const float Ratio = Value / Divisor;
    const float Rounded = Ratio >= 0.0f
                              ? (float)(int32_t)(Ratio + 0.5f)
                              : (float)(int32_t)(Ratio - 0.5f);
    return Value - Rounded * Divisor;
}

inline int32_t RoundToInt(float Value)
{
    if (!IsFinite(Value))
    {
        return 0;
    }
    return Value >= 0.0f ? (int32_t)(Value + 0.5f) : (int32_t)(Value - 0.5f);
}
} // namespace AppMath

#endif
