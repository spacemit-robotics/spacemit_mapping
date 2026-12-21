// SPDX-License-Identifier: Apache-2.0
/**
 * @file geometry_test_checks.h
 * @brief Check geometric tolerances and expected errors in geometry tests.
 */

#ifndef GEOMETRY_TEST_CHECKS_H
#define GEOMETRY_TEST_CHECKS_H

#include <cmath>
#include <stdexcept>

inline void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

inline void Near(float actual, float expected, float tolerance = 1.0e-5F)
{
    Require(std::isfinite(actual) && std::isfinite(expected) &&
            std::abs(actual - expected) <= tolerance,
        "Finite values exceed the geometry tolerance");
}

template <class Error = std::invalid_argument, class Action> void Throws(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected contract exception");
}

#endif  // GEOMETRY_TEST_CHECKS_H
