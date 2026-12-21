// SPDX-License-Identifier: Apache-2.0
/**
 * @file map_storage_test_checks.h
 * @brief Check storage invariants and expected exceptions in map tests.
 */

#ifndef MAP_STORAGE_TEST_CHECKS_H
#define MAP_STORAGE_TEST_CHECKS_H

#include <stdexcept>

inline void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

template <class Error, class Action> void Throws(Action action)
{
    try
    {
        action();
    }
    catch (const Error&)
    {
        return;
    }
    throw std::runtime_error("Expected storage contract exception");
}

#endif  // MAP_STORAGE_TEST_CHECKS_H
