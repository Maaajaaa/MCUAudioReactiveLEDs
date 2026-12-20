#pragma once

#include <algorithm>
#include <cmath>

float fclampf(float value, float minVal, float maxVal);

float toDecibels(float magnitude);

float toMagnitude(float decibels);