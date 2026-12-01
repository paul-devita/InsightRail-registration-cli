// Copyright (c) 2026 INSIGHT RAIL LLC. All rights reserved.

#include <CrownLineImpl.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <vector>

using namespace CrownLine::detail;

std::vector<double> CrownLine::detail::representativeProfile(
    const HeightMapView &map
) {
    // result vector, of size |transverse|
    std::vector<double> result;
    result.reserve(map.height);

    // maintain a scratch vector to find the median per each transverse y coordinate
    std::vector<double> scratch;
    scratch.reserve(map.width); // reserve longitudinal amount of elements within the vector

    // keep y (transverse) direction fixed, and find the median along the x (longitudinal) portion of the rail
    for (size_t y = 0; y < map.height; y++) { // todo: modify this to work with an AOI rather than the whole image
        // clear the vector
        scratch.clear();

        // first copy the elements from this row, adding only valid points
        for (size_t x = 0; x < map.width; x++)
            if (const double z = map.data[y * map.width + x]; std::isfinite(z))
                scratch.push_back(z);

        // if there are no valid points, add NaN to the result vector and continue
        if (scratch.size() == 0) {
            result.push_back(std::nan(""));
            continue;
        }

        // calculate the median using the scratch vector and std::nth_element
        double median;

        const size_t middle = scratch.size() / 2;
        std::ranges::nth_element(
            scratch.begin(),
            scratch.begin() + middle,
            scratch.end()
        );
        const double upper = scratch.at(middle);

        // if the width is even, find the maximum within [0, mid) and average them
        if (scratch.size() % 2 == 0) {
            const double lower = *std::ranges::max_element(
                scratch.begin(),
                scratch.begin() + middle
            );

            median = std::midpoint(upper, lower);
        }
        // if the width is odd, upper if the median
        else {
            median = upper;
        }

        // add the median to the result vector and clear the scratch data
        result.push_back(median);
    }

    // after we have processed all transverse positions, return the vector
    return result;
}
