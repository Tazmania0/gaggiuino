#ifndef GAGGIA_V2_VALVE_H
#define GAGGIA_V2_VALVE_H

// Provisional empty-group baseline from docs/GaggiaV2valveDrop.csv.
// Flow was requested in manual brew, not independently measured at each point.
// Retain the old 4.8 bar zero-flow anchor and cap the high-flow loss at 6.7 bar.
// The 5 ml/s point varied between 6.6 and 6.7 bar; 6..8 ml/s all read 6.7 bar.
// Those requests may represent the same delivered flow once the pump is full on.
// Use 6.65 bar at 5 ml/s and approach the observed 6.7 bar region at 6 ml/s.
// This upper region is a bounded modeling assumption, not proof of delivered flow.
// Treat the curve as the whole empty-group loss (valve plus shower screen), since
// that is what upstream pressure measures with no portafilter fitted.
// This is separate from pump.cpp's pressure-to-volume-per-click model, whose
// high-pressure correction remains in use to estimate the flow supplied here.
constexpr float gaggiaV2ValvePressure(float flow) {
    struct Point { float flow; float pressure; };
    constexpr Point points[] = {
        {0.0f, 4.8f},
        {0.1f, 5.0f},
        {0.2f, 5.4f},
        {0.3f, 5.6f},
        {0.5f, 5.7f},
        {1.0f, 5.9f},
        {2.0f, 6.2f},
        {3.0f, 6.3f},
        {4.0f, 6.5f},
        {5.0f, 6.65f},
        {6.0f, 6.7f}
    };
    constexpr unsigned int pointCount = sizeof(points) / sizeof(points[0]);
    // Zero flow was not measured. Keep the previous opening-pressure assumption
    // and interpolate to the first observation; do not extrapolate below zero.
    if (flow <= points[0].flow) return points[0].pressure;
    // At and above 6 ml/s, keep the loss at 6.7 bar. Puck resistance continues
    // to use measured upstream pressure minus this loss, with no upper flow cutoff.
    if (flow >= points[pointCount - 1].flow) return points[pointCount - 1].pressure;

    // Interpolation preserves the observed steep low-flow rise without imposing
    // a global polynomial. Keep the points strictly ordered by increasing flow.
    unsigned int upper = 1;
    while (upper + 1 < pointCount && flow > points[upper].flow) {
        ++upper;
    }
    // Interpolate up to the cap. Extending the last slope previously
    // implied 7.3 bar at 8 ml/s, an unsupported operating point for this setup.
    // Bounding the result also avoids the old quadratic's high-flow downturn.
    const Point& low = points[upper - 1];
    const Point& high = points[upper];
    return low.pressure + (flow - low.flow) * (high.pressure - low.pressure) / (high.flow - low.flow);
}

#endif
