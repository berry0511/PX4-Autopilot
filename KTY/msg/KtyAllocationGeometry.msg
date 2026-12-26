# Actual single-matrix quad geometry after PX4 weak-row removal.
uint64 timestamp # [us] applied configuration, before the first affected motor output
float32[24] effectiveness # [6 x 4] row-major, PX4 R/P/Y/X/Y/Z by motor
bool valid # supported single forward-only quad layout
