#pragma once
// Keep disabled until measured on this vehicle. Time includes feeder and flight.
#define KUST_HIT_MS 0
#define KUST_PITCH_DEG 0.0f
#define KUST_ENABLE_FEED 0
#if KUST_HIT_MS < 0 || KUST_HIT_MS > 1000 || (KUST_ENABLE_FEED && !KUST_HIT_MS)
#error "Invalid or missing KUST calibration"
#endif
