#pragma once

// Copy to backend_config.h (see .gitignore). Pond id must match ESP32 `kPondIdDb`.
#define BACKEND_AMMONIA_POST_URL "http://136.112.99.103/smart_prawn_parameters.php"
#define BACKEND_POND_NAME "PND-001"
#define BACKEND_READINGS_GET_URL BACKEND_AMMONIA_POST_URL "?pond_name=" BACKEND_POND_NAME
#ifndef BACKEND_BOOT_WAIT_MS
#define BACKEND_BOOT_WAIT_MS 0UL
#endif
/** One-time color sampling window after Wi-Fi (ms). */
#ifndef BACKEND_COLOR_SAMPLE_MS
#define BACKEND_COLOR_SAMPLE_MS 10000UL
#endif
