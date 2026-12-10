#pragma once

// USB firmware-info fields shared with the released applications.
#define BUILD_DATE_YYYYMMDD 20261203UL
#define BUILD_TIME_HHMMSS 0UL
#ifdef GB4310_MUSIC_TEST
#define BUILD_GIT_HASH "gb4310-tone"
#else
#define BUILD_GIT_HASH "gb4310-foc"
#endif
