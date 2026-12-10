#pragma once

#include <stdint.h>

struct MusicNote {
    uint16_t freq;
    uint16_t duration;
};

// Original three-tone bench signal. Duration units are 10 ms at the player tick rate.
constexpr MusicNote bench_score[] = {
    {410, 12}, {0, 4}, {590, 10}, {0, 4}, {760, 14}, {0, 0}
};
constexpr unsigned MUSIC_LENGTH = sizeof(bench_score) / sizeof(MusicNote);
