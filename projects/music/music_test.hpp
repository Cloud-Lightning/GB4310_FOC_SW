#pragma once

#include "MusicPlayer.hpp"
#include "Trig_Q15.hpp"
#include <cstdint>

namespace MusicBench {
enum class Command { None, Play, Stop };

// Called once per 20 kHz TIM1 reload. PWM is driven on a fixed axis.
class Player {
    uint32_t previous_sample = 0;
    unsigned stale_ticks = 4;
    uint32_t phase = 0;
    unsigned divider = 0;
    float hz = 0;
    bool active = false;
public:
    template<class Output>
    void tick(Command command, uint32_t sample, bool fault, bool current_ok, Output& out) {
        if (sample != previous_sample) {
            stale_ticks = 0;
            previous_sample = sample;
        } else if (stale_ticks < 4) {
            ++stale_ticks;
        }
        if (command == Command::Stop || fault || !current_ok || stale_ticks >= 4) {
            if (active) {
                MusicPlayer::Stop();
                out.stop();
                active = false;
            }
            return;
        }
        if (!active) {
            if (command != Command::Play) return;
            MusicPlayer::Play();
            phase = 0;
            divider = 0;
            out.compare(out.period / 2, out.period / 2, out.period / 2);
            out.arm();
            active = true;
        }
        if (divider == 0) {
            float amplitude;
            MusicPlayer::GetAudioParams(hz, amplitude);
            if (!MusicPlayer::state.playing) {
                out.stop();
                active = false;
                return;
            }
        }
        divider ^= 1U; // Score durations use the original player's 10 kHz time base.
        phase += static_cast<uint32_t>(hz) * 65536U / 20000U;
        const int swing = hz > 0 ? q15_sin(static_cast<uint16_t>(phase)) * (out.period / 250) / 32768 : 0;
        const int half = out.period / 2;
        out.compare(half + swing, half - swing, half);
    }
};
} // namespace MusicBench
