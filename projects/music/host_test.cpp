#include "music_test.hpp"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

MusicPlayer::PlaybackState MusicPlayer::state{};
using MusicBench::Command;
struct Capture {
    static constexpr int period = 4250;
    bool enabled = false;
    unsigned starts = 0, stops = 0;
    int diff = 0;
    void compare(int a, int b, int c) {
        assert(a + b == period && c == period / 2);
        assert(std::abs(a - b) <= 2 * (period / 250));
        diff = a - b;
    }
    void arm() { assert(!enabled && diff == 0); enabled = true; ++starts; }
    void stop() { assert(enabled); enabled = false; diff = 0; ++stops; }
};

int main() {
    MusicBench::Player player;
    Capture pwm;
    player.tick(Command::Play, 0, false, true, pwm);
    assert(!pwm.enabled);
    std::vector<int> voltage;
    for (unsigned i = 1; i < 10000; ++i) {
        const auto command = (i == 1 || i == 301) ? Command::Play : Command::None;
        player.tick(command, i, false, true, pwm);
        voltage.push_back(pwm.diff);
    }
    assert(pwm.starts == 1 && pwm.stops == 1 && !pwm.enabled);
    const auto check_hz = [&](int begin, int end, float expected) {
        int crossings = 0, last = 0;
        for (int i = begin; i < end; ++i) {
            if (!voltage[i]) continue;
            if (last < 0 && voltage[i] > 0) ++crossings;
            last = voltage[i];
        }
        const float hz = crossings * 20000.0f / (end - begin);
        assert(std::abs(hz - expected) < 15.0f);
        std::printf("expected %.0f Hz, measured %.1f Hz\n", expected, hz);
    };
    check_hz(20, 2380, 410);
    check_hz(3240, 5180, 590);
    check_hz(6050, 8780, 760);
    for (int i = 2450; i < 3160; ++i) assert(voltage[i] == 0);
    for (int i = 5270; i < 5980; ++i) assert(voltage[i] == 0);
    for (int i = 8850; i < 9999; ++i) assert(voltage[i] == 0);

    player.tick(Command::Play, 10001, false, true, pwm);
    player.tick(Command::Stop, 10002, false, true, pwm);
    assert(!pwm.enabled);
    player.tick(Command::Play, 10003, false, true, pwm);
    player.tick(Command::None, 10004, true, true, pwm);
    assert(!pwm.enabled);
    player.tick(Command::Play, 10005, false, true, pwm);
    player.tick(Command::None, 10006, false, false, pwm);
    assert(!pwm.enabled);
    player.tick(Command::Play, 10007, false, true, pwm);
    for (int i = 0; i < 4; ++i) player.tick(Command::None, 10007, false, true, pwm);
    assert(!pwm.enabled && pwm.starts == pwm.stops);
    std::puts("PWM bounds, rests, completion, repeat request, stop, fault, overcurrent and stale ADC passed");
}
