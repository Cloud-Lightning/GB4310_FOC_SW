#pragma once

#include "music_data.h"

namespace MusicPlayer {

struct PlaybackState {
    uint16_t note_index;
    uint16_t duration_counter;
    bool playing;
};

extern PlaybackState state;
inline void Init() {
    state.note_index = 0;
    state.duration_counter = 0;
    state.playing = false;
}

inline void Play() {
    state.note_index = 0;
    state.duration_counter = 0;
    state.playing = true;
}

inline void Stop() {
    state.playing = false;
}

inline void GetAudioParams(float &freq_hz, float &amplitude) {
    if (!state.playing) {
        freq_hz = 0.0f;
        amplitude = 0.0f;
        return;
    }
    
    if (state.duration_counter == 0) {
        if (state.note_index >= MUSIC_LENGTH || 
            (bench_score[state.note_index].freq == 0 && 
             bench_score[state.note_index].duration == 0)) {
            state.playing = false;
            freq_hz = 0.0f;
            amplitude = 0.0f;
            return;
        }
        
        const MusicNote &note = bench_score[state.note_index];
        freq_hz = note.freq;
        
        // ✅ 直接使用已缩放的duration（无需再乘系数）
        state.duration_counter = note.duration * 100;
        state.note_index++;
        
        amplitude = (freq_hz > 0) ? 0.8f : 0.0f;
    } else {
        const MusicNote &prev_note = bench_score[state.note_index - 1];
        freq_hz = prev_note.freq;
        amplitude = (freq_hz > 0) ? 0.8f : 0.0f;
        state.duration_counter--;
    }
}

} // namespace MusicPlayer
