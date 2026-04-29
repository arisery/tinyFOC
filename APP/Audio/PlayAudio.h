/*
 * PlayAudio.h
 *
 *  Created on: Sep 9, 2025
 *      Author: arisery
 */

#ifndef AUDIO_PLAYAUDIO_H_
#define AUDIO_PLAYAUDIO_H_

// 音符结构
typedef struct {
    float freq;   // Hz
    float duration; // 秒
} Note;
float control_tick();

#endif /* AUDIO_PLAYAUDIO_H_ */
