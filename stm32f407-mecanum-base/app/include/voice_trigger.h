#ifndef MECANUM_BASE_VOICE_TRIGGER_H
#define MECANUM_BASE_VOICE_TRIGGER_H

typedef enum {
    VOICE_TRIGGER_X,
    VOICE_TRIGGER_A,
    VOICE_TRIGGER_B,
    VOICE_TRIGGER_COUNT
} VoiceTrigger;

void VoiceTrigger_Request(VoiceTrigger trigger);
void VoiceTrigger_Task(void *argument);

#endif
