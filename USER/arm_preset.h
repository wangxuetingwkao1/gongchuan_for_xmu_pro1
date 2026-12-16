#ifndef ARM_PRESET_H
#define ARM_PRESET_H
#include "eye_station.h"
extern volatile uint8_t arm_preset_busy, arm_holding, arm_release_started;
void ArmTransit_Start(ArmPose pose, float safe_lift);
uint8_t ArmTransit_Update(void);
void ArmPose_Move(ArmPose pose);
uint8_t ArmPose_At(ArmPose pose);
void ArmPreset_Start(ArmPose pose, uint8_t close, float safe_lift, uint8_t wait_tray);
uint8_t ArmPreset_Update(void);
void ArmPreset_Cancel(void);
void ArmBackTail_Start(float safe_lift, uint8_t slot, uint8_t last);
uint8_t ArmBackTail_Update(void);
void ArmFixedPlace_Start(ArmPose target, float safe_lift);
uint8_t ArmFixedPlace_Update(void);
#endif
