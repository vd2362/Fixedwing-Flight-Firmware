#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────
//  navigation.h  —  Home position, distance/bearing, L1 Path Following
// ─────────────────────────────────────────────────────────────

bool navigationSaveHome();

bool   navigationHomeValid();
double navigationHomeLat();
double navigationHomeLon();

void navigationUpdate();

float navigationDistanceToHome();   
float navigationBearingToHome();    

// Called the moment RTH is engaged to establish the track origin
void navigationSetRTHTrack();

// L1 Guidance: Calculates the lateral acceleration needed to track 
// a straight line to home, and returns it as a commanded bank angle.
float navigationGetRTHBankCommand();

void navigationReset();