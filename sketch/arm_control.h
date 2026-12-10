#pragma once

void armBegin(float speedSps = 50.0f);
void armTask();
void armSetSpeed(float speedSps);
float armGetSpeed();

void armSetMotorX(int direction);
void armStopMotorX();
int  armGetMotorX();

void armSetMotorY(int direction);
void armStopMotorY();
int  armGetMotorY();

void armSetJointZA(int direction);
void armStopJointZA();
int  armGetJointZA();

void armStopAll();
