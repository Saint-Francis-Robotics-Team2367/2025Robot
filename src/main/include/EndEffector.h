#pragma once

#include <rev/SparkMax.h>
#include <frc/smartdashboard/SmartDashboard.h>
#include <rev/SparkClosedLoopController.h>
#include <rev/config/SparkMaxConfig.h>
#include <rev/config/SmartMotionConfig.h>
#include <rev/ClosedLoopSlot.h>

#define scoringMotor1ID 14
#define scoringMotor2ID 15

class EndEffector {

public:
    rev::spark::SparkMax scoringMotor1 = rev::spark::SparkMax {scoringMotor1ID, rev::spark::SparkLowLevel::MotorType::kBrushless}; 
    rev::spark::SparkMaxConfig scoringConfig1{};
    rev::spark::SparkClosedLoopController scoringCTR1 = scoringMotor1.GetClosedLoopController();
    rev::spark::SparkRelativeEncoder scoringEnc1 = scoringMotor1.GetEncoder();
    
    rev::spark::SparkMax scoringMotor2 = rev::spark::SparkMax {scoringMotor2ID, rev::spark::SparkLowLevel::MotorType::kBrushless};
    rev::spark::SparkMaxConfig scoringConfig2{};
    rev::spark::SparkClosedLoopController scoringCTR2 = scoringMotor2.GetClosedLoopController();
    rev::spark::SparkRelativeEncoder scoringEnc2 = scoringMotor2.GetEncoder();

    double velocity = 5;
    double coralStation = 0;
    double scoreSetpoint = 0.02;

public:
    enum EndEffectorState {
        INTAKE,
        SCORE,
        AIM,
        STOP
    };
    EndEffectorState currentState = STOP;

    void init();
    void disable();
    void setState(EndEffectorState state);
    void intake();
    void aim();
    void score();
    void setVelocity(double speed);
};