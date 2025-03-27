#include "EndEffector.h"

void EndEffector::init() {

    intake1Config.SmartCurrentLimit(20);
    intake1Config.closedLoop.Pid(0.00020, 0, 0.001);
    //intake1Config.closedLoop.maxMotion.MaxVelocity(1);
    intake1Config.SetIdleMode(rev::spark::SparkMaxConfig::IdleMode::kBrake);

    intake2Config.SmartCurrentLimit(20);
    intake2Config.closedLoop.Pid(0.00020, 0, 0.001);
    //intake2Config.closedLoop.maxMotion.MaxVelocity(1);
    intake2Config.SetIdleMode(rev::spark::SparkMaxConfig::IdleMode::kBrake);

    intakeMotor1.Configure(intake1Config, rev::spark::SparkMax::ResetMode::kResetSafeParameters, rev::spark::SparkMax::PersistMode::kPersistParameters);
    intakeMotor2.Configure(intake2Config, rev::spark::SparkMax::ResetMode::kResetSafeParameters, rev::spark::SparkMax::PersistMode::kPersistParameters);

    intakeEnc1.SetPosition(0.0);
    intakeEnc2.SetPosition(0.0);
}

void EndEffector::disable() {
    intakeMotor1.StopMotor();
    intakeMotor2.StopMotor();
}

void EndEffector::setVelocity(double speed) {
    velocity = speed;
}

void EndEffector::setState(EndEffectorState state) {
    switch (state) {
    case INTAKE:
        intake();
        currentState = INTAKE;
        break;
    /*case SCORE:
        score();
        currentState = SCORE;
        break;*/
    case SCORE:
        score();
        currentState  = SCORE;
        break;
    case STOP:
        disable();
        currentState = STOP;
        break;
    }
}

void EndEffector::intake() {
    intakeCTR1.SetReference(intakeSpeed, rev::spark::SparkLowLevel::ControlType::kVelocity);
    intakeCTR2.SetReference(intakeSpeed, rev::spark::SparkLowLevel::ControlType::kVelocity);
    //intakeCTR1.SetReference(2.447, rev::spark::SparkLowLevel::ControlType::kPosition, rev::spark::kSlot0);
    //intakeCTR2.SetReference(2.447, rev::spark::SparkLowLevel::ControlType::kPosition, rev::spark::kSlot0);
}

void EndEffector::score() {
    intakeCTR1.SetReference(-intakeSpeed, rev::spark::SparkLowLevel::ControlType::kVelocity);
    intakeCTR2.SetReference(-intakeSpeed, rev::spark::SparkLowLevel::ControlType::kVelocity);
    //intakeCTR1.SetReference(0.7428, rev::spark::SparkLowLevel::ControlType::kPosition, rev::spark::kSlot1, -0.2);
    //intakeCTR2.SetReference(0.7428, rev::spark::SparkLowLevel::ControlType::kPosition, rev::spark::kSlot1, -0.2);
}

/*
void EndEffector::score() {
    scoringMotor.Set(0.5);
    //scoringCTR.SetReference(0, rev::spark::SparkLowLevel::ControlType::kPosition); //TEST THIS
}*/