#include "Intake.h"

void Intake::init() {
    config.SmartCurrentLimit(10);
    config.closedLoop.Pid(0.2, 0.0005, 0);
    config.SetIdleMode(rev::spark::SparkMaxConfig::IdleMode::kBrake);
    intakeMotor.Configure(config, rev::spark::SparkMax::ResetMode::kResetSafeParameters, rev::spark::SparkMax::PersistMode::kPersistParameters);
}

void Intake::disable() {
    intakeMotor.StopMotor();
}

void Intake::setIntakeSpeed(double speed) {
    intakeSpeed = speed;
}

void Intake::setIntakeState(intakeState state) {
    if (state == intakeState::IN) {
        intakeController.SetReference(intakeSpeed, rev::spark::SparkLowLevel::ControlType::kVelocity);
    }
    else if (state == intakeState::CLEAR) {
        clear();
    }
    else if (state == intakeState::STOP) {
        disable();
    }
}

void Intake::clear() {
    double motorVelocity = intakeEncoder.GetVelocity();
    double motorCurrentDraw = intakeMotor.GetOutputCurrent();
    frc::SmartDashboard::PutBoolean("IntakeClearFlag", false);
    intakeController.SetReference(-intakeSpeed, rev::spark::SparkBase::ControlType::kVelocity);
}

// Fixed up intake code and tested. Still need to tune PIDs