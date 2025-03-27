#include "Elevator.h"
void Elevator::init(){
    config.Inverted(true);
    config.SetIdleMode(rev::spark::SparkMaxConfig::IdleMode::kBrake);
    config.closedLoop.Pid(0.6, 0, 0.0);
    config.SmartCurrentLimit(20);

    config2.Inverted(true);
    config2.SetIdleMode(rev::spark::SparkMaxConfig::IdleMode::kBrake);
    config2.closedLoop.Pid(0.6, 0, 0.0);
    config2.SmartCurrentLimit(20);

    motor.Configure(config, rev::spark::SparkMax::ResetMode::kResetSafeParameters, rev::spark::SparkMax::PersistMode::kPersistParameters);
    motor2.Configure(config2, rev::spark::SparkMax::ResetMode::kResetSafeParameters, rev::spark::SparkMax::PersistMode::kPersistParameters);
}

void Elevator::setState(int state) { // 0 = start, 1 = level 1, 2 = level 2, 3 = level 3, 4 = level 4, 5 = coral station
    if (state == 0) {
        elevatorCTR.SetReference(startPoint, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-startPoint, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 0;
    }
    if (state == 1) {
        elevatorCTR.SetReference(CoralLevel1, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-CoralLevel1, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 1;
    }
    if (state == 2) {
        elevatorCTR.SetReference(CoralLevel2, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-CoralLevel2, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 2;
    }
    if (state == 3) {
        elevatorCTR.SetReference(CoralLevel3, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-CoralLevel3, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 3;
    }
    if (state == 4) {
        elevatorCTR.SetReference(CoralLevel4, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-CoralLevel4, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 4;
    }
    if (state == 5) {
        elevatorCTR.SetReference(CoralStation, rev::spark::SparkLowLevel::ControlType::kPosition);
        elevatorCTR2.SetReference(-CoralStation, rev::spark::SparkLowLevel::ControlType::kPosition);
        currentState = 5;
    }
}

int Elevator::getCurrentState() {
    return currentState;
}

void Elevator::updateSetpoints(){//update these values
    CoralLevel1 = 8.0+startPoint;
    CoralLevel2 = 22.0+startPoint; 
    CoralLevel3 = 38.0+startPoint;
    CoralLevel4 =  109.287+startPoint;
    CoralStation = 27.5+startPoint;
}
void Elevator::disable(){
    motor.StopMotor();
    motor2.StopMotor();
}