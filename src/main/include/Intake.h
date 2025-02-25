#pragma once

#include <rev/SparkMax.h>
#include <rev/SparkClosedLoopController.h>
#include <rev/SparkRelativeEncoder.h>
#include <string>
#include <frc/smartdashboard/SmartDashboard.h>
#include <rev/config/SparkMaxConfig.h>

constexpr const int intakeMotorID = 4;
// int clearingCurrentLimit=40;-*/
// int intakeCurrentLimit=40;

class Intake
{
public: // change back to private
    int intakeSpeed = 500;

    const int clearCurrentThreshold = 40;
    const int clearVelocityThreshold = 100;

    rev::spark::SparkMax intakeMotor = rev::spark::SparkMax(intakeMotorID, rev::spark::SparkMax::MotorType::kBrushless);
    rev::spark::SparkClosedLoopController intakeController = intakeMotor.GetClosedLoopController();
    rev::spark::SparkRelativeEncoder intakeEncoder = intakeMotor.GetEncoder();
    rev::spark::SparkMaxConfig config{};
    void clear();

public:
    enum intakeState
    {
        IN,
        CLEAR,
        STOP
    };

    void init();
    void disable();
    void setIntakeState(intakeState state);
    void setIntakeSpeed(double speed);
};