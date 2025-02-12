// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.h"
#include <frc/smartdashboard/SmartDashboard.h>
#include <frc/DriverStation.h>
#include <string>
#include <cameraserver/CameraServer.h>
#include "PhotonJunk.h" // Include the PhotonJunk header
#include "photon/PhotonUtils.h"
#include "photon/PhotonCamera.h"

PhotonJunk photonJunk; // Create an instance of PhotonJunk


void Robot::RobotInit()
{
  mDrive.initModules();
  //limelight.setPipelineIndex(0);
  //frc::CameraServer::StartAutomaticCapture();
  fotonTargetX = 0.0;
  fotonTargetY = 0.0;
}

void Robot::RobotPeriodic()
{
//      try {
//        auto result = camera.GetLatestResult(); // Get the best target from the camera
//        //if (!results.empty()) {
//        //  auto result = results[results.size() - 1];
//          //for (auto& target : result.GetTargets()) {
//            auto& target = result.GetTargets();
//            targetDetected = result.HasTargets();
//            targetYaw = target.getYaw();
//            double targetX = photonJunk.getTargetx(target);
//            double targetY = photonJunk.getTargety(target);
//            double distanceToTarget = photonJunk.getDistanceToTarget(target);
//            double distanceToWall = photonJunk.getDistanceToWall(target);
//                
//            frc::SmartDashboard::PutNumber("Target X", target.GetBestCameraToTarget().Translation().X().value());
//            fotonTargetX = target.GetBestCameraToTarget().Translation().X().value();
//            frc::SmartDashboard::PutNumber("Target Y", target.GetBestCameraToTarget().Translation().Y().value());
//            frc::SmartDashboard::PutNumber("Distance to Target", target.GetBestCameraToTarget().Translation().Norm().value());
//            frc::SmartDashboard::PutNumber("Target Yaw", target.GetBestCameraToTarget().Rotation().Z().value());
//            frc::SmartDashboard::PutString("Target Status", "Target detected");
//            } 
//            }else {
//              frc::SmartDashboard::PutString("Target Status", "No target detected");
//              targetDetected = false;
//              fotonTargetX = 0.0;
//          }
//        }
//     catch (const std::exception& e) {
//        frc::SmartDashboard::PutString("Error accessing camera result code: ", std::string(e.what()));
//    }//

//    //auto targetsSpan = camera.GetLatestResult().GetTargets();
//    //photonJunk.getInformationOfSpecificTargetFiducial(targetsSpan, 2); // Pass the Robot instance and the fiducial ID
//  //limelight.isTargetDetected();

  bool targetVisible = false;
    double targetYaw = 0.0;
    auto results = camera.GetAllUnreadResults();
    if (results.size() > 0) {
      // Camera processed a new frame since last
      // Get the last one in the list.
      auto result = results[results.size() - 1];
      if (result.HasTargets()) {
        // At least one AprilTag was seen by the camera
        for (auto& target : result.GetTargets()) {
          //if (target.GetFiducialId() == 7) {
            // Found Tag 7, record its information
            targetYaw = target.GetYaw();
            targetVisible = true;
            targetDetected = result.HasTargets();
            double targetX = photonJunk.getTargetx(target);
            double targetY = photonJunk.getTargety(target);
            double distanceToTarget = photonJunk.getDistanceToTarget(target);
            double distanceToWall = photonJunk.getDistanceToWall(target);
                
            frc::SmartDashboard::PutNumber("Target X", target.GetBestCameraToTarget().Translation().X().value());
            fotonTargetX = target.GetBestCameraToTarget().Translation().X().value();
            frc::SmartDashboard::PutNumber("Target Y", target.GetBestCameraToTarget().Translation().Y().value());
            fotonTargetY = target.GetBestCameraToTarget().Translation().Y().value();
            frc::SmartDashboard::PutNumber("Distance to Target", target.GetBestCameraToTarget().Translation().Norm().value());
            frc::SmartDashboard::PutNumber("Target Yaw", target.GetBestCameraToTarget().Rotation().Z().value());
            fotonTargetYaw = target.GetBestCameraToTarget().Rotation().Z().value();
            frc::SmartDashboard::PutString("Target Status", "Target detected");
          //}
        }
      } else {
        frc::SmartDashboard::PutString("Target Status", "No target detected");
        targetDetected = false;
        fotonTargetX = 0.0;
        fotonTargetY = 0.0;
        fotonTargetYaw = 0.0;
      }
    }
}

void Robot::AutonomousInit()
{
  mDrive.state = DriveState::Auto;
  mGyro.init();
  mDrive.enableModules();
 
  // if (frc::DriverStation::IsDSAttached()) {
  //   mTraj.isRed = frc::DriverStation::GetAlliance() == frc::DriverStation::Alliance::kRed; // checks for alliance color
  // }
  // if (limelight.targetDetected()) {
  //   mTraj.startPose = mLimelight.getRobotPoseFieldSpace();
  //   mTraj.receivedPose = true;
  // } else {
  //   mTraj.receivedPose = false;
  // }
}
void Robot::AutonomousPeriodic()
{
}
void Robot::TeleopInit()
{
  mDrive.state = DriveState::Teleop;
  //frc::SmartDashboard::PutNumber("tx", limelight.getTX());
  //limelight.setPipelineIndex(0);
  //limelight.isTargetDetected();
  //limelight.setLEDMode(0);

  mDrive.enableModules();
  mGyro.init();
  mDrive.resetOdometry(frc::Translation2d(0_m, 0_m), frc::Rotation2d(0_rad));

  mHeadingController.setHeadingControllerState(SwerveHeadingController::OFF);
  xStickLimiter.reset(0.0);
  yStickLimiter.reset(0.0);
}
void Robot::TeleopPeriodic()
{
  bool fieldOriented = false;
  fieldOriented = mGyro.gyro.IsConnected();

  auto startTime = frc::Timer::GetFPGATimestamp();
  double vx = 0;
  double vy = 0;

  // Controller inputs
  double leftX = ControlUtil::deadZonePower(ctr.GetLeftX(), ctrDeadzone, 1);
  double leftY = ControlUtil::deadZonePower(-ctr.GetLeftY(), ctrDeadzone, 1);

  leftX = xStickLimiter.calculate(leftX); 
  leftY = yStickLimiter.calculate(leftY);

  double rightX = ControlUtil::deadZoneQuadratic(ctr.GetRightX(), ctrDeadzone);

  //int dPad = ctrOperator.GetPOV();
  bool rumbleController = false;

  // Driver Information

  // Teleop States
  double rot = rightX * moduleMaxRot * 2;

  //Decide drive modes
  double zeroSetpoint = 0;


  if (ctr.GetCircleButton()){
    if ((fotonTargetX >= 2.0) && fotonTargetX <= moduleMaxFPS) {
      vy = 2.0;
    }else if (fotonTargetX >= 1.0 && fotonTargetX < 2.0)
    {
      vy = fotonTargetX;
    }
    else {
      vy = 0;
    }
    
    if (fotonTargetY != 0.0){
      vx = fotonTargetY;
    }
    else {
      vx = 0;
    }

    if (fotonTargetYaw != 0.0){
    zeroSetpoint = mGyro.getBoundedAngleCCW().getDegrees();
    zeroSetpoint += fotonTargetYaw;

    mHeadingController.setHeadingControllerState(SwerveHeadingController::ALIGN);
    mHeadingController.setSetpoint(zeroSetpoint);
    rot = mHeadingController.calculate(mGyro.getBoundedAngleCCW().getDegrees());

    }
   

    
    
  }else // Normal driving mode
  {
    mHeadingController.setHeadingControllerState(SwerveHeadingController::OFF);
    vx = leftX * moduleMaxFPS;
    vy = leftY * moduleMaxFPS;
  }

  //if (ctr.GetCircleButton()&&limelight.isTargetDetected2()) {
  //  ChassisSpeeds speeds = align.autoAlign(limelight, mHeadingController, 0.75);
  //  frc::SmartDashboard::PutNumber("strafe", speeds.vyMetersPerSecond);
  //  vx = speeds.vyMetersPerSecond;
  //  vy = speeds.vxMetersPerSecond;
  //  frc::SmartDashboard::PutNumber("vx", vx);
  //  frc::SmartDashboard::PutNumber("vy", vy);
  //  fieldOriented = false;
  //  zeroSetpoint = 90;
  //  frc::SmartDashboard::PutNumber("Gyro position", mGyro.getBoundedAngleCCW().getDegrees());
  //  mHeadingController.setHeadingControllerState(SwerveHeadingController::ALIGN);
  //  mHeadingController.setSetpoint(zeroSetpoint);
  //  rot = mHeadingController.calculate(mGyro.getBoundedAngleCW().getDegrees());
  //}
  //else // Normal driving mode
  //{
  //  mHeadingController.setHeadingControllerState(SwerveHeadingController::OFF);
  //  vx = leftX * moduleMaxFPS;
  //  vy = leftY * moduleMaxFPS;
  //}
  // Gyro Resets
  if (ctr.GetCrossButtonReleased()) {
    mGyro.init();
  }

  //if (align.isAligned(limelight)) {
  //  mGyro.setYaw(0);
  //}

  // Drive function
  mDrive.Drive(
      ChassisSpeeds(vx, vy, -rot),
      mGyro.getBoundedAngleCCW(),
      fieldOriented,
      cleanDriveAccum);
  mDrive.updateOdometry();
  frc::SmartDashboard::PutNumber("Gyro position", mGyro.getBoundedAngleCCW().getDegrees());
  frc::SmartDashboard::PutNumber("vx", vx);
  frc::SmartDashboard::PutNumber("vy", vy);
  frc::SmartDashboard::PutNumber("driveX", mDrive.getOdometryPose().X().value());
  frc::SmartDashboard::PutNumber("driveY", mDrive.getOdometryPose().Y().value());
}

void Robot::DisabledInit()
{
  mDrive.state = DriveState::Disabled;
  mDrive.stopModules();
}
void Robot::DisabledPeriodic() {}

void Robot::TestInit() {}
void Robot::TestPeriodic() {}

void Robot::SimulationInit() {}
void Robot::SimulationPeriodic() {}

#ifndef RUNNING_FRC_TESTS
int main()
{
  return frc::StartRobot<Robot>();
}
#endif