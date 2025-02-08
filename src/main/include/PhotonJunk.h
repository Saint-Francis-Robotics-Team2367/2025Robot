#pragma once

#include <frc/controller/PIDController.h>
#include "Konstants.h"
#include "Constants.h"
#include "photon/PhotonCamera.h"
#include "photon/targeting/PhotonTrackedTarget.h"
#include "photon/estimation/VisionEstimation.h"
#include "photon/PhotonPoseEstimator.h"
#include <Robot.h>

class PhotonJunk {
    protected:
        double targetDistanceMeters;
        double targetYaw;
        double targetFiducial;
        double targetxMeters;

        //cameraConfigs
        double cameraPitchRadians;
        double cameraHeightMeters;
        double cameraPositionOffsetxMeters;
        double cameraPositionOffsetyMeters;

    public:
        void getInformationOfSpecificTargetFiducial(auto targetsSpan, int fiducial);
        //std::vector<photon::PhotonTrackedTarget> getAllUnreadResults(Robot& robot);
        //photon::PhotonTrackedTarget getBestTarget(Robot& robot);
        double getTargetx(photon::PhotonTrackedTarget target);
        double getTargety(photon::PhotonTrackedTarget target);
        double getDistanceToTarget(photon::PhotonTrackedTarget target);
        double getDistanceToWall(photon::PhotonTrackedTarget target);
        double getYaw(photon::PhotonTrackedTarget target);
};


