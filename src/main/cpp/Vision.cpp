
#include "Vision.h"


        //GetInformationOfSpecificTargetFiducial
        void Vision::getInformationOfSpecificTargetFiducial(auto targetsSpan, int fiducial) {
            for (auto target : targetsSpan) {
                if (target.GetFiducialId() == fiducial) {
                    targetDistanceMeters = target.GetBestCameraToTarget().Translation().Norm().value();
                    targetYaw = target.GetBestCameraToTarget().Rotation().Z().value();
                    targetFiducial = target.GetFiducialId();
                    targetxMeters = target.GetBestCameraToTarget().Translation().X().value();
                }
            }
        }


        //GetTargetX (horizontal offset from centre of camera fov)
        double Vision::getTargetx(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().X().value();
        }

        //GetTargety (vertical offset from centre of camera fov)
        double Vision::getTargety(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Y().value();
        }

        //GetDistanceToTarget (distance from camera to target)
        double Vision::getDistanceToTarget(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Norm().value();
        }

        //Get distance from camera to wall
        double Vision::getDistanceToWall(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Z().value();
        }

        //GetYaw (horizontal angle from camera to target)
        double Vision::getYaw(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Rotation().Z().value() * 180.0 / M_PI;
        }