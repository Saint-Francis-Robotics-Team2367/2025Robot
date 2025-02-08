
#include "PhotonJunk.h"


        //GetInformationOfSpecificTargetFiducial
        void PhotonJunk::getInformationOfSpecificTargetFiducial(auto targetsSpan, int fiducial) {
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
        double PhotonJunk::getTargetx(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().X().value();
        }

        //GetTargety (vertical offset from centre of camera fov)
        double PhotonJunk::getTargety(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Y().value();
        }

        //GetDistanceToTarget (distance from camera to target)
        double PhotonJunk::getDistanceToTarget(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Norm().value();
        }

        //Get distance from camera to wall
        double PhotonJunk::getDistanceToWall(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Translation().Z().value();
        }

        //GetYaw (horizontal angle from camera to target)
        double PhotonJunk::getYaw(photon::PhotonTrackedTarget target) {
            return target.GetBestCameraToTarget().Rotation().Z().value() * 180.0 / M_PI;
        }