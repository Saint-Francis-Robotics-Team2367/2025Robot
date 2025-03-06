#pragma once
 
#include <photon/PhotonPoseEstimator.h>
#include <frc/apriltag/AprilTagFieldLayout.h>

class PhotonVision{
    protected:
        frc::AprilTagFieldLayout aprilTagFieldLayout = frc::LoadAprilTagLayoutField(frc::AprilTagField::kDefaultField);
        std::shared_ptr<photonlib::PhotonCamera> cameraOne =
        std::make_shared<photonlib::PhotonCamera>("testCamera");
        // Camera is mounted facing forward, half a meter forward of center, half a
        // meter up from center.
        frc::Transform3d robotToCam =
            frc::Transform3d(frc::Translation3d(0.5_m, 0_m, 0.5_m),
                            frc::Rotation3d(0_rad, 0_rad, 0_rad));

        // ... Add other cameras here

        // Assemble the list of cameras & mount locations
        std::vector<
            std::pair<std::shared_ptr<photonlib::PhotonCamera>, frc::Transform3d>>
            cameras;
        cameras.push_back(std::make_pair(cameraOne, robotToCam));

        photonlib::RobotPoseEstimator estimator(
            aprilTags, photonlib::CLOSEST_TO_REFERENCE_POSE, cameras);
    public:

};