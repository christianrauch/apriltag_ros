#include "../src/pose_estimation.hpp"
#include <Eigen/Geometry>
#include <apriltag/common/matd.h>
#include <gtest/gtest.h>

// Project a tag with a known pose into the camera and check the estimated pose.
// The tag frame has x to the right, y up and z pointing out of the tag towards the camera.
class PoseEstimation : public testing::TestWithParam<std::string> {
};

TEST_P(PoseEstimation, TiltedTag)
{
    const std::array<double, 4> intrinsics = {600, 610, 320, 240};
    const double size = 0.16;
    const Eigen::Vector3d t(0.1, -0.05, 1.2);

    Eigen::Matrix3d K;
    K << intrinsics[0], 0, intrinsics[2], 0, intrinsics[1], intrinsics[3], 0, 0, 1;

    for(const Eigen::Vector3d& tilt : {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d(0, 0.5, 0), Eigen::Vector3d(0, 0, 0.5), Eigen::Vector3d(0.3, -0.4, 0.2)}) {
        const Eigen::AngleAxisd rotation(tilt.norm(), tilt.normalized());
        const Eigen::Matrix3d R = rotation.toRotationMatrix() * Eigen::Vector3d(1, -1, -1).asDiagonal();

        // homography from tag coordinates ([-1,1], y down) to pixels
        Eigen::Matrix3d H;
        H << R.col(0) * size / 2, -R.col(1) * size / 2, t;
        H = K * H;

        apriltag_detection_t detection = {};
        detection.H = matd_create(3, 3);
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(detection.H->data) = H;
        const double corners[4][2] = {{-1, 1}, {1, 1}, {1, -1}, {-1, -1}};
        for(int i = 0; i < 4; i++) {
            const Eigen::Vector3d p = H * Eigen::Vector3d(corners[i][0], corners[i][1], 1);
            detection.p[i][0] = p.x() / p.z();
            detection.p[i][1] = p.y() / p.z();
        }

        const geometry_msgs::msg::Transform tf = pose_estimation_methods.at(GetParam())(&detection, intrinsics, size);
        matd_destroy(detection.H);

        const Eigen::Quaterniond q(tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z);
        EXPECT_LT(q.angularDistance(Eigen::Quaterniond(R)), 1e-3) << "tilt: " << tilt.transpose();
        EXPECT_LT((Eigen::Vector3d(tf.translation.x, tf.translation.y, tf.translation.z) - t).norm(), 1e-3) << "tilt: " << tilt.transpose();
    }
}

INSTANTIATE_TEST_SUITE_P(Methods, PoseEstimation, testing::Values("pnp", "homography"));
