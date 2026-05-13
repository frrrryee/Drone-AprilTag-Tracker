#ifndef _EXT_TRACKING_TASK_HPP_
#define _EXT_TRACKING_TASK_HPP_
#include "interface/task.hpp"
#include "cyber/class_loader/class_loader_register_macro.h"

// ==================== CONFIGURATION ====================
// Choose one mode:
// 1. FIXED_GIMBAL_MODE: Keep gimbal at fixed 45-degree pitch angle
// 2. KALMAN_FILTER_MODE: Use Kalman filter with dynamic gimbal control
// ==========================================================

#define FIXED_GIMBAL_MODE      0   // Set to 1 to enable fixed gimbal mode
#define KALMAN_FILTER_MODE     1   // Set to 1 to enable Kalman filter mode

// Fixed gimbal angle (only used in FIXED_GIMBAL_MODE)
#define FIXED_GIMBAL_PITCH     45.0

// Kalman filter parameters (only used in KALMAN_FILTER_MODE)
#define KALMAN_PROCESS_NOISE   0.01  // Q: Process noise covariance
#define KALMAN_MEASUREMENT_NOISE 0.1 // R: Measurement noise covariance

// Jump detection threshold (meters) - only used in KALMAN_FILTER_MODE
#define MAX_JUMP_DISTANCE      0.5

// ==========================================================

// ROS includes
#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/CameraInfo.h>
#include <apriltag_ros/AprilTagDetectionArray.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Geometry>

//PID Controller class for gimbal control
class PIDController {
private:
    double kp_, ki_, kd_;
    double integral_, last_error_;
    double integral_limit_;
    double output_limit_;

public:
    PIDController(double kp, double ki, double kd, double integral_limit = 10.0, double output_limit = 90.0)
        : kp_(kp), ki_(ki), kd_(kd), integral_(0), last_error_(0),
          integral_limit_(integral_limit), output_limit_(output_limit) {}

    double compute(double setpoint, double measured, double dt) {
        double error = setpoint - measured;

        // Integral term with anti-windup
        integral_ += error * dt;
        if(integral_ > integral_limit_) integral_ = integral_limit_;
        if(integral_ < -integral_limit_) integral_ = -integral_limit_;

        // Derivative term
        double derivative = (error - last_error_) / dt;
        last_error_ = error;

        // PID output
        double output = kp_ * error + ki_ * integral_ + kd_ * derivative;

        // Output limiting
        if(output > output_limit_) output = output_limit_;
        if(output < -output_limit_) output = -output_limit_;

        return output;
    }

    void reset() {
        integral_ = 0;
        last_error_ = 0;
    }

    void setGains(double kp, double ki, double kd) {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }
};

// 1D Kalman Filter for smooth position estimation
class KalmanFilter1D {
private:
    double x_;           // State estimate
    double P_;           // Estimate covariance
    double Q_;           // Process noise
    double R_;           // Measurement noise
    double velocity_;    // Velocity estimate

public:
    KalmanFilter1D(double Q = 0.1, double R = 1.0)
        : x_(0), P_(1), Q_(Q), R_(R), velocity_(0) {}

    void reset() {
        x_ = 0;
        P_ = 1;
        velocity_ = 0;
    }

    void setState(double state) {
        x_ = state;
        velocity_ = 0;
    }

    double predict(double dt) {
        // State prediction: x = x + v*dt (constant velocity model)
        x_ = x_ + velocity_ * dt;
        P_ = P_ + Q_;          // Covariance prediction
        return x_;
    }

    double update(double measurement, double dt = 0.05) {
        // Kalman gain
        double K = P_ / (P_ + R_);

        // State update
        double innovation = measurement - x_;
        x_ = x_ + K * innovation;

        // Update velocity estimate
        velocity_ = K * innovation / dt;

        // Covariance update
        P_ = (1 - K) * P_;

        return x_;
    }

    double getState() const { return x_; }
    double getVelocity() const { return velocity_; }
};

// Jump detector for detecting sudden TF jumps
class JumpDetector {
private:
    double last_x_, last_y_, last_z_;
    double max_jump_distance_;
    int consecutive_jumps_;
    bool initialized_;

public:
    JumpDetector(double max_jump = 0.3)
        : last_x_(0), last_y_(0), last_z_(0),
          max_jump_distance_(max_jump), consecutive_jumps_(0), initialized_(false) {}

    void reset() {
        consecutive_jumps_ = 0;
        initialized_ = false;
    }

    void updateLastPosition(double x, double y, double z) {
        last_x_ = x;
        last_y_ = y;
        last_z_ = z;
        initialized_ = true;
    }

    bool isJump(double x, double y, double z) {
        if (!initialized_) {
            updateLastPosition(x, y, z);
            return false;
        }

        double distance = sqrt(pow(x - last_x_, 2) +
                               pow(y - last_y_, 2) +
                               pow(z - last_z_, 2));
        bool is_jump = distance > max_jump_distance_;

        if (is_jump) {
            consecutive_jumps_++;
            printf("Jump detected: distance=%.3f, consecutive=%d\n", distance, consecutive_jumps_);
        } else {
            consecutive_jumps_ = 0;
            updateLastPosition(x, y, z);
        }

        // If consecutive jumps > threshold, it might be real movement
        return is_jump && consecutive_jumps_ < 3;
    }

    bool getInitialized() const { return initialized_; }
};

//Tracking task for tracking UGV using AprilTag
//Rear fixed-distance tracking with AprilTag detection
//Fixed height 1.0m, distance 1.414m, gimbal pitch 45 degrees
//Features: PID gimbal control, dynamic yaw adjustment, smooth filtering
class ExtTrackingTask : public Task{
public:
    ExtTrackingTask();
    virtual ~ExtTrackingTask();
    int InitParam(CaptainData * data, const Json::Value &param_json = Json::Value::nullRef);
    void Run();
    void Stop();

    //AprilTag detection callback
    void aprilTagCallback(const apriltag_ros::AprilTagDetectionArray::ConstPtr& msg);

    //Camera info callback - get camera intrinsic parameters
    void cameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg);

    //Project 3D camera position to 2D image coordinates
    bool projectToImage(const Eigen::Vector3d& pos_camera, double& u, double& v);

    //Coordinate transform: Camera -> Body -> World (NWU)
    bool transformToWorld(const geometry_msgs::PoseStamped& pose_camera,
                         geometry_msgs::PoseStamped& pose_world);

    //Compute desired tracking position
    void computeDesiredPosition(const geometry_msgs::PoseStamped& target_world,
                               Eigen::Vector3d& desired_pos,
                               double& desired_yaw);

    //Gimbal control
    void controlGimbal(double target_pitch, double target_yaw);

    //Dynamic gimbal control to keep tag in image center
    void updateGimbalControl();

    //EMA filter
    void filterPose(geometry_msgs::PoseStamped& pose);

    //Boundary check
    bool checkBoundary(const Eigen::Vector3d& pos);

    //Initialize gimbal
    void initGimbal();

    //Send flat setpoint to controller
    void sendFlatSetpoint(const Eigen::Vector3d& pos,
                          const Eigen::Vector3d& vel,
                          double yaw);

    //ROS related
    std::shared_ptr<ros::NodeHandle> nh_;
    ros::Subscriber april_tag_sub_;
    ros::Subscriber camera_info_sub_;
    ros::Publisher gimbal_pub_;
    ros::Publisher flatsetpoint_pub_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    //Tracking parameters
    double target_height_;           //target height 1.0m
    double target_distance_;         //tracking distance 1.414m

    //Velocity and acceleration limits (from config)
    double max_vel_;                 //max velocity (default 0.6 m/s)
    double max_acc_;                 //max acceleration (default 2.4 m/s^2)

    //Boundary limits
    double boundary_x_min_;
    double boundary_x_max_;
    double boundary_y_min_;
    double boundary_y_max_;

    //Gimbal parameters
    double gimbal_init_pitch_;       //initial gimbal angle 45 degrees
    double gimbal_current_pitch_;
    double gimbal_current_yaw_;

    //Gimbal PID controllers
    PIDController gimbal_pitch_pid_;
    PIDController gimbal_yaw_pid_;

    //Camera name (for constructing camera_info topic)
    std::string camera_name_;            // e.g., "/gimbal_camera"

    //Camera intrinsic parameters (from camera_info or manual config)
    double fx_, fy_;                    //Focal length (pixels)
    double cx_, cy_;                    //Principal point (pixels)
    bool camera_info_received_;          //Camera info received flag

    //Image center for tag centering (same as cx, cy)
    double image_center_x_;
    double image_center_y_;

    //Tag position in image (calculated from 3D projection)
    double tag_image_x_;
    double tag_image_y_;
    bool tag_image_pos_valid_;

    //Filter parameters
    double alpha_ema_;               //EMA filter coefficient
    bool enable_filter_;

    //State variables
    geometry_msgs::PoseStamped last_target_pose_;      //last target pose
    geometry_msgs::PoseStamped filtered_target_pose_;  //filtered target pose
    bool target_detected_;                             //target detected flag
    bool first_detection_;                             //first detection flag
    double last_detection_time_sec_;                   //last detection time (seconds)

    //Control related
    double start_time_sec_;           //task start time (seconds)
    double target_lost_timeout_sec_;  //target lost timeout (seconds)
    double task_timeout_sec_;         //task timeout (seconds)
    double last_print_time_sec_;      //last coordinate print time (seconds)
    Eigen::Vector3d hover_pos_;       //hover position when target lost

    // Kalman filter and jump detection (only used in KALMAN_FILTER_MODE)
    KalmanFilter1D kalman_x_;
    KalmanFilter1D kalman_y_;
    KalmanFilter1D kalman_z_;
    JumpDetector jump_detector_;
    double last_filtered_x_;
    double last_filtered_y_;
    double last_filtered_z_;

};

#endif //_EXT_TRACKING_TASK_HPP_
