#include "mavros/rosCmd.h"
#include "trackingTask.hpp"
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/CameraInfo.h>
#include <gimbal_controller/angle.h>
#include <apriltag_ros/AprilTagDetectionArray.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <controller_msgs/FlatTarget.h>
#include <cmath>

CLASS_LOADER_REGISTER_CLASS(ExtTrackingTask, Task)

ExtTrackingTask::ExtTrackingTask()
    : gimbal_pitch_pid_(0.5, 0.01, 0.1, 10.0, 45.0),
      gimbal_yaw_pid_(0.8, 0.02, 0.15, 10.0, 30.0),
      tag_image_pos_valid_(false),
      kalman_x_(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE),
      kalman_y_(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE),
      kalman_z_(KALMAN_PROCESS_NOISE, KALMAN_MEASUREMENT_NOISE),
      jump_detector_(MAX_JUMP_DISTANCE) {
    type_ = TASK_TYPE_TRACKING;
    // Note: flatsetpoint_pub_ initialized in InitParam after nh_ is created
}

ExtTrackingTask::~ExtTrackingTask() {
};

int ExtTrackingTask::InitParam(CaptainData * data, const Json::Value &param_json) {
    Task::InitParam(data, param_json);

    //Initialize tracking parameters
    target_height_ = 1.0;
    target_distance_ = 1.414;

    //Read velocity and acceleration limits from config
    max_vel_ = data->maxVel_;
    max_acc_ = data->maxAcc_;

    //Initialize boundary (default range, configurable)
    boundary_x_min_ = -5.0;
    boundary_x_max_ = 5.0;
    boundary_y_min_ = -5.0;
    boundary_y_max_ = 5.0;

#if FIXED_GIMBAL_MODE
    // Fixed gimbal mode: use 45-degree pitch
    gimbal_init_pitch_ = FIXED_GIMBAL_PITCH;
    printf("INFO: FIXED_GIMBAL_MODE enabled, gimbal pitch = %.1f degrees\n", gimbal_init_pitch_);
#else
    // Kalman filter mode: default 45-degree pitch
    gimbal_init_pitch_ = 45.0;
    printf("INFO: KALMAN_FILTER_MODE enabled with dynamic gimbal control\n");
#endif

    gimbal_current_pitch_ = gimbal_init_pitch_;
    gimbal_current_yaw_ = 0.0;

    //Camera name (default, can be overridden by param_json)
    camera_name_ = "/gimbal_camera";

    //Camera intrinsic parameters (defaults for 4K resolution)
    fx_ = 3300.0;  // Default focal length (for 3840x2160, ~60 deg FOV)
    fy_ = 3300.0;
    cx_ = 1920.0;  // Default principal point (for 3840x2160 resolution)
    cy_ = 1080.0;
    camera_info_received_ = false;

    //Image center (same as principal point)
    image_center_x_ = cx_;
    image_center_y_ = cy_;

    //Filter parameters
    alpha_ema_ = 0.3;
    enable_filter_ = true;

    //State variables initialization
    target_detected_ = false;
    first_detection_ = true;
    tag_image_pos_valid_ = false;
    last_print_time_sec_ = 0.0;  // Initialize to ensure first print happens

    //Target lost timeout (seconds)
    target_lost_timeout_sec_ = 1.0;

    //Task timeout (seconds)
    task_timeout_sec_ = 60.0;

    //Initialize Kalman filter and jump detector
    last_filtered_x_ = 0.0;
    last_filtered_y_ = 0.0;
    last_filtered_z_ = 0.0;

    //Initialize ROS node handle
    nh_ = std::make_shared<ros::NodeHandle>();

    //Initialize subscribers
    april_tag_sub_ = nh_->subscribe("/tag_detections", 1,
                                    &ExtTrackingTask::aprilTagCallback, this);

    //Subscribe to camera_info to get intrinsic parameters
    std::string camera_info_topic = camera_name_ + "/camera_info";
    camera_info_sub_ = nh_->subscribe(camera_info_topic, 1,
                                      &ExtTrackingTask::cameraInfoCallback, this);

    //Initialize publishers
    gimbal_pub_ = nh_->advertise<gimbal_controller::angle>("/gimbal_controller/control", 10);
    flatsetpoint_pub_ = nh_->advertise<controller_msgs::FlatTarget>("/reference/flatsetpoint", 10);

    //Initialize TF
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    //Read parameters from param_json if provided
    if(!param_json.isNull()) {
        if(!param_json["target_height"].isNull())
            target_height_ = param_json["target_height"].asDouble();
        if(!param_json["target_distance"].isNull())
            target_distance_ = param_json["target_distance"].asDouble();
#if !FIXED_GIMBAL_MODE
        if(!param_json["gimbal_pitch"].isNull())
            gimbal_init_pitch_ = param_json["gimbal_pitch"].asDouble();
#endif
        if(!param_json["alpha_ema"].isNull())
            alpha_ema_ = param_json["alpha_ema"].asDouble();
        if(!param_json["enable_filter"].isNull())
            enable_filter_ = param_json["enable_filter"].asBool();
        if(!param_json["boundary_x_min"].isNull())
            boundary_x_min_ = param_json["boundary_x_min"].asDouble();
        if(!param_json["boundary_x_max"].isNull())
            boundary_x_max_ = param_json["boundary_x_max"].asDouble();
        if(!param_json["boundary_y_min"].isNull())
            boundary_y_min_ = param_json["boundary_y_min"].asDouble();
        if(!param_json["boundary_y_max"].isNull())
            boundary_y_max_ = param_json["boundary_y_max"].asDouble();
        if(!param_json["target_lost_timeout"].isNull())
            target_lost_timeout_sec_ = param_json["target_lost_timeout"].asDouble();
        if(!param_json["task_timeout"].isNull())
            task_timeout_sec_ = param_json["task_timeout"].asDouble();

#if !FIXED_GIMBAL_MODE
        //PID gains customization
        if(!param_json["gimbal_pitch_kp"].isNull() &&
           !param_json["gimbal_pitch_ki"].isNull() &&
           !param_json["gimbal_pitch_kd"].isNull()) {
            double kp = param_json["gimbal_pitch_kp"].asDouble();
            double ki = param_json["gimbal_pitch_ki"].asDouble();
            double kd = param_json["gimbal_pitch_kd"].asDouble();
            gimbal_pitch_pid_.setGains(kp, ki, kd);
        }
        if(!param_json["gimbal_yaw_kp"].isNull() &&
           !param_json["gimbal_yaw_ki"].isNull() &&
           !param_json["gimbal_yaw_kd"].isNull()) {
            double kp = param_json["gimbal_yaw_kp"].asDouble();
            double ki = param_json["gimbal_yaw_ki"].asDouble();
            double kd = param_json["gimbal_yaw_kd"].asDouble();
            gimbal_yaw_pid_.setGains(kp, ki, kd);
        }
#endif

        //Camera name (for camera_info topic)
        if(!param_json["camera_name"].isNull()) {
            camera_name_ = param_json["camera_name"].asString();
        }

        //Camera parameters (manual config as fallback if camera_info not available)
        //Image resolution
        if(!param_json["image_width"].isNull() && !param_json["image_height"].isNull()) {
            double width = param_json["image_width"].asDouble();
            double height = param_json["image_height"].asDouble();
            cx_ = width / 2.0;
            cy_ = height / 2.0;
            image_center_x_ = cx_;
            image_center_y_ = cy_;
        }

        //Camera focal length (pixels) - will be overridden by camera_info if available
        //Typical values: 500-800 for most cameras
        if(!param_json["camera_fx"].isNull()) {
            fx_ = param_json["camera_fx"].asDouble();
        }
        if(!param_json["camera_fy"].isNull()) {
            fy_ = param_json["camera_fy"].asDouble();
        } else if(!param_json["camera_fx"].isNull()) {
            //If fx is set but fy is not, assume fx = fy
            fy_ = fx_;
        }

        // Only print if no camera_info will be received (or already know it won't work)
        printf("INFO: Camera name: %s\n", camera_name_.c_str());
        printf("INFO: Will subscribe to: %s/camera_info\n", camera_name_.c_str());
    }

    return 0;
}

void ExtTrackingTask::Run() {
    //check drone state
    while(data_->droneState_.state != OFFBOARD) {
        setMode(POSCTL);
        usleep(100000);
        setMode(OFFBOARD);
        usleep(100000);
    }

    //set state
    Task::Run();

    printf("INFO: Starting Tracking Task - AprilTag Tracking\n");
    printf("INFO: Target Height: %.2f m, Target Distance: %.2f m\n",
           target_height_, target_distance_);
    printf("INFO: Max Velocity: %.2f m/s, Max Acceleration: %.2f m/s^2\n",
           max_vel_, max_acc_);

#if FIXED_GIMBAL_MODE
    printf("INFO: Mode = FIXED_GIMBAL (%.1f degrees)\n", gimbal_init_pitch_);
#else
    printf("INFO: Mode = KALMAN_FILTER with dynamic gimbal control\n");
#endif

    //Initialize gimbal
    initGimbal();
    printf("INFO: Gimbal initialized at pitch: %.1f degrees\n", gimbal_init_pitch_);

    //Initialize time (seconds)
    start_time_sec_ = get_systime_ms() / 1000.0;

    //Initialize hover position
    Eigen::Vector3d pos, speed;
    Eigen::Quaterniond orient;
    data_->getPose(pos, speed, orient);
    hover_pos_ = pos;

    //Main loop - 20Hz as per requirement
    while(state_ != TASK_DONE) {
        double current_time_sec = get_systime_ms() / 1000.0;

        //Check task timeout
        if(current_time_sec - start_time_sec_ > task_timeout_sec_) {
            printf("WARN: Tracking task timeout, stopping\n");
            Stop();
            break;
        }

        //Check if target is lost
        if(target_detected_ &&
           (current_time_sec - last_detection_time_sec_) > target_lost_timeout_sec_) {
            target_detected_ = false;
            tag_image_pos_valid_ = false;
            printf("WARN: Target lost, hovering at last position\n");

#if !FIXED_GIMBAL_MODE
            //Reset PID and filters when target lost
            gimbal_pitch_pid_.reset();
            gimbal_yaw_pid_.reset();
            jump_detector_.reset();
#endif
        }

        //Execute tracking control if target detected, else hover
        if(target_detected_) {
#if !FIXED_GIMBAL_MODE
            //Dynamic gimbal control to keep tag in image center (only in Kalman filter mode)
            if(tag_image_pos_valid_) {
                updateGimbalControl();
            }
#endif

            //Compute desired position and yaw
            Eigen::Vector3d desired_pos;
            double desired_yaw;
            computeDesiredPosition(filtered_target_pose_, desired_pos, desired_yaw);

            //Update hover position
            hover_pos_ = desired_pos;

            //Boundary check
            if(checkBoundary(desired_pos)) {
                //Limit velocity to max_vel_
                Eigen::Vector3d desired_vel = (desired_pos - pos) * 2.0;
                if(desired_vel.norm() > max_vel_) {
                    desired_vel = desired_vel.normalized() * max_vel_;
                }
                sendFlatSetpoint(desired_pos, desired_vel, desired_yaw);
            } else {
                printf("WARN: Desired position out of boundary, hovering\n");
                data_->getPose(pos, speed, orient);
                double current_yaw = quaternionGetYaw(orient);
                sendFlatSetpoint(pos, Eigen::Vector3d::Zero(), current_yaw);
            }
        } else {
            //Target lost, send hover command at current position
            data_->getPose(pos, speed, orient);
            double current_yaw = quaternionGetYaw(orient);
            sendFlatSetpoint(pos, Eigen::Vector3d::Zero(), current_yaw);
        }

        //control freq: 20Hz (as per requirement)
        usleep(50000);
    }

    printf("INFO: Exiting Tracking Task\n");
    Stop();
}

void ExtTrackingTask::Stop() {
    Task::Stop();

    //Reset gimbal
    gimbal_controller::angle gimbal_msg;
    gimbal_msg.header.stamp = ros::Time::now();
    gimbal_msg.cmd = 0;
    gimbal_msg.pitch = gimbal_init_pitch_;
    gimbal_msg.yaw = 0.0;
    gimbal_msg.speed = 0;
    gimbal_msg.duration = 0;
    gimbal_pub_.publish(gimbal_msg);

    // Send hover command at current position
    Eigen::Vector3d pos, vel = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orient;
    data_->getPose(pos, orient);
    double yaw = quaternionGetYaw(orient);
    sendFlatSetpoint(pos, vel, yaw);

    printf("INFO: Tracking Task stopped, gimbal reset\n");
}

void ExtTrackingTask::aprilTagCallback(
    const apriltag_ros::AprilTagDetectionArray::ConstPtr& msg) {

    if(!msg->detections.empty()) {
        //Get first detected tag
        const auto& detection = msg->detections[0];

        //Extract tag position in camera frame (3D coordinates)
        Eigen::Vector3d tag_pos_camera(
            detection.pose.pose.pose.position.x,
            detection.pose.pose.pose.position.y,
            detection.pose.pose.pose.position.z
        );

        //Project 3D camera position to 2D image coordinates
        if(projectToImage(tag_pos_camera, tag_image_x_, tag_image_y_)) {
            tag_image_pos_valid_ = true;
            if(first_detection_) {
                printf("INFO: Tag 3D position - X: %.2f, Y: %.2f, Z: %.2f\n",
                       tag_pos_camera.x(), tag_pos_camera.y(), tag_pos_camera.z());
                printf("INFO: Tag 2D projection - u: %.1f, v: %.1f\n",
                       tag_image_x_, tag_image_y_);
            }
        } else {
            tag_image_pos_valid_ = false;
        }

        //Construct pose in camera frame
        geometry_msgs::PoseStamped pose_camera;
        pose_camera.header = detection.pose.header;
        pose_camera.pose = detection.pose.pose.pose;

        //Transform to world frame
        geometry_msgs::PoseStamped pose_world;
        if(transformToWorld(pose_camera, pose_world)) {

            if(first_detection_) {
                //First detection, initialize filter
                last_target_pose_ = pose_world;
                filtered_target_pose_ = pose_world;
                first_detection_ = false;

#if !FIXED_GIMBAL_MODE
                // Initialize Kalman filters with first detection
                kalman_x_.setState(pose_world.pose.position.x);
                kalman_y_.setState(pose_world.pose.position.y);
                kalman_z_.setState(pose_world.pose.position.z);
                jump_detector_.updateLastPosition(pose_world.pose.position.x,
                                                  pose_world.pose.position.y,
                                                  pose_world.pose.position.z);
#endif

                printf("INFO: First AprilTag detection successful!\n");
                printf("INFO: Tag position - x: %.2f, y: %.2f, z: %.2f\n",
                       pose_world.pose.position.x,
                       pose_world.pose.position.y,
                       pose_world.pose.position.z);
            } else {
                //Update last pose and apply EMA filter
                last_target_pose_ = filtered_target_pose_;
                filtered_target_pose_ = pose_world;
                if(enable_filter_) {
                    filterPose(filtered_target_pose_);
                }
            }

            target_detected_ = true;
            last_detection_time_sec_ = get_systime_ms() / 1000.0;

            // Print tag coordinates every 1 second
            double current_time_sec = last_detection_time_sec_;
            if(current_time_sec - last_print_time_sec_ >= 1.0) {
                double time_diff = (last_print_time_sec_ > 0) ? (current_time_sec - last_print_time_sec_) : 1.0;
                printf("\n===== AprilTag Detection (%.1f Hz) =====\n", 1.0 / time_diff);
                printf("Image:   u = %7.1f, v = %7.1f pixels\n", tag_image_x_, tag_image_y_);
                printf("Camera:  X = %7.3f, Y = %7.3f, Z = %7.3f m\n",
                       tag_pos_camera.x(), tag_pos_camera.y(), tag_pos_camera.z());
                printf("World:   x = %7.2f, y = %7.2f, z = %7.2f m\n",
                       pose_world.pose.position.x,
                       pose_world.pose.position.y,
                       pose_world.pose.position.z);
                printf("==========================================\n\n");

                last_print_time_sec_ = current_time_sec;
            }
        }
    }
}

bool ExtTrackingTask::transformToWorld(
    const geometry_msgs::PoseStamped& pose_camera,
    geometry_msgs::PoseStamped& pose_world) {

    try {
        // Use ros::Time(0) to get latest available transform
        geometry_msgs::TransformStamped transform =
            tf_buffer_->lookupTransform("world", pose_camera.header.frame_id,
                                       ros::Time(0), ros::Duration(0.1));

        tf2::doTransform(pose_camera, pose_world, transform);

#if !FIXED_GIMBAL_MODE
        // Apply Kalman filter and jump detection (only in Kalman filter mode)
        double dt = 0.05;  // 20Hz

        // Check for jump
        if (jump_detector_.isJump(pose_world.pose.position.x,
                                  pose_world.pose.position.y,
                                  pose_world.pose.position.z)) {
            // Jump detected! Use last filtered value
            printf("WARN: TF jump detected, using predicted value\n");
            pose_world.pose.position.x = last_filtered_x_;
            pose_world.pose.position.y = last_filtered_y_;
            pose_world.pose.position.z = last_filtered_z_;
        } else {
            // No jump, apply Kalman filter
            kalman_x_.predict(dt);
            kalman_y_.predict(dt);
            kalman_z_.predict(dt);

            pose_world.pose.position.x = kalman_x_.update(pose_world.pose.position.x, dt);
            pose_world.pose.position.y = kalman_y_.update(pose_world.pose.position.y, dt);
            pose_world.pose.position.z = kalman_z_.update(pose_world.pose.position.z, dt);

            // Save filtered values for next iteration
            last_filtered_x_ = pose_world.pose.position.x;
            last_filtered_y_ = pose_world.pose.position.y;
            last_filtered_z_ = pose_world.pose.position.z;
        }
#endif

        return true;

    } catch(tf2::TransformException& ex) {
        printf("WARN: Transform failed: %s\n", ex.what());
        return false;
    }
}

void ExtTrackingTask::computeDesiredPosition(
    const geometry_msgs::PoseStamped& target_world,
    Eigen::Vector3d& desired_pos,
    double& desired_yaw) {

    //Target position
    double target_x = target_world.pose.position.x;
    double target_y = target_world.pose.position.y;

    //Extract yaw from target orientation
    double target_yaw = std::atan2(
        2.0 * (target_world.pose.orientation.w * target_world.pose.orientation.z +
               target_world.pose.orientation.x * target_world.pose.orientation.y),
        1.0 - 2.0 * (target_world.pose.orientation.y * target_world.pose.orientation.y +
                     target_world.pose.orientation.z * target_world.pose.orientation.z)
    );

    //Compute desired position (behind target at target_distance_)
    desired_pos.x() = target_x - target_distance_ * std::cos(target_yaw);
    desired_pos.y() = target_y - target_distance_ * std::sin(target_yaw);
    desired_pos.z() = target_height_;

    //Desired yaw (facing target)
    desired_yaw = target_yaw;
}

void ExtTrackingTask::updateGimbalControl() {
    //PID control to keep tag in image center
    double dt = 0.05;  // 20Hz

    //Calculate errors from image center (in pixels)
    double error_x = tag_image_x_ - image_center_x_;
    double error_y = tag_image_y_ - image_center_y_;

    //Compute PID outputs
    double pitch_adjustment = -gimbal_pitch_pid_.compute(0, error_y, dt);
    double yaw_adjustment = gimbal_yaw_pid_.compute(0, error_x, dt);

    //Calculate new gimbal angles
    double new_pitch = gimbal_current_pitch_ + pitch_adjustment;
    double new_yaw = gimbal_current_yaw_ + yaw_adjustment;

    //Limit pitch angle (0 to 90 degrees)
    if(new_pitch < 0.0) new_pitch = 0.0;
    if(new_pitch > 90.0) new_pitch = 90.0;

    //Limit yaw angle (-45 to 45 degrees)
    if(new_yaw < -45.0) new_yaw = -45.0;
    if(new_yaw > 45.0) new_yaw = 45.0;

    //Send gimbal control command
    controlGimbal(new_pitch, new_yaw);
}

void ExtTrackingTask::controlGimbal(double target_pitch, double target_yaw) {
    gimbal_controller::angle gimbal_msg;
    gimbal_msg.header.stamp = ros::Time::now();
    gimbal_msg.cmd = 0;
    gimbal_msg.pitch = target_pitch;
    gimbal_msg.yaw = target_yaw;
    gimbal_msg.speed = 0;
    gimbal_msg.duration = 0;

    gimbal_pub_.publish(gimbal_msg);

    gimbal_current_pitch_ = target_pitch;
    gimbal_current_yaw_ = target_yaw;
}

void ExtTrackingTask::sendFlatSetpoint(const Eigen::Vector3d& pos,
                                      const Eigen::Vector3d& vel,
                                      double yaw) {
    controller_msgs::FlatTarget setpoint_msg;
    setpoint_msg.header.stamp = ros::Time::now();

    // Set position
    setpoint_msg.position.x = pos.x();
    setpoint_msg.position.y = pos.y();
    setpoint_msg.position.z = pos.z();

    // Set velocity
    setpoint_msg.velocity.x = vel.x();
    setpoint_msg.velocity.y = vel.y();
    setpoint_msg.velocity.z = vel.z();

    // Set yaw
    setpoint_msg.yaw = yaw;

    // Ignore acceleration, jerk, snap
    setpoint_msg.type_mask = 1 | 4 | 8 | 16 | 64;

    flatsetpoint_pub_.publish(setpoint_msg);
}

void ExtTrackingTask::filterPose(geometry_msgs::PoseStamped& pose) {
    //EMA filter
    if(!first_detection_) {
        pose.pose.position.x = alpha_ema_ * pose.pose.position.x +
                              (1.0 - alpha_ema_) * last_target_pose_.pose.position.x;
        pose.pose.position.y = alpha_ema_ * pose.pose.position.y +
                              (1.0 - alpha_ema_) * last_target_pose_.pose.position.y;
        pose.pose.position.z = alpha_ema_ * pose.pose.position.z +
                              (1.0 - alpha_ema_) * last_target_pose_.pose.position.z;
    }
}

bool ExtTrackingTask::checkBoundary(const Eigen::Vector3d& pos) {
    return (pos.x() >= boundary_x_min_ && pos.x() <= boundary_x_max_ &&
            pos.y() >= boundary_y_min_ && pos.y() <= boundary_y_max_);
}

void ExtTrackingTask::initGimbal() {
    //Set gimbal initial angle
    controlGimbal(gimbal_init_pitch_, 0.0);
    usleep(500000);

#if !FIXED_GIMBAL_MODE
    //Reset PID controllers
    gimbal_pitch_pid_.reset();
    gimbal_yaw_pid_.reset();
#endif
}

bool ExtTrackingTask::projectToImage(const Eigen::Vector3d& pos_camera,
                                     double& u, double& v) {
    //Pinhole camera projection: 3D -> 2D
    //u = fx * (X/Z) + cx
    //v = fy * (Y/Z) + cy

    //Check if point is in front of camera
    if(pos_camera.z() <= 0.1) {
        return false;  //Point behind or too close to camera
    }

    //Apply pinhole camera model
    u = fx_ * (pos_camera.x() / pos_camera.z()) + cx_;
    v = fy_ * (pos_camera.y() / pos_camera.z()) + cy_;

    return true;
}

void ExtTrackingTask::cameraInfoCallback(const sensor_msgs::CameraInfo::ConstPtr& msg) {
    //Extract camera intrinsic parameters from K matrix
    // K = [fx  0  cx]
    //     [ 0 fy  cy]
    //     [ 0  0   1]

    if(msg->K.size() >= 9) {
        fx_ = msg->K[0];
        fy_ = msg->K[4];
        cx_ = msg->K[2];
        cy_ = msg->K[5];

        //Update image center based on camera info
        image_center_x_ = cx_;
        image_center_y_ = cy_;

        if(!camera_info_received_) {
            camera_info_received_ = true;
            printf("INFO: Camera info received from %s/camera_info\n", camera_name_.c_str());
            printf("INFO: Updated camera parameters - fx: %.1f, fy: %.1f, cx: %.1f, cy: %.1f\n",
                   fx_, fy_, cx_, cy_);
            printf("INFO: Image size: %d x %d\n", msg->width, msg->height);
        }
    }
}
