/****************************************************************/
/*                                                              */
/*                    Advanced Navigation                       */
/*                      ROS2 Driver                             */
/*     Copyright 2020, Advanced Navigation Pty Ltd              */
/*                                                              */
/****************************************************************/
/*
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.
 *
 * Modified by Christian Ceravolo 25/10/2025
 */

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <sstream>
#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <unistd.h>
#include <time.h>
#include <tf2/LinearMath/Quaternion.h>

#include "NTRIP_Client/NTRIP/ntripclient.h"
#include "rs232/rs232.h"
#include "an_packet_protocol.h"
#include "spatial_packets.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/qos.hpp"                  // for SensorDataQoS
#include "std_msgs/msg/string.hpp"
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/temperature.hpp>
#include <sensor_msgs/msg/fluid_pressure.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include "std_srvs/srv/set_bool.hpp"

#define RADIANS_TO_DEGREES (180.0/M_PI)
const double PI = 4*atan(1);

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("AdNav_Node");

  if (argc == 1) {
    printf("usage: ros2 run package_name executable_name [baud_rate] [comm_port]\n"
           "package_name     Name of the ROS package\n"
           "executable_name  Name of the executable\n"
           "baud_rate        The Baud rate configured on the device. Default 115200\n"
           "comm_port        The COM port of the connected device. Default /dev/ttyUSB0\n");
    exit(EXIT_FAILURE);
  } else {
    RCLCPP_INFO(node->get_logger(), "Advanced Navigation ROS driver running. Press Ctrl-C to stop.");
  }

  // Helper for stamping with ROS wall time (Pi clock)
  auto now = [&](){ return node->now(); };

  // request-all-config packet (unchanged)
  static const uint8_t request_all_configuration[] = {
    0xE2,0x01,0x10,0x9A,0x73,0xB6,0xB4,0xB5,0xB8,0xB9,0xBA,0xBC,0xBD,0xC0,0xC2,0xC3,0xC4,0x03,0xC6,0x45,0xC7
  };

  FILE *log_file;
  char filename[32];
  time_t rawtime = time(NULL);
  struct tm * timeinfo = localtime(&rawtime);
  sprintf(filename, "/tmp/orientus_log_%02d-%02d-%02d_%02d-%02d-%02d.anpp",
          timeinfo->tm_year-100, timeinfo->tm_mon+1, timeinfo->tm_mday,
          timeinfo->tm_hour, timeinfo->tm_min, timeinfo->tm_sec);
  log_file = fopen(filename, "wb");
  int write_counter = 0;

  // Serial config
  int baud_rate = atoi(argv[1]);
  std::string com_port = std::string(argv[2]);
  int state = 3;  // 3 = serial only

  // Frame IDs (set sensible defaults so they're never empty)
  std::string imu_frame_id                         = "orientus_link";
  std::string nav_sat_frame_id                     = "gps";
  std::string rawsensors_magnetometer_frame_id     = "orientus_mag";
  std::string barometric_pressure_frame_id         = "baro";
  std::string temperature_frame_id                 = "imu_temp";
  std::stringstream gnssFixType;
  tf2::Quaternion orientation;
  std_msgs::msg::String gnss_fix_type_msgs;

  // Publishers (high-rate topics use SensorDataQoS)
  auto imu_pub               = node->create_publisher<sensor_msgs::msg::Imu>("/Imu", rclcpp::SensorDataQoS());
  auto twist_pub             = node->create_publisher<geometry_msgs::msg::Twist>("/Twist", rclcpp::SensorDataQoS());

  auto nav_sat_fix_pub       = node->create_publisher<sensor_msgs::msg::NavSatFix>("/NavSatFix", 10);
  auto magnetic_field_pub    = node->create_publisher<sensor_msgs::msg::MagneticField>("/MagneticField", 10);
  auto barometric_pressure_pub = node->create_publisher<sensor_msgs::msg::FluidPressure>("/BarometricPressure", 10);
  auto temperature_pub       = node->create_publisher<sensor_msgs::msg::Temperature>("/Temperature", 10);
  auto pose_pub              = node->create_publisher<geometry_msgs::msg::Pose>("/Pose", 10);
  auto euler_pose_pub        = node->create_publisher<geometry_msgs::msg::Pose>("/EulerPose", 10);
  auto system_status_pub     = node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>("/SystemStatus", 10);
  auto filter_status_pub     = node->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>("/FilterStatus", 10);
  auto gnss_fix_type_pub     = node->create_publisher<std_msgs::msg::String>("/GNSSFixType", 10);

  // Messages (initialize with correct frames)
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = now();
  imu_msg.header.frame_id = imu_frame_id;
  imu_msg.orientation.x = imu_msg.orientation.y = imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 0.0;
  imu_msg.orientation_covariance = {0.0,0.0,0.0, 0.0,0.0,0.0, 0.0,0.0,0.0};
  imu_msg.angular_velocity.x = imu_msg.angular_velocity.y = imu_msg.angular_velocity.z = 0.0;
  imu_msg.angular_velocity_covariance = {0.0,0.0,0.0, 0.0,0.0,0.0, 0.0,0.0,0.0};
  imu_msg.linear_acceleration.x = imu_msg.linear_acceleration.y = imu_msg.linear_acceleration.z = 0.0;
  imu_msg.linear_acceleration_covariance = {0.0,0.0,0.0, 0.0,0.0,0.0, 0.0,0.0,0.0};

  sensor_msgs::msg::NavSatFix nav_sat_fix_msg;
  nav_sat_fix_msg.header.stamp = now();
  nav_sat_fix_msg.header.frame_id = nav_sat_frame_id;
  nav_sat_fix_msg.status.status = 0;
  nav_sat_fix_msg.status.service = 1; // GPS
  nav_sat_fix_msg.latitude = nav_sat_fix_msg.longitude = nav_sat_fix_msg.altitude = 0.0;
  nav_sat_fix_msg.position_covariance = {0.0,0.0,0.0, 0.0,0.0,0.0, 0.0,0.0,0.0};
  nav_sat_fix_msg.position_covariance_type = 2; // variance on diagonal

  sensor_msgs::msg::MagneticField magnetic_field_msg;
  magnetic_field_msg.header.frame_id = rawsensors_magnetometer_frame_id;
  magnetic_field_msg.magnetic_field.x = magnetic_field_msg.magnetic_field.y = magnetic_field_msg.magnetic_field.z = 0;

  sensor_msgs::msg::FluidPressure barometric_pressure_msg;
  barometric_pressure_msg.header.frame_id = barometric_pressure_frame_id;
  barometric_pressure_msg.fluid_pressure = 0;

  sensor_msgs::msg::Temperature temperature_msg;
  temperature_msg.header.frame_id = temperature_frame_id;
  temperature_msg.temperature = 0;

  geometry_msgs::msg::Twist twist_msg;
  twist_msg.linear.x = twist_msg.linear.y = twist_msg.linear.z = 0.0;
  twist_msg.angular.x = twist_msg.angular.y = twist_msg.angular.z = 0.0;

  geometry_msgs::msg::Pose pose_msg;
  pose_msg.position.x = pose_msg.position.y = pose_msg.position.z = 0;
  pose_msg.orientation.x = pose_msg.orientation.y = pose_msg.orientation.z = pose_msg.orientation.w = 0.0;

  geometry_msgs::msg::Pose euler_pose_msg;
  euler_pose_msg.position.x = euler_pose_msg.position.y = euler_pose_msg.position.z = 0;
  euler_pose_msg.orientation.x = euler_pose_msg.orientation.y = euler_pose_msg.orientation.z = euler_pose_msg.orientation.w = 0.0;

  diagnostic_msgs::msg::DiagnosticStatus system_status_msg;
  system_status_msg.level = 0;
  system_status_msg.name = "System Status";
  system_status_msg.message = "";

  diagnostic_msgs::msg::DiagnosticStatus filter_status_msg;
  filter_status_msg.level = 0;
  filter_status_msg.name = "Filter Status";
  filter_status_msg.message = "";

  // AN protocol structs
  an_decoder_t an_decoder;
  an_packet_t *an_packet;
  system_state_packet_t system_state_packet;
  quaternion_orientation_standard_deviation_packet_t quaternion_orientation_standard_deviation_packet;
  raw_sensors_packet_t raw_sensors_packet;
  ecef_position_packet_t ecef_position_packet;
  euler_orientation_packet_t euler_orientation_packet;
  filter_options_packet_t filter_options_packet;

  // Magnetometer enable/disable service (unchanged except logging)
  auto disable_magnetometer = node->create_service<std_srvs::srv::SetBool>(
    "/DisableMagnetometer",
    [&](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
        const std::shared_ptr<std_srvs::srv::SetBool::Response> response) -> void
    {
      filter_options_packet.permanent = 1;
      RCLCPP_INFO(node->get_logger(), "Configuring usage of magnetometer");
      if (request->data)
      {
        filter_options_packet.magnetometers_enabled = false;
        an_packet = encode_filter_options_packet(&filter_options_packet);
        SendBuf(an_packet_pointer(an_packet), an_packet_size(an_packet));
        an_packet_free(&an_packet);
        response->success = true;
        response->message = "Magnetometer Disabled";
      }
      else
      {
        filter_options_packet.magnetometers_enabled = 1;
        an_packet = encode_filter_options_packet(&filter_options_packet);
        an_packet_encode(an_packet);
        SendBuf(an_packet_pointer(an_packet), an_packet_size(an_packet));
        an_packet_free(&an_packet);
        response->success = true;
        response->message = "Magnetometer Enabled";
      }
    }
  );

  // Open serial
  if (OpenComport(const_cast<char*>(com_port.c_str()), baud_rate))
  {
    printf("Could not open serial port: %s \n", com_port.c_str());
    exit(EXIT_FAILURE);
  }

  // Request config and start decoding
  SendBuf((unsigned char*)request_all_configuration, sizeof(request_all_configuration));
  an_decoder_initialise(&an_decoder);

  while (rclcpp::ok())
  {
    if (int bytes_received = PollComport(an_decoder_pointer(&an_decoder), an_decoder_size(&an_decoder)); bytes_received > 0)
    {
      fwrite(an_decoder_pointer(&an_decoder), sizeof(uint8_t), bytes_received, log_file);
      an_decoder_increment(&an_decoder, bytes_received);

      while ((an_packet = an_packet_decode(&an_decoder)) != NULL)
      {
        // SYSTEM STATE
        if (an_packet->id == packet_id_system_state)
        {
          if (decode_system_state_packet(&system_state_packet, an_packet) == 0)
          {
            // GNSS fix type → text
            switch(system_state_packet.filter_status.b.gnss_fix_type)
            {
              case 0: gnssFixType.str("No GNSS fix"); break;
              case 1: gnssFixType.str("2D Fix"); break;
              case 2: gnssFixType.str("3D Fix"); break;
              case 3: gnssFixType.str("SBAS Fix"); break;
              case 4: gnssFixType.str("Differential Fix"); break;
              case 5: gnssFixType.str("Omnistar/Starfire Fix"); break;
              case 6: gnssFixType.str("RTK Float"); break;
              case 7: gnssFixType.str("RTK Fixed"); break;
              default: gnssFixType.str("NOT CONNECTED");
            }
            gnss_fix_type_msgs.data = gnssFixType.str();

            // NavSatFix (stamp with ROS time; keep fields from device)
            nav_sat_fix_msg.header.stamp = now();
            nav_sat_fix_msg.header.frame_id = nav_sat_frame_id;
            if ((system_state_packet.filter_status.b.gnss_fix_type == 1) ||
                (system_state_packet.filter_status.b.gnss_fix_type == 2))
              nav_sat_fix_msg.status.status = 0;
            else if ((system_state_packet.filter_status.b.gnss_fix_type == 3) ||
                     (system_state_packet.filter_status.b.gnss_fix_type == 5))
              nav_sat_fix_msg.status.status = 1;
            else if ((system_state_packet.filter_status.b.gnss_fix_type == 4) ||
                     (system_state_packet.filter_status.b.gnss_fix_type == 6) ||
                     (system_state_packet.filter_status.b.gnss_fix_type == 7))
              nav_sat_fix_msg.status.status = 2;
            else
              nav_sat_fix_msg.status.status = -1;

            nav_sat_fix_msg.latitude  = system_state_packet.latitude  * RADIANS_TO_DEGREES;
            nav_sat_fix_msg.longitude = system_state_packet.longitude * RADIANS_TO_DEGREES;
            nav_sat_fix_msg.altitude  = system_state_packet.height;

            // covariance on diag (already variances)
            nav_sat_fix_msg.position_covariance = {
              pow(system_state_packet.standard_deviation[1],2), 0.0, 0.0,
              0.0, pow(system_state_packet.standard_deviation[0],2), 0.0,
              0.0, 0.0, pow(system_state_packet.standard_deviation[2],2)
            };

            // TWIST (device data; stamp will be on /Imu)
            twist_msg.linear.x  = system_state_packet.velocity[0];
            twist_msg.linear.y  = system_state_packet.velocity[1];
            twist_msg.linear.z  = system_state_packet.velocity[2];
            twist_msg.angular.x = system_state_packet.angular_velocity[0];
            twist_msg.angular.y = system_state_packet.angular_velocity[1];
            twist_msg.angular.z = system_state_packet.angular_velocity[2];

            // IMU (stamp + frame fixed)
            imu_msg.header.stamp    = now();
            imu_msg.header.frame_id = imu_frame_id;

            orientation.setRPY(
              system_state_packet.orientation[0],
              system_state_packet.orientation[1],
              system_state_packet.orientation[2]   // REP-103 compliant yaw
            );
            imu_msg.orientation.x = orientation[0];
            imu_msg.orientation.y = orientation[1];
            imu_msg.orientation.z = orientation[2];
            imu_msg.orientation.w = orientation[3];

            // Pose orientation mirrors IMU
            pose_msg.orientation = imu_msg.orientation;

            // Euler pose (degrees, as before)
            euler_pose_msg.orientation.x = system_state_packet.orientation[0] * RADIANS_TO_DEGREES;
            euler_pose_msg.orientation.y = system_state_packet.orientation[1] * RADIANS_TO_DEGREES;
            euler_pose_msg.orientation.z = system_state_packet.orientation[2] * RADIANS_TO_DEGREES;

            // Angular velocity
            imu_msg.angular_velocity.x = system_state_packet.angular_velocity[0];
            imu_msg.angular_velocity.y = system_state_packet.angular_velocity[1];
            imu_msg.angular_velocity.z = system_state_packet.angular_velocity[2];

            // Reasonable default covariances (until measured)
            // gyro σ ≈ 0.02 rad/s → var = 4.0e-4
            imu_msg.angular_velocity_covariance[0] = 4.0e-4;
            imu_msg.angular_velocity_covariance[4] = 4.0e-4;
            imu_msg.angular_velocity_covariance[8] = 4.0e-4;
            // accel σ ≈ 0.03 m/s^2 → var = 9.0e-4 (set when raw packet arrives too)
            imu_msg.linear_acceleration_covariance[0] = 9.0e-4;
            imu_msg.linear_acceleration_covariance[4] = 9.0e-4;
            imu_msg.linear_acceleration_covariance[8] = 9.0e-4;

            // System Status (unchanged logic)
            system_status_msg.message = "";
            system_status_msg.level = 0;
            if (system_state_packet.system_status.b.system_failure)                 { system_status_msg.level=2; system_status_msg.message += "0. System Failure! "; }
            if (system_state_packet.system_status.b.accelerometer_sensor_failure)   { system_status_msg.level=2; system_status_msg.message += "1. Accelerometer Sensor Failure! "; }
            if (system_state_packet.system_status.b.gyroscope_sensor_failure)       { system_status_msg.level=2; system_status_msg.message += "2. Gyroscope Sensor Failure! "; }
            if (system_state_packet.system_status.b.magnetometer_sensor_failure)    { system_status_msg.level=2; system_status_msg.message += "3. Magnetometer Sensor Failure! "; }

            // Filter Status (kept short)
            filter_status_msg.message = "";
            filter_status_msg.level = 0;
            if (system_state_packet.filter_status.b.magnetic_heading_enabled)
              filter_status_msg.message += "10. Magnetic Heading Active. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "10. Magnetic Heading NOT Active. "; }
            if (system_state_packet.filter_status.b.velocity_heading_enabled)
              filter_status_msg.message += "11. Velocity Heading Enabled. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "11. Velocity Heading NOT Enabled. "; }
            if (system_state_packet.filter_status.b.atmospheric_altitude_enabled)
              filter_status_msg.message += "12. Atmospheric Altitude Enabled. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "12. Atmospheric Altitude NOT Enabled. "; }
            if (system_state_packet.filter_status.b.external_position_active)
              filter_status_msg.message += "13. External Position Active. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "13. External Position NOT Active. "; }
            if (system_state_packet.filter_status.b.external_velocity_active)
              filter_status_msg.message += "14. External Velocity Active. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "14. External Velocity NOT Active. "; }
            if (system_state_packet.filter_status.b.external_heading_active)
              filter_status_msg.message += "15. External Heading Active. ";
            else { filter_status_msg.level = 1; filter_status_msg.message += "15. External Heading NOT Active. "; }
          }
        }

        // ECEF Position → Pose position
        if (an_packet->id == packet_id_ecef_position)
        {
          if (decode_ecef_position_packet(&ecef_position_packet, an_packet) == 0)
          {
            pose_msg.position.x = ecef_position_packet.position[0];
            pose_msg.position.y = ecef_position_packet.position[1];
            pose_msg.position.z = ecef_position_packet.position[2];
          }
        }

        // Euler orientation (raw)
        if (an_packet->id == packet_id_euler_orientation)
        {
          if (decode_euler_orientation_packet(&euler_orientation_packet, an_packet) == 0)
          {
            RCLCPP_INFO(node->get_logger(), "Euler Orientation Packet");
            euler_pose_msg.orientation.x = euler_orientation_packet.orientation[0];
            euler_pose_msg.orientation.y = euler_orientation_packet.orientation[1];
            euler_pose_msg.orientation.z = euler_orientation_packet.orientation[2];
          }
        }

        // Quaternion orientation standard deviation → square to get variances
        if (an_packet->id == packet_id_quaternion_orientation_standard_deviation)
        {
          if (decode_quaternion_orientation_standard_deviation_packet(&quaternion_orientation_standard_deviation_packet, an_packet) == 0)
          {
            const auto sx = quaternion_orientation_standard_deviation_packet.standard_deviation[0];
            const auto sy = quaternion_orientation_standard_deviation_packet.standard_deviation[1];
            const auto sz = quaternion_orientation_standard_deviation_packet.standard_deviation[2];
            imu_msg.orientation_covariance[0] = sx * sx;
            imu_msg.orientation_covariance[4] = sy * sy;
            imu_msg.orientation_covariance[8] = sz * sz;
          }
        }

        // Raw sensors → mag, accel, baro, temp
        if (an_packet->id == packet_id_raw_sensors)
        {
          if (decode_raw_sensors_packet(&raw_sensors_packet, an_packet) == 0)
          {
            const auto t = now();
            magnetic_field_msg.header.stamp   = t;
            barometric_pressure_msg.header.stamp = t;
            temperature_msg.header.stamp      = t;

            magnetic_field_msg.header.frame_id = rawsensors_magnetometer_frame_id;
            magnetic_field_msg.magnetic_field.x = raw_sensors_packet.magnetometers[0];
            magnetic_field_msg.magnetic_field.y = raw_sensors_packet.magnetometers[1];
            magnetic_field_msg.magnetic_field.z = raw_sensors_packet.magnetometers[2];

            // IMU linear acceleration from raw sensors
            imu_msg.linear_acceleration.x = raw_sensors_packet.accelerometers[0];
            imu_msg.linear_acceleration.y = raw_sensors_packet.accelerometers[1];
            imu_msg.linear_acceleration.z = raw_sensors_packet.accelerometers[2];

            barometric_pressure_msg.header.frame_id = barometric_pressure_frame_id;
            barometric_pressure_msg.fluid_pressure  = raw_sensors_packet.pressure;

            temperature_msg.header.frame_id = temperature_frame_id;
            temperature_msg.temperature     = raw_sensors_packet.pressure_temperature;
          }
        }

        // Free packet
        an_packet_free(&an_packet);

        // Publish (stamped with ROS time)
        nav_sat_fix_pub->publish(nav_sat_fix_msg);
        twist_pub->publish(twist_msg);
        imu_pub->publish(imu_msg);
        system_status_pub->publish(system_status_msg);
        filter_status_pub->publish(filter_status_msg);
        magnetic_field_pub->publish(magnetic_field_msg);
        barometric_pressure_pub->publish(barometric_pressure_msg);
        temperature_pub->publish(temperature_msg);
        pose_pub->publish(pose_msg);
        gnss_fix_type_pub->publish(gnss_fix_type_msgs);
        euler_pose_pub->publish(euler_pose_msg);
      }

      if (write_counter++ >= 100) {
        fflush(log_file);
        write_counter = 0;
      }
    }

    rclcpp::spin_some(node);
  }
  return 0;
}
