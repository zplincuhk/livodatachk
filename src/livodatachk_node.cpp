#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.h>
#include <livodatachk/livox_custom_msg.h>
#include <mavros_msgs/GPSRAW.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/Header.h>

namespace velodyne_ros
{

struct EIGEN_ALIGN16 Point
{
  PCL_ADD_POINT4D;
  float intensity;
  float time;
  std::uint16_t ring;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace velodyne_ros

POINT_CLOUD_REGISTER_POINT_STRUCT(
  velodyne_ros::Point,
  (float, x, x)
  (float, y, y)
  (float, z, z)
  (float, intensity, intensity)
  (float, time, time)
  (std::uint16_t, ring, ring))

namespace
{

cv::Vec3b falseColor(const int value)
{
  switch (value / 64)
  {
    case 0:
      return cv::Vec3b(0, 4 * value, 255);
    case 1:
      return cv::Vec3b(0, 255, 510 - 4 * value);
    case 2:
      return cv::Vec3b(4 * value - 510, 255, 0);
    default:
      return cv::Vec3b(255, 1020 - 4 * value, 0);
  }
}

}  // namespace

class LivoDataCheck
{
  using PointType = pcl::PointXYZINormal;
  using PointCloud = pcl::PointCloud<PointType>;

public:
  LivoDataCheck()
    : private_nh_("~"), image_transport_(nh_)
  {
    loadParameters();

    output_image_publisher_ = image_transport_.advertise(output_image_topic_, 1);
    image_subscriber_ = image_transport_.subscribe(
      camera_topic_, 1, &LivoDataCheck::imageCallback, this);
    if (lidar_type_ == "livox")
    {
      lidar_subscriber_ = nh_.subscribe(
        lidar_topic_, 1, &LivoDataCheck::livoxCallback, this);
    }
    else if (lidar_type_ == "velodyne")
    {
      lidar_subscriber_ = nh_.subscribe(
        lidar_topic_, 1, &LivoDataCheck::velodyneCallback, this);
    }
    else
    {
      throw std::runtime_error(
        "Parameter '~LiDARType' must be either 'livox' or 'velodyne'");
    }
    gps_subscriber_ = nh_.subscribe(
      gps_topic_, 1, &LivoDataCheck::gpsCallback, this);
    gps_timer_ = nh_.createTimer(
      ros::Duration(1.0), &LivoDataCheck::gpsTimerCallback, this);

    ROS_INFO_STREAM("livodatachk started"
                    << ", LiDARType=" << lidar_type_
                    << ", camera=" << camera_topic_
                    << ", lidar=" << lidar_topic_
                    << ", gps=" << gps_topic_
                    << ", output=" << output_image_topic_);
  }

private:
  void loadParameters()
  {
    private_nh_.param<std::string>("LiDARType", lidar_type_, "livox");
    private_nh_.param<std::string>("camera_topic", camera_topic_, "/camera/hikimage");
    private_nh_.param<std::string>("lidar_topic", lidar_topic_, "/livox/lidar");
    private_nh_.param<std::string>(
      "gps_topic", gps_topic_, "/iris_0/mavros/gpsstatus/gps1/raw");
    private_nh_.param<std::string>(
      "output_image_topic", output_image_topic_, "/livodatachk/projected_image");

    std::vector<double> camera_matrix;
    std::vector<double> distortion;
    std::vector<double> rotation;
    std::vector<double> translation;

    requireVector("projection/camera_matrix", 9, camera_matrix);
    requireVector("projection/distortion_coefficients", 5, distortion);
    requireVector("projection/rotation_lidar_to_camera", 9, rotation);
    requireVector("projection/translation_lidar_to_camera", 3, translation);

    camera_matrix_ =
      (cv::Mat_<double>(3, 3) <<
        camera_matrix[0], camera_matrix[1], camera_matrix[2],
        camera_matrix[3], camera_matrix[4], camera_matrix[5],
        camera_matrix[6], camera_matrix[7], camera_matrix[8]);

    distortion_coefficients_ =
      (cv::Mat_<double>(1, 5) <<
        distortion[0], distortion[1], distortion[2], distortion[3], distortion[4]);
    const cv::Mat rotation_matrix =
      (cv::Mat_<double>(3, 3) <<
        rotation[0], rotation[1], rotation[2],
        rotation[3], rotation[4], rotation[5],
        rotation[6], rotation[7], rotation[8]);
    cv::Rodrigues(rotation_matrix, rotation_vector_);
    translation_vector_ =
      (cv::Mat_<double>(3, 1) << translation[0], translation[1], translation[2]);
  }

  void requireVector(
    const std::string& parameter_name,
    const std::size_t required_size,
    std::vector<double>& destination)
  {
    if (!private_nh_.getParam(parameter_name, destination) ||
        destination.size() != required_size)
    {
      throw std::runtime_error(
        "Parameter '~" + parameter_name + "' must contain " +
        std::to_string(required_size) + " numbers");
    }
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& message)
  {
    cv_bridge::CvImageConstPtr converted;
    try
    {
      converted = cv_bridge::toCvShare(message, sensor_msgs::image_encodings::BGR8);
    }
    catch (const cv_bridge::Exception& exception)
    {
      ROS_ERROR_STREAM("Camera image conversion failed: " << exception.what());
      return;
    }

    if (has_pending_image_)
    {
      publishImage(pending_image_, pending_header_);
    }

    pending_image_ = converted->image.clone();
    pending_header_ = message->header;
    has_pending_image_ = true;
  }

  void livoxCallback(const livodatachk::LivoxCustomMsg::ConstPtr& message)
  {
    if (!has_pending_image_)
    {
      return;
    }

    handlePointCloud(convertPointCloud(*message));
  }

  void velodyneCallback(const sensor_msgs::PointCloud2::ConstPtr& message)
  {
    if (!has_pending_image_)
    {
      return;
    }

    handlePointCloud(convertPointCloud(*message));
  }

  void handlePointCloud(const PointCloud& cloud)
  {
    cv::Mat projected_image = pending_image_.clone();
    try
    {
      projectPoints(cloud, projected_image);
      publishImage(projected_image, pending_header_);
    }
    catch (const cv::Exception& exception)
    {
      ROS_ERROR_STREAM("Point projection failed: " << exception.what());
      publishImage(pending_image_, pending_header_);
    }

    pending_image_.release();
    has_pending_image_ = false;
  }

  void gpsCallback(const mavros_msgs::GPSRAW::ConstPtr& message)
  {
    latest_fix_type_ = message->fix_type;
    has_gps_message_ = true;
  }

  void gpsTimerCallback(const ros::TimerEvent&)
  {
    if (has_gps_message_)
    {
      ROS_INFO_STREAM("GPS fix_type: " << latest_fix_type_);
    }
  }

  PointCloud convertPointCloud(const livodatachk::LivoxCustomMsg& message) const
  {
    PointCloud cloud;
    const std::size_t point_count = std::min<std::size_t>(
      message.point_num, message.points.size());
    cloud.reserve(point_count);

    for (std::size_t index = 1; index < point_count; ++index)
    {
      const auto& source = message.points[index];
      if ((source.tag & 0x30) != 0x10 && (source.tag & 0x30) != 0x00)
      {
        continue;
      }

      if (source.x <= 0.0F)
      {
        continue;
      }

      const auto& previous = message.points[index - 1];
      if (std::abs(source.x - previous.x) <= 1e-7 &&
          std::abs(source.y - previous.y) <= 1e-7 &&
          std::abs(source.z - previous.z) <= 1e-7)
      {
        continue;
      }

      PointType point;
      point.x = source.x;
      point.y = source.y;
      point.z = source.z;
      point.intensity = source.reflectivity;
      point.curvature = source.offset_time / 1000000000.0F;
      point.normal_x = 0.0F;
      point.normal_y = 0.0F;
      point.normal_z = 0.0F;
      cloud.push_back(point);
    }

    return cloud;
  }

  PointCloud convertPointCloud(const sensor_msgs::PointCloud2& message) const
  {
    pcl::PointCloud<velodyne_ros::Point> raw_points;
    pcl::fromROSMsg(message, raw_points);
    std::sort(
      raw_points.begin(),
      raw_points.end(),
      [](const velodyne_ros::Point& left, const velodyne_ros::Point& right)
      {
        return left.time < right.time;
      });

    PointCloud cloud;
    cloud.reserve(raw_points.size());
    for (const auto& source : raw_points)
    {
      PointType point;
      point.x = source.x;
      point.y = source.y;
      point.z = source.z;
      point.intensity = source.intensity;
      point.curvature = source.time;
      point.normal_x = 0.0F;
      point.normal_y = 0.0F;
      point.normal_z = 0.0F;
      cloud.push_back(point);
    }

    return cloud;
  }

  void projectPoints(
    const PointCloud& cloud,
    cv::Mat& image) const
  {
    std::vector<cv::Point3f> lidar_points;
    std::vector<double> point_depths;
    lidar_points.reserve(cloud.size());
    point_depths.reserve(cloud.size());
    double maximum_depth = 0.0;

    for (const auto& point : cloud)
    {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
      {
        continue;
      }

      const double depth = std::sqrt(
        point.x * point.x + point.y * point.y + point.z * point.z);
      if (depth <= 0.0 || point.x / depth < 0.5)
      {
        continue;
      }

      lidar_points.emplace_back(point.x, point.y, point.z);
      point_depths.push_back(depth);
      maximum_depth = std::max(maximum_depth, depth);
    }

    if (lidar_points.empty())
    {
      return;
    }

    std::vector<cv::Point2f> image_points;
    cv::projectPoints(
      lidar_points,
      rotation_vector_,
      translation_vector_,
      camera_matrix_,
      distortion_coefficients_,
      image_points);

    for (std::size_t index = 0; index < image_points.size(); ++index)
    {
      const cv::Point2f& pixel = image_points[index];
      if (!std::isfinite(pixel.x) || !std::isfinite(pixel.y) ||
          pixel.x < 1.0F || pixel.y < 1.0F ||
          pixel.x >= image.cols - 1 || pixel.y >= image.rows - 1)
      {
        continue;
      }

      const int color_index = static_cast<int>(
        255.0 * point_depths[index] / maximum_depth);
      cv::circle(
        image,
        cv::Point(static_cast<int>(pixel.x), static_cast<int>(pixel.y)),
        3,
        falseColor(std::min(255, std::max(0, color_index))),
        -1);
    }
  }

  void publishImage(const cv::Mat& image, const std_msgs::Header& header)
  {
    output_image_publisher_.publish(
      cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, image).toImageMsg());
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  image_transport::ImageTransport image_transport_;
  image_transport::Subscriber image_subscriber_;
  image_transport::Publisher output_image_publisher_;
  ros::Subscriber lidar_subscriber_;
  ros::Subscriber gps_subscriber_;
  ros::Timer gps_timer_;

  std::string lidar_type_;
  std::string camera_topic_;
  std::string lidar_topic_;
  std::string gps_topic_;
  std::string output_image_topic_;

  unsigned int latest_fix_type_ = 0;
  bool has_gps_message_ = false;

  cv::Mat pending_image_;
  std_msgs::Header pending_header_;
  bool has_pending_image_ = false;

  cv::Mat camera_matrix_;
  cv::Mat distortion_coefficients_;
  cv::Mat rotation_vector_;
  cv::Mat translation_vector_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "livodatachk");

  try
  {
    LivoDataCheck monitor;
    ros::spin();
  }
  catch (const std::exception& exception)
  {
    ROS_FATAL_STREAM("Failed to start livodatachk: " << exception.what());
    return 1;
  }

  return 0;
}
