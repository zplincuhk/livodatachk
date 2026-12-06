#ifndef LIVODATACHK_LIVOX_CUSTOM_MSG_H
#define LIVODATACHK_LIVOX_CUSTOM_MSG_H

#include <cstdint>
#include <string>
#include <vector>

#include <boost/array.hpp>
#include <boost/shared_ptr.hpp>
#include <ros/builtin_message_traits.h>
#include <ros/serialization.h>
#include <std_msgs/Header.h>

namespace livodatachk
{

struct LivoxCustomPoint
{
  std::uint32_t offset_time = 0;
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  std::uint8_t reflectivity = 0;
  std::uint8_t tag = 0;
  std::uint8_t line = 0;

  using Ptr = boost::shared_ptr<LivoxCustomPoint>;
  using ConstPtr = boost::shared_ptr<const LivoxCustomPoint>;
};

struct LivoxCustomMsg
{
  std_msgs::Header header;
  std::uint64_t timebase = 0;
  std::uint32_t point_num = 0;
  std::uint8_t lidar_id = 0;
  boost::array<std::uint8_t, 3> rsvd{{0, 0, 0}};
  std::vector<LivoxCustomPoint> points;

  using Ptr = boost::shared_ptr<LivoxCustomMsg>;
  using ConstPtr = boost::shared_ptr<const LivoxCustomMsg>;
};

}  // namespace livodatachk

namespace ros
{
namespace message_traits
{

template<>
struct IsMessage<livodatachk::LivoxCustomPoint> : TrueType
{
};

template<>
struct IsMessage<const livodatachk::LivoxCustomPoint> : TrueType
{
};

template<>
struct IsFixedSize<livodatachk::LivoxCustomPoint> : TrueType
{
};

template<>
struct IsFixedSize<const livodatachk::LivoxCustomPoint> : TrueType
{
};

template<>
struct HasHeader<livodatachk::LivoxCustomPoint> : FalseType
{
};

template<>
struct HasHeader<const livodatachk::LivoxCustomPoint> : FalseType
{
};

template<>
struct MD5Sum<livodatachk::LivoxCustomPoint>
{
  static const char* value()
  {
    return "109a3cc548bb1f96626be89a5008bd6d";
  }

  static const char* value(const livodatachk::LivoxCustomPoint&)
  {
    return value();
  }
};

template<>
struct DataType<livodatachk::LivoxCustomPoint>
{
  static const char* value()
  {
    return "livodatachk/LivoxCustomPoint";
  }

  static const char* value(const livodatachk::LivoxCustomPoint&)
  {
    return value();
  }
};

template<>
struct Definition<livodatachk::LivoxCustomPoint>
{
  static const char* value()
  {
    return
      "uint32 offset_time\n"
      "float32 x\n"
      "float32 y\n"
      "float32 z\n"
      "uint8 reflectivity\n"
      "uint8 tag\n"
      "uint8 line\n";
  }

  static const char* value(const livodatachk::LivoxCustomPoint&)
  {
    return value();
  }
};

template<>
struct IsMessage<livodatachk::LivoxCustomMsg> : TrueType
{
};

template<>
struct IsMessage<const livodatachk::LivoxCustomMsg> : TrueType
{
};

template<>
struct IsFixedSize<livodatachk::LivoxCustomMsg> : FalseType
{
};

template<>
struct IsFixedSize<const livodatachk::LivoxCustomMsg> : FalseType
{
};

template<>
struct HasHeader<livodatachk::LivoxCustomMsg> : TrueType
{
};

template<>
struct HasHeader<const livodatachk::LivoxCustomMsg> : TrueType
{
};

template<>
struct MD5Sum<livodatachk::LivoxCustomMsg>
{
  static const char* value()
  {
    return "e4d6829bdfe657cb6c21a746c86b21a6";
  }

  static const char* value(const livodatachk::LivoxCustomMsg&)
  {
    return value();
  }
};

template<>
struct DataType<livodatachk::LivoxCustomMsg>
{
  static const char* value()
  {
    return "livodatachk/LivoxCustomMsg";
  }

  static const char* value(const livodatachk::LivoxCustomMsg&)
  {
    return value();
  }
};

template<>
struct Definition<livodatachk::LivoxCustomMsg>
{
  static const char* value()
  {
    return
      "std_msgs/Header header\n"
      "uint64 timebase\n"
      "uint32 point_num\n"
      "uint8 lidar_id\n"
      "uint8[3] rsvd\n"
      "LivoxCustomPoint[] points\n";
  }

  static const char* value(const livodatachk::LivoxCustomMsg&)
  {
    return value();
  }
};

}  // namespace message_traits

namespace serialization
{

template<>
struct Serializer<livodatachk::LivoxCustomPoint>
{
  template<typename Stream, typename Message>
  inline static void allInOne(Stream& stream, Message message)
  {
    stream.next(message.offset_time);
    stream.next(message.x);
    stream.next(message.y);
    stream.next(message.z);
    stream.next(message.reflectivity);
    stream.next(message.tag);
    stream.next(message.line);
  }

  ROS_DECLARE_ALLINONE_SERIALIZER
};

template<>
struct Serializer<livodatachk::LivoxCustomMsg>
{
  template<typename Stream, typename Message>
  inline static void allInOne(Stream& stream, Message message)
  {
    stream.next(message.header);
    stream.next(message.timebase);
    stream.next(message.point_num);
    stream.next(message.lidar_id);
    stream.next(message.rsvd);
    stream.next(message.points);
  }

  ROS_DECLARE_ALLINONE_SERIALIZER
};

}  // namespace serialization
}  // namespace ros

#endif  // LIVODATACHK_LIVOX_CUSTOM_MSG_H
