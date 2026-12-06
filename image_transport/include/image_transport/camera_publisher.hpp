// Copyright (c) 2009, Willow Garage, Inc.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef IMAGE_TRANSPORT__CAMERA_PUBLISHER_HPP_
#define IMAGE_TRANSPORT__CAMERA_PUBLISHER_HPP_

#include <compare>
#include <memory>
#include <string>

#include "rclcpp/macros.hpp"
#include "rclcpp/publisher_options.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/time.hpp"

#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

#include "image_transport/jpeg_source.hpp"
#include "image_transport/node_interfaces.hpp"
#include "image_transport/single_subscriber_publisher.hpp"
#include "image_transport/visibility_control.hpp"

namespace image_transport
{

/**
 * \brief Manages advertisements for publishing camera images.
 *
 * CameraPublisher is a convenience class for publishing synchronized image and
 * camera info topics using the standard topic naming convention, where the info
 * topic name is "camera_info" in the same namespace as the base image topic.
 *
 * On the client side, CameraSubscriber simplifies subscribing to camera images.
 *
 * A CameraPublisher should always be created through a call to
 * ImageTransport::advertiseCamera(), or copied from one that was.
 * Once all copies of a specific CameraPublisher go out of scope, any subscriber callbacks
 * associated with that handle will stop being called. Once all CameraPublisher for a
 * given base topic go out of scope the topic (and all subtopics) will be unadvertised.
 */
class CameraPublisher
{
public:
  IMAGE_TRANSPORT_PUBLIC
  CameraPublisher() = default;

  IMAGE_TRANSPORT_PUBLIC
  CameraPublisher(
    RequiredInterfaces node_interfaces,
    const std::string & base_topic,
    rclcpp::QoS custom_qos,
    rclcpp::PublisherOptions = rclcpp::PublisherOptions());

  /*!
   * \brief Returns the number of subscribers that are currently connected to
   * this CameraPublisher.
   *
   * Returns max(image topic subscribers, info topic subscribers).
   */
  IMAGE_TRANSPORT_PUBLIC
  size_t getNumSubscribers() const;

  /*!
   * \brief Returns the base (image) topic of this CameraPublisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  std::string getTopic() const;

  /**
   * \brief Returns the camera info topic of this CameraPublisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  std::string getInfoTopic() const;

  /*!
   * \brief Publish an (image, info) pair on the topics associated with this CameraPublisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    const sensor_msgs::msg::Image & image,
    const sensor_msgs::msg::CameraInfo & info) const;

  /*!
   * \brief Publish an (image, info) pair on the topics associated with this CameraPublisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    const sensor_msgs::msg::Image::ConstSharedPtr & image,
    const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info) const;

  /*!
   * \brief Publish an (image, info) pair on the topics associated with this CameraPublisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    sensor_msgs::msg::Image::UniquePtr image,
    sensor_msgs::msg::CameraInfo::UniquePtr info) const;

  /*!
   * \brief Publish an (image, info) pair with given timestamp on the topics associated with
   * this CameraPublisher.
   *
   * Convenience version, which sets the timestamps of both image and info to stamp before
   * publishing.
   */
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    sensor_msgs::msg::Image & image, sensor_msgs::msg::CameraInfo & info,
    rclcpp::Time stamp) const;

  /*!
   * \brief Publish an (image, info) pair with given timestamp on the topics associated with
   * this CameraPublisher.
   *
   * Convenience version, which sets the timestamps of both image and info to stamp before
   * publishing.
   */
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    sensor_msgs::msg::Image::UniquePtr image,
    sensor_msgs::msg::CameraInfo::UniquePtr info,
    rclcpp::Time stamp) const;

  /// Forward an existing JPEG with its matching calibration. Supply raw pixels
  /// on demand when other subscribed transports also need this capture.
  void publish(
    const sensor_msgs::msg::CompressedImage::ConstSharedPtr & jpeg,
    const sensor_msgs::msg::CameraInfo & info, const RawImageSource & raw = {}) const
  {
    publish([&jpeg]() {return jpeg;}, raw, info);
  }

  /// Publish a camera-supplied JPEG wherever supported, and raw pixels elsewhere.
  /// Each nonempty supplier is called synchronously at most once, on demand.
  /// If JPEG is unavailable, subscribed transports fall back to the raw supplier.
  /// Both images must carry the acquisition header in info.
  IMAGE_TRANSPORT_PUBLIC
  void publish(
    const JpegSource & jpeg, const RawImageSource & raw,
    const sensor_msgs::msg::CameraInfo & info) const;

  /*!
   * \brief Shutdown the advertisements associated with this Publisher.
   */
  IMAGE_TRANSPORT_PUBLIC
  void shutdown();

  /// \brief Returns non-null if this CameraPublisher is valid (i.e. advertised).
  IMAGE_TRANSPORT_PUBLIC
  operator void *() const;

  /// \brief Total ordering and equality based on the internal implementation
  ///   pointer.  The single defaulted three-way comparison synthesizes all six
  ///   relational operators (==, !=, <, <=, >, >=).
  IMAGE_TRANSPORT_PUBLIC
  auto operator<=>(const CameraPublisher & rhs) const = default;

private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

}  // namespace image_transport

#endif  // IMAGE_TRANSPORT__CAMERA_PUBLISHER_HPP_
